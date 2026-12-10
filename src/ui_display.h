#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config.h"
#include "usb_audio_hid.h"
#include "flash_storage.h"
#include "encoder_ky040.h"

enum UiPage : uint8_t {
  PAGE_MAIN = 0,
  PAGE_SETTING_LIST,
  PAGE_PRESET_SUB,
  PAGE_DAP_LIST,
  PAGE_DAP_EQ,
  PAGE_DAP_LIMITER,
  PAGE_DAP_CROSSFEED,
  PAGE_DAP_BALANCE,
  PAGE_DAP_PREAMP,
  PAGE_DAP_NIGHT,
  PAGE_DAP_BYPASS,
  PAGE_DAP_FADE
};

class DisplayUi {
public:
  Adafruit_SSD1306 oled{OLED_WIDTH, OLED_HEIGHT, &Wire, -1};

  UiPage   page = PAGE_MAIN;
  bool     mainFocusActive = false;
  uint8_t  mainFocusIdx    = 0;
  int8_t   cursorIdx       = 0;
  int8_t   scrollTop       = 0;
  bool     editingParam    = false;

  uint32_t lastActivityMs  = 0;
  uint32_t focusStartedMs  = 0;
  bool     isDimmed        = false;
  bool     isSleeping      = false;
  uint8_t  presetSubSlot   = 0;
  bool     oledReady       = false;

  void begin() {
    pinMode(PIN_OLED_SDA, INPUT_PULLUP);
    pinMode(PIN_OLED_SCL, INPUT_PULLUP);
    Wire.setSDA(PIN_OLED_SDA);
    Wire.setSCL(PIN_OLED_SCL);
    Wire.begin();
    Wire.setClock(400000);

    oledReady = oled.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
    if (!oledReady) {
      lastActivityMs = millis();
      return;
    }

    applyOrientationAndBrightness(false);

    // ------------------------------------------------------------------------
    // BOOT SCREEN (1,5 DETIK) - GAMBAR LOGO KNIGHT + TEKS
    // ------------------------------------------------------------------------
    oled.clearDisplay();
    oled.drawBitmap(0, 0, knight_logo, 128, 48, SSD1306_WHITE);
    oled.drawFastHLine(0, 49, 128, SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(2, 53);
    oled.print("KNIGHT-PCM 5102A PICO");
    oled.display();

    delay(BOOT_SPLASH_MS);

    lastActivityMs = millis();
  }

  void wakeFromSleep() {
    if (!oledReady) return;
    if (isSleeping) {
      oled.ssd1306_command(SSD1306_DISPLAYON);
      isSleeping = false;
    }
    if (isDimmed) {
      isDimmed = false;
    }
    applyOrientationAndBrightness(false);
    lastActivityMs = millis();
  }

  void applyOrientationAndBrightness(bool dimmed) {
    if (!oledReady) return;
    oled.setRotation(g_sysCfg.rotate180 ? 2 : 0);
    uint8_t contrast = dimmed ? 2 : (uint8_t)((g_sysCfg.brightnessPct * 255) / 100);
    if (contrast < 1) contrast = 1;
    oled.ssd1306_command(SSD1306_SETCONTRAST);
    oled.ssd1306_command(contrast);
  }

  void updatePowerState() {
    if (!oledReady) return;
    uint32_t now = millis();
    uint32_t idle = now - lastActivityMs;

    if (g_sysCfg.screenMode == SCR_NORMAL) {
      if (isSleeping || isDimmed) wakeFromSleep();
    } else if (g_sysCfg.screenMode == SCR_MEREDUP) {
      if (isSleeping) wakeFromSleep();
      if (!isDimmed && idle >= AUTO_DIM_MS) {
        isDimmed = true;
        applyOrientationAndBrightness(true);
      }
    } else if (g_sysCfg.screenMode == SCR_SLEEP) {
      if (!isDimmed && idle >= AUTO_DIM_MS) {
        isDimmed = true;
        applyOrientationAndBrightness(true);
      }
      if (!isSleeping && idle >= AUTO_SLEEP_MS) {
        isSleeping = true;
        oled.ssd1306_command(SSD1306_DISPLAYOFF);
      }
    }

    if (page == PAGE_MAIN && mainFocusActive && (now - focusStartedMs) >= IDLE_FOCUS_MS) {
      mainFocusActive = false;
    }
  }

  void handleInput(const EncoderEvents& ev) {
    if (ev.wokeScreen) {
      wakeFromSleep();
      return;
    }
    if (ev.step == 0 && !ev.clicked) return;

    wakeFromSleep();
    lastActivityMs = millis();

    switch (page) {
      case PAGE_MAIN:         handleMainInput(ev); break;
      case PAGE_SETTING_LIST: handleSettingInput(ev); break;
      case PAGE_PRESET_SUB:   handlePresetSubInput(ev); break;
      case PAGE_DAP_LIST:     handleDapListInput(ev); break;
      default:                handleDapDetailInput(ev); break;
    }
  }

  void render() {
    if (!oledReady || isSleeping) return;
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);

    switch (page) {
      case PAGE_MAIN:         drawMainScreen(); break;
      case PAGE_SETTING_LIST: drawSettingList(); break;
      case PAGE_PRESET_SUB:   drawPresetSub(); break;
      case PAGE_DAP_LIST:     drawDapList(); break;
      default:                drawDapDetail(); break;
    }
    oled.display();
  }

private:
  void handleMainInput(const EncoderEvents& ev) {
    if (!mainFocusActive) {
      if (ev.step != 0) {
        sendHidVolumeStep(ev.step);
      }
      if (ev.clicked) {
        mainFocusActive = true;
        mainFocusIdx    = 0;
        focusStartedMs  = millis();
      }
    } else {
      if (ev.step != 0) {
        mainFocusIdx   = (mainFocusIdx == 0) ? 1 : 0;
        focusStartedMs = millis();
      }
      if (ev.clicked) {
        mainFocusActive = false;
        cursorIdx = 0;
        scrollTop = 0;
        editingParam = false;
        page = (mainFocusIdx == 0) ? PAGE_SETTING_LIST : PAGE_DAP_LIST;
      }
    }
  }

  void drawMainScreen() {
    bool active   = g_shared.streamActive.load(std::memory_order_relaxed);
    bool muted    = g_shared.hostMuted.load(std::memory_order_relaxed);
    bool testTone = g_shared.pcmTestTone.load(std::memory_order_relaxed);
    uint8_t mode  = g_shared.dacOutputMode.load(std::memory_order_relaxed);
    uint32_t sr   = testTone ? 48000U : g_shared.sampleRateHz.load(std::memory_order_relaxed);
    uint32_t bd   = g_shared.bitDepth.load(std::memory_order_relaxed);

    oled.setCursor(0, 0);
    if (testTone) {
      oled.print("TES PCM!");
    } else if (muted) {
      oled.print("USB MUTE");
    } else if (active) {
      oled.print((mode == DAC_OUT_PICO_PWM) ? "PWM DAC*" : "PCM DAC*");
    } else {
      oled.print((mode == DAC_OUT_PICO_PWM) ? "PWM DAC " : "PCM DAC ");
    }

    oled.setCursor(62, 0);
    oled.print("[");
    oled.print(g_presets[g_sysCfg.activePresetIdx].name);
    oled.print("]");

    oled.setCursor(0, 12);
    char srBuf[28];
    uint32_t khzInt = sr / 1000U;
    uint32_t khzDec = (sr % 1000U) / 100U;
    snprintf(srBuf, sizeof(srBuf), "%lu-BIT / %lu.%lu kHz",
             (unsigned long)bd, (unsigned long)khzInt, (unsigned long)khzDec);
    oled.print(srBuf);

    if (g_activeDap.bitPerfectBypass && !testTone) {
      oled.setCursor(102, 12);
      oled.print("BYP");
    }

    if (g_sysCfg.vuMeterEnabled) {
      uint32_t vuL = g_shared.vuLeftMilli.load(std::memory_order_relaxed);
      uint32_t vuR = g_shared.vuRightMilli.load(std::memory_order_relaxed);
      int wL = (int)((vuL * 106) / 1000);
      int wR = (int)((vuR * 106) / 1000);

      oled.setCursor(0, 26); oled.print("L");
      oled.drawRect(10, 26, 110, 7, SSD1306_WHITE);
      if (wL > 0) oled.fillRect(12, 28, wL, 3, SSD1306_WHITE);

      oled.setCursor(0, 36); oled.print("R");
      oled.drawRect(10, 36, 110, 7, SSD1306_WHITE);
      if (wR > 0) oled.fillRect(12, 38, wR, 3, SSD1306_WHITE);
    } else {
      oled.drawFastHLine(0, 34, 128, SSD1306_WHITE);
      oled.setCursor(18, 38);
      oled.print(g_activeDap.bitPerfectBypass ? "BIT-PERFECT MODE" : "DSP ENGINE READY");
    }

    oled.setCursor(4, 53);
    oled.print("SETTING");
    oled.setCursor(96, 53);
    oled.print("DAP");

    if (mainFocusActive) {
      if (mainFocusIdx == 0) oled.drawRect(1, 50, 48, 13, SSD1306_WHITE);
      else                   oled.drawRect(92, 50, 27, 13, SSD1306_WHITE);
    }
  }

  static constexpr int8_t SETTING_COUNT = 8;

  void handleSettingInput(const EncoderEvents& ev) {
    if (editingParam) {
      if (ev.step != 0) {
        if (cursorIdx == 3) {
          int m = ((int)g_sysCfg.screenMode + ev.step + 3) % 3;
          g_sysCfg.screenMode = (uint8_t)m;
        } else if (cursorIdx == 4) {
          int b = (int)g_sysCfg.brightnessPct + (ev.step * 10);
          if (b < 10) b = 10;
          if (b > 100) b = 100;
          g_sysCfg.brightnessPct = (uint8_t)b;
          applyOrientationAndBrightness(false);
        }
        markConfigDirty();
      }
      if (ev.clicked) editingParam = false;
      return;
    }

    if (ev.step != 0) {
      cursorIdx = (cursorIdx + ev.step + SETTING_COUNT) % SETTING_COUNT;
      adjustScroll(SETTING_COUNT);
    }
    if (ev.clicked) {
      switch (cursorIdx) {
        case 0: {
          uint8_t nextMode = (g_sysCfg.dacOutputMode == DAC_OUT_PCM_I2S) ? DAC_OUT_PICO_PWM : DAC_OUT_PCM_I2S;
          g_sysCfg.dacOutputMode = nextMode;
          g_shared.dacOutputMode.store(nextMode, std::memory_order_release);
          if (nextMode == DAC_OUT_PICO_PWM) {
            g_shared.pcmTestTone.store(false, std::memory_order_release);
          }
          markConfigDirty();
          break;
        }
        case 1: {
          bool nextTest = !g_shared.pcmTestTone.load(std::memory_order_relaxed);
          if (nextTest) {
            g_sysCfg.dacOutputMode = DAC_OUT_PCM_I2S;
            g_shared.dacOutputMode.store(DAC_OUT_PCM_I2S, std::memory_order_release);
          }
          g_shared.pcmTestTone.store(nextTest, std::memory_order_release);
          break;
        }
        case 2:
          g_sysCfg.vuMeterEnabled = !g_sysCfg.vuMeterEnabled;
          markConfigDirty();
          break;
        case 3:
        case 4:
          editingParam = true;
          break;
        case 5:
          g_sysCfg.rotate180 = !g_sysCfg.rotate180;
          applyOrientationAndBrightness(false);
          markConfigDirty();
          break;
        case 6:
          presetSubSlot = g_sysCfg.activePresetIdx;
          cursorIdx = 0;
          scrollTop = 0;
          page = PAGE_PRESET_SUB;
          break;
        case 7:
          page = PAGE_MAIN;
          break;
      }
    }
  }

  void drawSettingList() {
    drawHeader("MENU SETTING");
    const char* scrNames[3] = { "NORMAL", "MEREDUP", "SLEEP" };
    bool testOn = g_shared.pcmTestTone.load(std::memory_order_relaxed);
    char line[24];

    for (int row = 0; row < 4; row++) {
      int idx = scrollTop + row;
      if (idx >= SETTING_COUNT) break;
      int y = 15 + row * 12;

      switch (idx) {
        case 0: snprintf(line, sizeof(line), "Output   : %s", (g_sysCfg.dacOutputMode == DAC_OUT_PICO_PWM) ? "PICO PWM" : "PCM I2S"); break;
        case 1: snprintf(line, sizeof(line), "Tes PCM  : %s", testOn ? "NADA 1kHz" : "OFF"); break;
        case 2: snprintf(line, sizeof(line), "VU Meter : %s", g_sysCfg.vuMeterEnabled ? "ON" : "OFF"); break;
        case 3: snprintf(line, sizeof(line), "Layar    : %s", scrNames[g_sysCfg.screenMode]); break;
        case 4: snprintf(line, sizeof(line), "Cerah    : %d%%", g_sysCfg.brightnessPct); break;
        case 5: snprintf(line, sizeof(line), "Putar    : %s", g_sysCfg.rotate180 ? "180" : "0"); break;
        case 6: snprintf(line, sizeof(line), "Preset   : [%s]", g_presets[g_sysCfg.activePresetIdx].name); break;
        case 7: snprintf(line, sizeof(line), "< KEMBALI"); break;
      }
      drawListRow(y, line, idx == cursorIdx, (idx == cursorIdx && editingParam));
    }
  }

  void handlePresetSubInput(const EncoderEvents& ev) {
    const int8_t N = 4;
    if (editingParam) {
      if (ev.step != 0) {
        presetSubSlot = (uint8_t)(((int)presetSubSlot + ev.step + 5) % 5);
      }
      if (ev.clicked) editingParam = false;
      return;
    }
    if (ev.step != 0) cursorIdx = (cursorIdx + ev.step + N) % N;
    if (ev.clicked) {
      if (cursorIdx == 0) {
        editingParam = true;
      } else if (cursorIdx == 1) {
        g_sysCfg.activePresetIdx = presetSubSlot;
        g_activeDap = g_presets[presetSubSlot].dap;
        publishDapConfigToCore1(g_activeDap);
        markConfigDirty();
        cursorIdx = 6;
        scrollTop = 3;
        page = PAGE_SETTING_LIST;
      } else if (cursorIdx == 2) {
        g_sysCfg.activePresetIdx = presetSubSlot;
        g_presets[presetSubSlot].dap = g_activeDap;
        saveAllToFlashNow();
        cursorIdx = 6;
        scrollTop = 3;
        page = PAGE_SETTING_LIST;
      } else {
        cursorIdx = 6;
        scrollTop = 3;
        page = PAGE_SETTING_LIST;
      }
    }
  }

  void drawPresetSub() {
    drawHeader("PRESET FLASH");
    char l0[24];
    snprintf(l0, sizeof(l0), "Slot : %s", g_presets[presetSubSlot].name);
    drawListRow(15, l0, cursorIdx == 0, cursorIdx == 0 && editingParam);
    drawListRow(27, "MUAT PRESET INI", cursorIdx == 1, false);
    drawListRow(39, "SIMPAN KE SLOT INI", cursorIdx == 2, false);
    drawListRow(51, "< KEMBALI", cursorIdx == 3, false);
  }

  static constexpr int8_t DAP_COUNT = 9;

  void handleDapListInput(const EncoderEvents& ev) {
    if (ev.step != 0) {
      cursorIdx = (cursorIdx + ev.step + DAP_COUNT) % DAP_COUNT;
      adjustScroll(DAP_COUNT);
    }
    if (ev.clicked) {
      if (cursorIdx == 8) {
        page = PAGE_MAIN;
        return;
      }
      page = (UiPage)(PAGE_DAP_EQ + cursorIdx);
      cursorIdx = 0;
      scrollTop = 0;
      editingParam = false;
    }
  }

  void drawDapList() {
    drawHeader("MENU DAP");
    const char* names[9] = {
      "5-BAND EQ", "LIMITER", "CROSSFEED", "L/R BALANCE",
      "PRE-AMP", "NIGHT/GAME", "BIT-PERFECT", "SOFT FADE", "< KEMBALI"
    };
    const bool states[8] = {
      g_activeDap.eqEnabled, g_activeDap.limiterEnabled, g_activeDap.crossfeedEnabled,
      g_activeDap.balanceEnabled, g_activeDap.preampEnabled, g_activeDap.nightEnabled,
      g_activeDap.bitPerfectBypass, g_activeDap.softFadeEnabled
    };

    char line[24];
    for (int row = 0; row < 4; row++) {
      int idx = scrollTop + row;
      if (idx >= DAP_COUNT) break;
      int y = 15 + row * 12;
      if (idx < 8) {
        snprintf(line, sizeof(line), "%-11s [%s]", names[idx], states[idx] ? "ON" : "OF");
      } else {
        snprintf(line, sizeof(line), "%s", names[idx]);
      }
      drawListRow(y, line, idx == cursorIdx, false);
    }
  }

  int8_t getDetailItemCount() {
    switch (page) {
      case PAGE_DAP_EQ:        return 7;
      case PAGE_DAP_LIMITER:   return 6;
      case PAGE_DAP_CROSSFEED: return 3;
      case PAGE_DAP_BALANCE:   return 3;
      case PAGE_DAP_PREAMP:    return 3;
      case PAGE_DAP_NIGHT:     return 3;
      case PAGE_DAP_BYPASS:    return 2;
      case PAGE_DAP_FADE:      return 3;
      default:                 return 2;
    }
  }

  void handleDapDetailInput(const EncoderEvents& ev) {
    int8_t total = getDetailItemCount();

    if (editingParam) {
      if (ev.step != 0) {
        applyDetailDelta(ev.step);
        publishDapConfigToCore1(g_activeDap);
        markConfigDirty();
      }
      if (ev.clicked) editingParam = false;
      return;
    }

    if (ev.step != 0) {
      cursorIdx = (cursorIdx + ev.step + total) % total;
      adjustScroll(total);
    }
    if (ev.clicked) {
      if (cursorIdx == 0) {
        toggleCurrentFeaturePower();
        publishDapConfigToCore1(g_activeDap);
        markConfigDirty();
      } else if (cursorIdx == total - 1) {
        cursorIdx = (int8_t)(page - PAGE_DAP_EQ);
        scrollTop = (cursorIdx > 3) ? (cursorIdx - 3) : 0;
        page = PAGE_DAP_LIST;
      } else {
        editingParam = true;
      }
    }
  }

  void toggleCurrentFeaturePower() {
    switch (page) {
      case PAGE_DAP_EQ:        g_activeDap.eqEnabled        = !g_activeDap.eqEnabled; break;
      case PAGE_DAP_LIMITER:   g_activeDap.limiterEnabled   = !g_activeDap.limiterEnabled; break;
      case PAGE_DAP_CROSSFEED: g_activeDap.crossfeedEnabled = !g_activeDap.crossfeedEnabled; break;
      case PAGE_DAP_BALANCE:   g_activeDap.balanceEnabled   = !g_activeDap.balanceEnabled; break;
      case PAGE_DAP_PREAMP:    g_activeDap.preampEnabled    = !g_activeDap.preampEnabled; break;
      case PAGE_DAP_NIGHT:     g_activeDap.nightEnabled     = !g_activeDap.nightEnabled; break;
      case PAGE_DAP_BYPASS:    g_activeDap.bitPerfectBypass = !g_activeDap.bitPerfectBypass; break;
      case PAGE_DAP_FADE:      g_activeDap.softFadeEnabled  = !g_activeDap.softFadeEnabled; break;
      default: break;
    }
  }

  void applyDetailDelta(int8_t step) {
    auto clampI16 = [](int16_t v, int16_t mn, int16_t mx) {
      return (v < mn) ? mn : ((v > mx) ? mx : v);
    };

    switch (page) {
      case PAGE_DAP_EQ: {
        int b = cursorIdx - 1;
        if (b >= 0 && b < 5) {
          g_activeDap.eqGain01dB[b] = clampI16(g_activeDap.eqGain01dB[b] + step * 5, -120, 120);
          if (g_activeDap.eqGain01dB[b] != 0) {
            g_activeDap.eqEnabled = true;
          }
        }
        break;
      }
      case PAGE_DAP_LIMITER: {
        if (cursorIdx == 1) {
          g_activeDap.limiterMode = (uint8_t)(((int)g_activeDap.limiterMode + step + 3) % 3);
          if (g_activeDap.limiterMode != LIM_MODE_OFF) {
            g_activeDap.limiterEnabled = true;
          }
        } else if (cursorIdx == 2) {
          g_activeDap.limiterThresh01dB = clampI16(g_activeDap.limiterThresh01dB + step * 5, -240, 0);
        } else if (cursorIdx == 3) {
          int v = (int)g_activeDap.limiterAttackMs + step;
          g_activeDap.limiterAttackMs = (uint16_t)clampI16(v, 1, 50);
        } else if (cursorIdx == 4) {
          int v = (int)g_activeDap.limiterReleaseMs + step * 10;
          g_activeDap.limiterReleaseMs = (uint16_t)clampI16(v, 10, 500);
        }
        break;
      }
      case PAGE_DAP_CROSSFEED:
        g_activeDap.crossfeedLevelPct = (uint8_t)clampI16((int16_t)g_activeDap.crossfeedLevelPct + step * 5, 10, 100);
        g_activeDap.crossfeedEnabled  = true;
        break;
      case PAGE_DAP_BALANCE:
        g_activeDap.balance01dB = clampI16(g_activeDap.balance01dB + step * 5, -60, 60);
        if (g_activeDap.balance01dB != 0) {
          g_activeDap.balanceEnabled = true;
        }
        break;
      case PAGE_DAP_PREAMP:
        g_activeDap.preamp01dB = clampI16(g_activeDap.preamp01dB + step * 5, -180, 120);
        if (g_activeDap.preamp01dB != 0) {
          g_activeDap.preampEnabled = true;
        }
        break;
      case PAGE_DAP_NIGHT:
        g_activeDap.nightIntensityPct = (uint8_t)clampI16((int16_t)g_activeDap.nightIntensityPct + step * 5, 10, 100);
        g_activeDap.nightEnabled      = true;
        break;
      case PAGE_DAP_FADE:
        g_activeDap.softFadeMs = (uint16_t)clampI16((int16_t)g_activeDap.softFadeMs + step * 10, 10, 200);
        break;
      default:
        break;
    }
  }

  void drawDapDetail() {
    const char* titles[] = {
      "5-BAND EQ", "DIGITAL LIMITER", "CROSSFEED", "L/R BALANCE",
      "PRE-AMP GAIN", "NIGHT / GAMING", "BIT-PERFECT", "SOFT FADE"
    };
    const bool en[] = {
      g_activeDap.eqEnabled, g_activeDap.limiterEnabled, g_activeDap.crossfeedEnabled,
      g_activeDap.balanceEnabled, g_activeDap.preampEnabled, g_activeDap.nightEnabled,
      g_activeDap.bitPerfectBypass, g_activeDap.softFadeEnabled
    };
    int fi = (int)page - (int)PAGE_DAP_EQ;
    drawHeader(titles[fi]);

    if (page == PAGE_DAP_LIMITER) {
      uint32_t gr = g_shared.limiterGr01dB.load(std::memory_order_relaxed);
      char grTxt[14];
      snprintf(grTxt, sizeof(grTxt), "GR:-%lu.%lu",
               (unsigned long)(gr / 10U), (unsigned long)(gr % 10U));
      oled.setCursor(82, 1);
      oled.print(grTxt);
    }

    int8_t total = getDetailItemCount();
    char line[24];

    for (int row = 0; row < 4; row++) {
      int idx = scrollTop + row;
      if (idx >= total) break;
      int y = 15 + row * 12;

      if (idx == 0) {
        snprintf(line, sizeof(line), "Status : [ %s ]", en[fi] ? "ON" : "OFF");
      } else if (idx == total - 1) {
        snprintf(line, sizeof(line), "< KEMBALI");
      } else {
        formatDetailParam(idx, line, sizeof(line));
      }
      drawListRow(y, line, idx == cursorIdx, (idx == cursorIdx && editingParam));
    }
  }

  void formatDetailParam(int idx, char* out, size_t sz) {
    switch (page) {
      case PAGE_DAP_EQ: {
        const char* bNames[5] = { "60Hz ", "230Hz", "910Hz", "3.6k ", "14k  " };
        int b = idx - 1;
        int16_t v = g_activeDap.eqGain01dB[b];
        char sign = (v < 0) ? '-' : '+';
        int absV = (v < 0) ? -v : v;
        snprintf(out, sz, "%s : %c%d.%d dB", bNames[b], sign, absV / 10, absV % 10);
        break;
      }
      case PAGE_DAP_LIMITER: {
        const char* mNames[3] = { "OFF", "SOFT", "HARD" };
        if (idx == 1) {
          snprintf(out, sz, "Mode   : %s", mNames[g_activeDap.limiterMode]);
        } else if (idx == 2) {
          int16_t th = g_activeDap.limiterThresh01dB;
          char sign = (th < 0) ? '-' : '+';
          int absTh = (th < 0) ? -th : th;
          snprintf(out, sz, "Thresh : %c%d.%d dB", sign, absTh / 10, absTh % 10);
        } else if (idx == 3) {
          snprintf(out, sz, "Attack : %u ms", (unsigned int)g_activeDap.limiterAttackMs);
        } else if (idx == 4) {
          snprintf(out, sz, "Release: %u ms", (unsigned int)g_activeDap.limiterReleaseMs);
        }
        break;
      }
      case PAGE_DAP_CROSSFEED:
        snprintf(out, sz, "Mix    : %u%%", (unsigned int)g_activeDap.crossfeedLevelPct);
        break;
      case PAGE_DAP_BALANCE: {
        int16_t bal = g_activeDap.balance01dB;
        char sign = (bal < 0) ? '-' : '+';
        int absBal = (bal < 0) ? -bal : bal;
        snprintf(out, sz, "Geser  : %c%d.%d dB", sign, absBal / 10, absBal % 10);
        break;
      }
      case PAGE_DAP_PREAMP: {
        int16_t pre = g_activeDap.preamp01dB;
        char sign = (pre < 0) ? '-' : '+';
        int absPre = (pre < 0) ? -pre : pre;
        snprintf(out, sz, "Gain   : %c%d.%d dB", sign, absPre / 10, absPre % 10);
        break;
      }
      case PAGE_DAP_NIGHT:
        snprintf(out, sz, "Level  : %u%%", (unsigned int)g_activeDap.nightIntensityPct);
        break;
      case PAGE_DAP_FADE:
        snprintf(out, sz, "Durasi : %u ms", (unsigned int)g_activeDap.softFadeMs);
        break;
      default:
        out[0] = '\0';
        break;
    }
  }

  void adjustScroll(int8_t total) {
    if (cursorIdx < scrollTop) scrollTop = cursorIdx;
    if (cursorIdx >= scrollTop + 4) scrollTop = cursorIdx - 3;
    if (scrollTop < 0) scrollTop = 0;
    if (total <= 4) scrollTop = 0;
  }

  void drawHeader(const char* title) {
    oled.setCursor(0, 1);
    oled.print(title);
    oled.drawFastHLine(0, 11, 128, SSD1306_WHITE);
  }

  void drawListRow(int y, const char* text, bool focused, bool editing) {
    if (editing) {
      oled.fillRect(0, y - 1, 128, 11, SSD1306_WHITE);
      oled.setTextColor(SSD1306_BLACK);
      oled.setCursor(4, y + 1);
      oled.print(text);
      oled.setTextColor(SSD1306_WHITE);
    } else {
      if (focused) {
        oled.drawRect(0, y - 1, 128, 11, SSD1306_WHITE);
      }
      oled.setCursor(4, y + 1);
      oled.print(text);
    }
  }
};
