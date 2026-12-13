#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config.h"

class DisplayUi {
public:
  Adafruit_SSD1306 oled{OLED_WIDTH, OLED_HEIGHT, &Wire, -1};

  uint32_t lastActivityMs = 0;
  bool     isDimmed       = false;
  bool     isSleeping     = false;
  bool     oledReady      = false;

  int      peakHoldL      = 0;
  int      peakHoldR      = 0;
  uint8_t  peakTimerL     = 0;
  uint8_t  peakTimerR     = 0;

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
    // BOOT SCREEN - DURASI SESUAI SETELAN FLASH (g_sysCfg.bootLogoMs)
    // ------------------------------------------------------------------------
    if (g_sysCfg.bootLogoMs > 0) {
      oled.clearDisplay();
      oled.drawBitmap(0, 0, knight_logo, 128, 48, SSD1306_WHITE);
      oled.drawFastHLine(0, 49, 128, SSD1306_WHITE);
      oled.setTextSize(1);
      oled.setTextColor(SSD1306_WHITE);
      oled.setCursor(2, 53);
      oled.print("KNIGHT-PCM 5102A PICO");
      oled.display();

      delay(g_sysCfg.bootLogoMs);
    }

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

  void sleepNow() {
    if (!oledReady) return;
    isSleeping = true;
    oled.ssd1306_command(SSD1306_DISPLAYOFF);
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
  }

  void render() {
    if (!oledReady || isSleeping) return;
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    drawMainScreen();
    oled.display();
  }

private:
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
      uint32_t sens = g_sysCfg.vuSensitivityPct;
      uint32_t vuL  = (g_shared.vuLeftMilli.load(std::memory_order_relaxed) * sens) / 100U;
      uint32_t vuR  = (g_shared.vuRightMilli.load(std::memory_order_relaxed) * sens) / 100U;
      if (vuL > 1000U) vuL = 1000U;
      if (vuR > 1000U) vuR = 1000U;

      int wL = (int)((vuL * 106U) / 1000U);
      int wR = (int)((vuR * 106U) / 1000U);

      // Peak Hold L
      if (wL >= peakHoldL) {
        peakHoldL  = wL;
        peakTimerL = 18;
      } else if (peakTimerL > 0) {
        peakTimerL--;
      } else if (peakHoldL > 0) {
        peakHoldL -= 2;
        if (peakHoldL < 0) peakHoldL = 0;
      }

      // Peak Hold R
      if (wR >= peakHoldR) {
        peakHoldR  = wR;
        peakTimerR = 18;
      } else if (peakTimerR > 0) {
        peakTimerR--;
      } else if (peakHoldR > 0) {
        peakHoldR -= 2;
        if (peakHoldR < 0) peakHoldR = 0;
      }

      oled.setCursor(0, 26); oled.print("L");
      oled.drawRect(10, 26, 110, 7, SSD1306_WHITE);
      if (wL > 0) oled.fillRect(12, 28, wL, 3, SSD1306_WHITE);
      if (peakHoldL > 1) oled.drawFastVLine(11 + peakHoldL, 27, 5, SSD1306_WHITE);

      oled.setCursor(0, 36); oled.print("R");
      oled.drawRect(10, 36, 110, 7, SSD1306_WHITE);
      if (wR > 0) oled.fillRect(12, 38, wR, 3, SSD1306_WHITE);
      if (peakHoldR > 1) oled.drawFastVLine(11 + peakHoldR, 37, 5, SSD1306_WHITE);
    } else {
      oled.drawFastHLine(0, 34, 128, SSD1306_WHITE);
      oled.setCursor(18, 38);
      oled.print(g_activeDap.bitPerfectBypass ? "BIT-PERFECT MODE" : "DSP ENGINE READY");
    }

    // Baris status bawah: indikator modul DSP aktif
    oled.drawFastHLine(0, 50, 128, SSD1306_WHITE);
    oled.setCursor(0, 54);
    if (g_activeDap.bitPerfectBypass) {
      oled.print("DIRECT BIT-PERFECT");
    } else {
      char dspBar[24];
      snprintf(dspBar, sizeof(dspBar), "EQ:%s LIM:%s CF:%s",
               g_activeDap.eqEnabled ? "ON" : "OF",
               g_activeDap.limiterEnabled ? "ON" : "OF",
               g_activeDap.crossfeedEnabled ? "ON" : "OF");
      oled.print(dspBar);
    }
  }
};
