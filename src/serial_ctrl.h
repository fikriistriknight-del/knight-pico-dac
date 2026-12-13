#pragma once
#include <Arduino.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include "config.h"
#include "flash_storage.h"
#include "ui_display.h"

class SerialController {
public:
  void begin() {
    Serial.begin(115200);
  }

  void poll(DisplayUi& ui) {
    while (Serial.available() > 0) {
      char c = (char)Serial.read();
      if (c == '\r' || c == '\n') {
        if (_len > 0) {
          _buf[_len] = '\0';
          processLine(_buf, ui);
          _len = 0;
        }
      } else if (_len < sizeof(_buf) - 1) {
        _buf[_len++] = c;
      }
    }
  }

private:
  char   _buf[96];
  size_t _len = 0;

  static int16_t clamp16(int32_t v, int16_t mn, int16_t mx) {
    if (v < mn) return mn;
    if (v > mx) return mx;
    return (int16_t)v;
  }

  static void strToUpper(char* s) {
    while (*s) {
      *s = (char)toupper((unsigned char)*s);
      s++;
    }
  }

  // Mengubah teks dB seperti "-4.5" atau "5,5" menjadi satuan 0.1 dB (-45 / 55)
  static int16_t parseDb01(const char* s) {
    if (!s) return 0;
    while (*s == ' ' || *s == '\t') s++;
    int sign = 1;
    if (*s == '-') { sign = -1; s++; }
    else if (*s == '+') { s++; }

    int32_t whole = 0;
    while (*s >= '0' && *s <= '9') {
      whole = whole * 10 + (*s - '0');
      s++;
    }
    int32_t tenth = 0;
    if (*s == '.' || *s == ',') {
      s++;
      if (*s >= '0' && *s <= '9') {
        tenth = (*s - '0');
      }
    }
    return clamp16(sign * (whole * 10 + tenth), -300, 300);
  }

  static bool isOnStr(const char* s) {
    return (strcmp(s, "ON") == 0 || strcmp(s, "1") == 0 || strcmp(s, "TRUE") == 0);
  }

  void processLine(char* line, DisplayUi& ui) {
    strToUpper(line);
    char* tok[8] = { nullptr };
    int nTok = 0;
    char* p = strtok(line, " \t");
    while (p && nTok < 8) {
      tok[nTok++] = p;
      p = strtok(nullptr, " \t");
    }
    if (nTok == 0) return;

    const char* cmd = tok[0];

    // 1. BANTUAN & STATUS
    if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "?") == 0) {
      printHelp();
      return;
    }
    if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "INFO") == 0) {
      printStatus();
      return;
    }

    // 2. PRESET CEPAT (P1..P5 / LOAD 1..5 / SAVE 1..5 / RESET)
    if (strlen(cmd) == 2 && cmd[0] == 'P' && cmd[1] >= '1' && cmd[1] <= '5') {
      loadPresetSlot((uint8_t)(cmd[1] - '1'), ui);
      return;
    }
    if (strcmp(cmd, "LOAD") == 0 && nTok >= 2) {
      int idx = atoi(tok[1]) - 1;
      if (idx >= 0 && idx < 5) loadPresetSlot((uint8_t)idx, ui);
      return;
    }
    if (strcmp(cmd, "SAVE") == 0) {
      int idx = (nTok >= 2) ? (atoi(tok[1]) - 1) : (int)g_sysCfg.activePresetIdx;
      if (idx >= 0 && idx < 5) {
        g_sysCfg.activePresetIdx = (uint8_t)idx;
        g_presets[idx].dap = g_activeDap;
        saveAllToFlashNow();
        ui.wakeFromSleep();
        Serial.print("OK: Tersimpan ke ");
        Serial.println(g_presets[idx].name);
      }
      return;
    }
    if (strcmp(cmd, "RESET") == 0) {
      initDefaultPresets(g_sysCfg, g_presets);
      g_activeDap = g_presets[0].dap;
      publishDapConfigToCore1(g_activeDap);
      g_shared.dacOutputMode.store(g_sysCfg.dacOutputMode, std::memory_order_release);
      saveAllToFlashNow();
      ui.wakeFromSleep();
      Serial.println("OK: Semua preset direset ke default");
      return;
    }

    // 3. OUTPUT & TES NADA 1kHz
    if (strcmp(cmd, "OUT") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "PCM") == 0 || strcmp(tok[1], "I2S") == 0) {
        g_sysCfg.dacOutputMode = DAC_OUT_PCM_I2S;
        g_shared.dacOutputMode.store(DAC_OUT_PCM_I2S, std::memory_order_release);
        markConfigDirty();
        ui.wakeFromSleep();
        Serial.println("OK: Output = PCM I2S (GP9/10/11)");
      } else if (strcmp(tok[1], "PWM") == 0) {
        g_sysCfg.dacOutputMode = DAC_OUT_PICO_PWM;
        g_shared.dacOutputMode.store(DAC_OUT_PICO_PWM, std::memory_order_release);
        g_shared.pcmTestTone.store(false, std::memory_order_release);
        markConfigDirty();
        ui.wakeFromSleep();
        Serial.println("OK: Output = PICO PWM (GP18/19)");
      }
      return;
    }
    if (strcmp(cmd, "TEST") == 0 && nTok >= 2) {
      bool on = isOnStr(tok[1]);
      if (on) {
        g_sysCfg.dacOutputMode = DAC_OUT_PCM_I2S;
        g_shared.dacOutputMode.store(DAC_OUT_PCM_I2S, std::memory_order_release);
      }
      g_shared.pcmTestTone.store(on, std::memory_order_release);
      ui.wakeFromSleep();
      Serial.println(on ? "OK: Tes Nada 1kHz = ON" : "OK: Tes Nada 1kHz = OFF");
      return;
    }

    // 4. LAYAR OLED (VU, SCR, BRI, ROT, WAKE)
    if (strcmp(cmd, "VU") == 0 && nTok >= 2) {
      g_sysCfg.vuMeterEnabled = isOnStr(tok[1]);
      markConfigDirty();
      ui.wakeFromSleep();
      Serial.println(g_sysCfg.vuMeterEnabled ? "OK: VU Meter = ON" : "OK: VU Meter = OFF");
      return;
    }
    if (strcmp(cmd, "WAKE") == 0) {
      ui.wakeFromSleep();
      Serial.println("OK: Layar OLED aktif");
      return;
    }
    if (strcmp(cmd, "SCR") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "NORMAL") == 0) {
        g_sysCfg.screenMode = SCR_NORMAL;
        ui.wakeFromSleep();
      } else if (strcmp(tok[1], "DIM") == 0 || strcmp(tok[1], "MEREDUP") == 0) {
        g_sysCfg.screenMode = SCR_MEREDUP;
        ui.wakeFromSleep();
      } else if (strcmp(tok[1], "SLEEP") == 0 || strcmp(tok[1], "OFF") == 0) {
        g_sysCfg.screenMode = SCR_SLEEP;
        ui.sleepNow();
      }
      markConfigDirty();
      Serial.println("OK: Mode layar diperbarui");
      return;
    }
    if (strcmp(cmd, "BRI") == 0 && nTok >= 2) {
      int b = atoi(tok[1]);
      if (b < 10) b = 10;
      if (b > 100) b = 100;
      g_sysCfg.brightnessPct = (uint8_t)b;
      ui.wakeFromSleep();
      markConfigDirty();
      Serial.print("OK: Kecerahan = ");
      Serial.print(b);
      Serial.println("%");
      return;
    }
    if (strcmp(cmd, "ROT") == 0 && nTok >= 2) {
      g_sysCfg.rotate180 = (atoi(tok[1]) == 180 || isOnStr(tok[1]));
      ui.wakeFromSleep();
      markConfigDirty();
      Serial.println(g_sysCfg.rotate180 ? "OK: Rotasi = 180" : "OK: Rotasi = 0");
      return;
    }

    // 5. 5-BAND EQUALIZER (EQ ON/OFF/FLAT atau EQ b1 b2 b3 b4 b5, atau EQB 1..5 dB)
    if (strcmp(cmd, "EQ") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "FLAT") == 0 || strcmp(tok[1], "RESET") == 0) {
        for (int i = 0; i < 5; i++) g_activeDap.eqGain01dB[i] = 0;
        g_activeDap.eqEnabled = false;
      } else if (nTok >= 6) {
        for (int i = 0; i < 5; i++) {
          g_activeDap.eqGain01dB[i] = clamp16(parseDb01(tok[i + 1]), -120, 120);
        }
        g_activeDap.eqEnabled = true;
      } else {
        g_activeDap.eqEnabled = isOnStr(tok[1]);
      }
      commitDapChange(ui);
      Serial.println("OK: 5-Band EQ diperbarui");
      return;
    }
    if (strcmp(cmd, "EQB") == 0 && nTok >= 3) {
      int band = atoi(tok[1]) - 1;
      if (band >= 0 && band < 5) {
        g_activeDap.eqGain01dB[band] = clamp16(parseDb01(tok[2]), -120, 120);
        if (g_activeDap.eqGain01dB[band] != 0) g_activeDap.eqEnabled = true;
        commitDapChange(ui);
        Serial.println("OK: Band EQ diperbarui");
      }
      return;
    }

    // 6. DSP LAINNYA (BYP, PRE, BAL, CF, NIGHT, LIM, FADE)
    if (strcmp(cmd, "BYP") == 0 && nTok >= 2) {
      g_activeDap.bitPerfectBypass = isOnStr(tok[1]);
      commitDapChange(ui);
      Serial.println(g_activeDap.bitPerfectBypass ? "OK: Bit-Perfect = ON" : "OK: Bit-Perfect = OFF");
      return;
    }
    if (strcmp(cmd, "PRE") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.preampEnabled = false;
      } else if (strcmp(tok[1], "ON") == 0) {
        g_activeDap.preampEnabled = true;
      } else {
        g_activeDap.preamp01dB = clamp16(parseDb01(tok[1]), -180, 120);
        g_activeDap.preampEnabled = (g_activeDap.preamp01dB != 0);
      }
      commitDapChange(ui);
      Serial.println("OK: Pre-Amp diperbarui");
      return;
    }
    if (strcmp(cmd, "BAL") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.balanceEnabled = false;
      } else if (strcmp(tok[1], "ON") == 0) {
        g_activeDap.balanceEnabled = true;
      } else {
        g_activeDap.balance01dB = clamp16(parseDb01(tok[1]), -60, 60);
        g_activeDap.balanceEnabled = (g_activeDap.balance01dB != 0);
      }
      commitDapChange(ui);
      Serial.println("OK: L/R Balance diperbarui");
      return;
    }
    if (strcmp(cmd, "CF") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.crossfeedEnabled = false;
      } else if (strcmp(tok[1], "ON") == 0) {
        g_activeDap.crossfeedEnabled = true;
      } else {
        g_activeDap.crossfeedLevelPct = (uint8_t)clamp16(atoi(tok[1]), 10, 100);
        g_activeDap.crossfeedEnabled = true;
      }
      commitDapChange(ui);
      Serial.println("OK: Crossfeed diperbarui");
      return;
    }
    if (strcmp(cmd, "NIGHT") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.nightEnabled = false;
      } else if (strcmp(tok[1], "ON") == 0) {
        g_activeDap.nightEnabled = true;
      } else {
        g_activeDap.nightIntensityPct = (uint8_t)clamp16(atoi(tok[1]), 10, 100);
        g_activeDap.nightEnabled = true;
      }
      commitDapChange(ui);
      Serial.println("OK: Night/Gaming mode diperbarui");
      return;
    }
    if (strcmp(cmd, "LIM") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.limiterEnabled = false;
        g_activeDap.limiterMode = LIM_MODE_OFF;
      } else if (strcmp(tok[1], "HARD") == 0) {
        g_activeDap.limiterEnabled = true;
        g_activeDap.limiterMode = LIM_MODE_HARD;
      } else {
        g_activeDap.limiterEnabled = true;
        g_activeDap.limiterMode = LIM_MODE_SOFT;
      }
      commitDapChange(ui);
      Serial.println("OK: Limiter diperbarui");
      return;
    }
    if (strcmp(cmd, "LIMTH") == 0 && nTok >= 2) {
      g_activeDap.limiterThresh01dB = clamp16(parseDb01(tok[1]), -240, 0);
      commitDapChange(ui);
      Serial.println("OK: Limiter Threshold diperbarui");
      return;
    }
    if (strcmp(cmd, "FADE") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.softFadeEnabled = false;
      } else if (strcmp(tok[1], "ON") == 0) {
        g_activeDap.softFadeEnabled = true;
      } else {
        g_activeDap.softFadeMs = (uint16_t)clamp16(atoi(tok[1]), 10, 200);
        g_activeDap.softFadeEnabled = true;
      }
      commitDapChange(ui);
      Serial.println("OK: Soft Fade diperbarui");
      return;
    }

    Serial.println("Perintah tidak dikenal. Ketik HELP untuk daftar perintah.");
  }

  void loadPresetSlot(uint8_t idx, DisplayUi& ui) {
    g_sysCfg.activePresetIdx = idx;
    g_activeDap = g_presets[idx].dap;
    commitDapChange(ui);
    Serial.print("OK: Preset aktif = ");
    Serial.println(g_presets[idx].name);
  }

  void commitDapChange(DisplayUi& ui) {
    publishDapConfigToCore1(g_activeDap);
    markConfigDirty();
    ui.wakeFromSleep();
  }

  void printStatus() {
    Serial.println("=== KNIGHT-PCM 5102A PICO ===");
    Serial.print("CPU    : "); Serial.print(rp2040.f_cpu() / 1000000UL); Serial.println(" MHz (OC)");
    Serial.print("Preset : "); Serial.println(g_presets[g_sysCfg.activePresetIdx].name);
    Serial.print("Rate   : "); Serial.print(g_shared.sampleRateHz.load()); Serial.println(" Hz");
    Serial.print("Output : "); Serial.println(g_sysCfg.dacOutputMode == DAC_OUT_PCM_I2S ? "PCM I2S" : "PICO PWM");
    Serial.print("Bypass : "); Serial.println(g_activeDap.bitPerfectBypass ? "ON" : "OFF");
    Serial.print("EQ ("); Serial.print(g_activeDap.eqEnabled ? "ON" : "OFF"); Serial.print("): ");
    for (int i = 0; i < 5; i++) {
      Serial.print(g_activeDap.eqGain01dB[i] / 10.0f, 1);
      Serial.print(i < 4 ? " | " : " dB\n");
    }
    Serial.print("Preamp : "); Serial.print(g_activeDap.preamp01dB / 10.0f, 1); Serial.println(" dB");
    Serial.print("CF/NGT : "); Serial.print(g_activeDap.crossfeedEnabled ? "CF:ON " : "CF:OFF ");
    Serial.println(g_activeDap.nightEnabled ? "NGT:ON" : "NGT:OFF");
  }

  void printHelp() {
    Serial.println("=== DAFTAR PERINTAH KNIGHT DAC ===");
    Serial.println("P1..P5          : Muat preset 1-5");
    Serial.println("SAVE [1..5]     : Simpan ke slot flash");
    Serial.println("EQ b1 b2 b3 b4 b5 : Set EQ dB (60/230/910/3.6k/14k)");
    Serial.println("EQ ON/OFF/FLAT  : Toggle/reset EQ");
    Serial.println("BYP ON/OFF      : Bit-Perfect Bypass");
    Serial.println("PRE <-18..12>   : Pre-Amp gain dB");
    Serial.println("CF <10..100/OFF>: Crossfeed %");
    Serial.println("NIGHT <10..100/OFF>: Night/Gaming mode");
    Serial.println("LIM SOFT/HARD/OFF : Digital Limiter");
    Serial.println("TEST ON/OFF     : Nada tes sinus 1kHz");
    Serial.println("OUT PCM/PWM     : Pilih output I2S/PWM");
    Serial.println("SCR NORMAL/DIM/SLEEP | BRI 10..100 | ROT 0/180");
    Serial.println("STATUS          : Cek frekuensi OC & konfigurasi aktif");
  }
};
