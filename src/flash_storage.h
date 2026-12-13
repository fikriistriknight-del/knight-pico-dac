#pragma once
#include <Arduino.h>
#include <EEPROM.h>
#include <stddef.h>
#include "config.h"
#include "dsp_audio.h"

#define FLASH_MAGIC_CODE  0x4B4E4754UL // "KNGT"
#define FLASH_STRUCT_VER  0x0002
#define EEPROM_TOTAL_SIZE 2048

static bool     s_flashDirty = false;
static uint32_t s_lastKnobChangeMs = 0;

static uint32_t calcCrc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
    }
  }
  return ~crc;
}

inline void markConfigDirty() {
  s_flashDirty = true;
  s_lastKnobChangeMs = millis();
}

inline void saveAllToFlashNow() {
  FlashImage img = {};
  img.magic   = FLASH_MAGIC_CODE;
  img.version = FLASH_STRUCT_VER;
  img.sys     = g_sysCfg;
  for (int i = 0; i < 5; i++) {
    img.presets[i] = g_presets[i];
  }
  img.crc32 = calcCrc32((const uint8_t*)&img, offsetof(FlashImage, crc32));

  g_shared.flashSyncMute.store(true, std::memory_order_release);
  delay(45);

  EEPROM.put(0, img);
  EEPROM.commit();

  g_shared.flashSyncMute.store(false, std::memory_order_release);
  s_flashDirty = false;
}

inline void loadAllFromFlash() {
  EEPROM.begin(EEPROM_TOTAL_SIZE);
  FlashImage img = {};
  EEPROM.get(0, img);

  uint32_t expectedCrc = calcCrc32((const uint8_t*)&img, offsetof(FlashImage, crc32));
  if (img.magic == FLASH_MAGIC_CODE && img.version == FLASH_STRUCT_VER && img.crc32 == expectedCrc) {
    g_sysCfg = img.sys;
    if (g_sysCfg.activePresetIdx >= 5) g_sysCfg.activePresetIdx = 0;
    if (g_sysCfg.brightnessPct < 10 || g_sysCfg.brightnessPct > 100) g_sysCfg.brightnessPct = 80;
    if (g_sysCfg.vuSensitivityPct < 50 || g_sysCfg.vuSensitivityPct > 400) g_sysCfg.vuSensitivityPct = 100;
    if (g_sysCfg.bootLogoMs > 5000) g_sysCfg.bootLogoMs = BOOT_SPLASH_MS;
    for (int i = 0; i < 5; i++) {
      g_presets[i] = img.presets[i];
      g_presets[i].name[9] = '\0';
    }
  } else {
    initDefaultPresets(g_sysCfg, g_presets);
    saveAllToFlashNow();
  }

  g_activeDap = g_presets[g_sysCfg.activePresetIdx].dap;
  publishDapConfigToCore1(g_activeDap, g_shared.sampleRateHz.load(std::memory_order_acquire));
}

inline void processFlashAutoSave() {
  if (!s_flashDirty) return;
  if ((millis() - s_lastKnobChangeMs) >= FLASH_SAVE_DELAY) {
    saveAllToFlashNow();
  }
}
