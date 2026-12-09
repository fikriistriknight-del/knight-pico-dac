#include <Arduino.h>
#include <I2S.h>
#include "config.h"
#include "usb_audio_hid.h"
#include "dsp_audio.h"
#include "flash_storage.h"
#include "encoder_ky040.h"
#include "ui_display.h"

// ============================================================================
// INSTANCE GLOBAL
// ============================================================================
SharedAudioState g_shared;
SystemConfig     g_sysCfg;
DapConfig        g_activeDap;
PresetSlot       g_presets[5];

volatile uint32_t g_dspSnapshotSeq = 0;
DapConfig         g_dspStagingCopy;

AudioRingBuffer    g_audioRing;
Adafruit_USBD_UAC1 g_usbAudio;
Adafruit_USBD_HID  g_usbHid;

static Ky040Encoder g_encoder;
static DisplayUi    g_ui;
static DspEngine    g_dsp;
static I2S          g_i2s(OUTPUT);

static volatile bool g_core0SetupDone = false;
static volatile bool g_core1Ready     = false;

// ============================================================================
// CORE 0: SETUP & LOOP (USB HID/CTRL, OLED I2C, ENCODER KY-040, FLASH)
// ============================================================================
void setup() {
  // 1. Muat konfigurasi & preset permanen dari Flash RP2040 sebelum Core 1 aktif
  loadAllFromFlash();

  // 2. Inisialisasi USB UAC1 (24-bit/44.1k-96k) + HID Consumer Control
  initUsbComposite();

  // 3. Inisialisasi Encoder KY-040 & OLED SSD1306 (Boot Screen Knight 1.5s)
  g_encoder.begin();
  g_ui.begin();

  // 4. Beri sinyal ke Core 1 bahwa EEPROM & USB siap
  g_core0SetupDone = true;
}

void loop() {
  static uint32_t lastUiRefreshMs = 0;

  EncoderEvents ev = g_encoder.poll(g_ui.isSleeping);
  g_ui.handleInput(ev);

  g_ui.updatePowerState();

  processFlashAutoSave();

  uint32_t now = millis();
  if ((now - lastUiRefreshMs) >= 40) {
    lastUiRefreshMs = now;
    g_ui.render();
  }
}

// ============================================================================
// CORE 1: SETUP & LOOP AUDIO REAL-TIME (BERJALAN PENUH DARI SRAM)
// ============================================================================
void setup1() {
  while (!g_core0SetupDone) {
    delay(1);
  }

  g_i2s.setDATA(PIN_I2S_DIN);
  g_i2s.setBCLK(PIN_I2S_BCK); // LRCK otomatis berada di PIN_I2S_BCK + 1 (GP11)
  g_i2s.setBitsPerSample(32);
  g_i2s.setBuffers(8, 256);
  g_i2s.begin(48000);

  g_dsp.init(48000);
  g_core1Ready = true;
}

void __not_in_flash_func(loop1)() {
  static uint32_t activeSr = 48000;
  static int32_t  lastInL  = 0;
  static int32_t  lastInR  = 0;

  uint32_t hostSr = g_shared.sampleRateHz.load(std::memory_order_acquire);
  if (hostSr != activeSr) {
    g_i2s.end();
    g_i2s.setDATA(PIN_I2S_DIN);
    g_i2s.setBCLK(PIN_I2S_BCK);
    g_i2s.setBitsPerSample(32);
    g_i2s.setBuffers(8, 256);
    g_i2s.begin(hostSr);
    activeSr = hostSr;
  }

  g_dsp.syncParameters(activeSr);

  bool streamOn   = g_shared.streamActive.load(std::memory_order_acquire);
  bool hostMute   = g_shared.hostMuted.load(std::memory_order_acquire);
  bool flashMute  = g_shared.flashSyncMute.load(std::memory_order_acquire);
  bool targetPlay = streamOn && !hostMute && !flashMute;

  StereoSample24 sample;
  if (g_audioRing.pop(sample)) {
    lastInL = sample.l;
    lastInR = sample.r;

    int32_t outL, outR;
    g_dsp.processFrame(sample.l, sample.r, targetPlay, outL, outR);
    g_i2s.write(outL, true);
    g_i2s.write(outR, true);
  } else {
    int32_t outL, outR;
    g_dsp.processFrame(lastInL, lastInR, false, outL, outR);
    lastInL = 0;
    lastInR = 0;
    g_i2s.write(outL, true);
    g_i2s.write(outR, true);
  }
}
