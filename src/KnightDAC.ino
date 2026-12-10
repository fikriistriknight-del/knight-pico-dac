#include <Arduino.h>
#include <PWMAudio.h>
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

// PWM Audio Stereo Bawaan Pico: GP18 = Kanal Kiri (L), GP19 = Kanal Kanan (R)
static PWMAudio     g_pwm(18, true);

static volatile bool g_core0SetupDone = false;
static volatile bool g_core1Ready     = false;

// ============================================================================
// CORE 0: SETUP & LOOP (USB HID/CTRL, OLED I2C, ENCODER KY-040, FLASH)
// ============================================================================
void setup() {
  loadAllFromFlash();
  initUsbComposite();

  g_encoder.begin();
  g_ui.begin();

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
// CORE 1: SETUP & LOOP AUDIO REAL-TIME (PWM AUDIO OUTPUT)
// ============================================================================
void setup1() {
  while (!g_core0SetupDone) {
    delay(1);
  }

  g_pwm.setBuffers(8, 256);
  g_pwm.begin(48000);

  g_dsp.init(48000);
  g_core1Ready = true;
}

void __not_in_flash_func(loop1)() {
  static uint32_t activeSr = 48000;
  static int32_t  lastInL  = 0;
  static int32_t  lastInR  = 0;

  uint32_t hostSr = g_shared.sampleRateHz.load(std::memory_order_acquire);
  if (hostSr != activeSr) {
    g_pwm.end();
    g_pwm.setBuffers(8, 256);
    g_pwm.begin(hostSr);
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
    g_pwm.write((int16_t)(outL >> 16));
    g_pwm.write((int16_t)(outR >> 16));
  } else {
    int32_t outL, outR;
    g_dsp.processFrame(lastInL, lastInR, false, outL, outR);
    lastInL = 0;
    lastInR = 0;
    g_pwm.write((int16_t)(outL >> 16));
    g_pwm.write((int16_t)(outR >> 16));
  }
}
