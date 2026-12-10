#include <Arduino.h>
#include <I2S.h>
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

// Dua Driver Audio: I2S (PCM5102A: GP9/10/11) & PWM (Pico Bawaan: GP18/19)
static I2S          g_i2s(OUTPUT);
static PWMAudio     g_pwm(18, true);

static volatile bool g_core0SetupDone = false;
static volatile bool g_core1Ready     = false;

// Tabel gelombang sinus 1 kHz murni @ 48 kHz (48 sampel/siklus, level aman -12 dBFS)
static const int32_t kSine1kTable[48] = {
           0,   70075776,  138951552,  205450240,  268435456,  326825984,
   379619840,  425914368,  464927232,  496003072,  518619136,  532391936,
   536870912,  532391936,  518619136,  496003072,  464927232,  425914368,
   379619840,  326825984,  268435456,  205450240,  138951552,   70075776,
           0,  -70075776, -138951552, -205450240, -268435456, -326825984,
  -379619840, -425914368, -464927232, -496003072, -518619136, -532391936,
  -536870912, -532391936, -518619136, -496003072, -464927232, -425914368,
  -379619840, -326825984, -268435456, -205450240, -138951552,  -70075776
};

// ============================================================================
// CORE 0: SETUP & LOOP (USB HID/CTRL, OLED I2C, ENCODER KY-040, FLASH)
// ============================================================================
void setup() {
  loadAllFromFlash();
  g_shared.dacOutputMode.store(g_sysCfg.dacOutputMode, std::memory_order_release);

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
// CORE 1: SETUP & LOOP AUDIO REAL-TIME (DUAL MODE: PCM I2S / PICO PWM + TES)
// ============================================================================
void setup1() {
  while (!g_core0SetupDone) {
    delay(1);
  }

  g_dsp.init(48000);
  g_core1Ready = true;
}

void __not_in_flash_func(loop1)() {
  static uint8_t  activeMode = 255;
  static uint32_t activeSr   = 48000;
  static int32_t  lastInL    = 0;
  static int32_t  lastInR    = 0;
  static uint8_t  toneIdx    = 0;
  static uint16_t toneVuCnt  = 0;

  bool     testToneOn  = g_shared.pcmTestTone.load(std::memory_order_acquire);
  uint8_t  desiredMode = testToneOn ? DAC_OUT_PCM_I2S : g_shared.dacOutputMode.load(std::memory_order_acquire);
  uint32_t desiredSr   = testToneOn ? 48000U : g_shared.sampleRateHz.load(std::memory_order_acquire);

  // Berpindah driver secara aman hanya saat mode output atau sample rate berubah
  if (desiredMode != activeMode || desiredSr != activeSr) {
    if (activeMode == DAC_OUT_PCM_I2S) {
      g_i2s.end();
    } else if (activeMode == DAC_OUT_PICO_PWM) {
      g_pwm.end();
    }

    if (desiredMode == DAC_OUT_PCM_I2S) {
      g_i2s.setDATA(PIN_I2S_DIN);
      g_i2s.setBCLK(PIN_I2S_BCK);
      g_i2s.setBitsPerSample(32);
      g_i2s.begin(desiredSr);
    } else {
      g_pwm.setBuffers(8, 256);
      g_pwm.begin(desiredSr);
    }

    activeMode = desiredMode;
    activeSr   = desiredSr;
  }

  // Mode Tes Mandiri DAC PCM5102A (Nada 1 kHz langsung ke I2S GP9/10/11)
  if (testToneOn) {
    int32_t s = kSine1kTable[toneIdx];
    toneIdx = (uint8_t)((toneIdx + 1U) % 48U);

    g_i2s.write(s);
    g_i2s.write(s);

    if ((++toneVuCnt & 0x1FFU) == 0) {
      g_shared.vuLeftMilli.store(250, std::memory_order_relaxed);
      g_shared.vuRightMilli.store(250, std::memory_order_relaxed);
    }
    return;
  }

  g_dsp.syncParameters(activeSr);

  bool streamOn   = g_shared.streamActive.load(std::memory_order_acquire);
  bool hostMute   = g_shared.hostMuted.load(std::memory_order_acquire);
  bool flashMute  = g_shared.flashSyncMute.load(std::memory_order_acquire);
  bool targetPlay = streamOn && !hostMute && !flashMute;

  int32_t outL, outR;
  StereoSample24 sample;
  if (g_audioRing.pop(sample)) {
    lastInL = sample.l;
    lastInR = sample.r;
    g_dsp.processFrame(sample.l, sample.r, targetPlay, outL, outR);
  } else {
    g_dsp.processFrame(lastInL, lastInR, false, outL, outR);
    lastInL = 0;
    lastInR = 0;
  }

  if (activeMode == DAC_OUT_PCM_I2S) {
    g_i2s.write(outL);
    g_i2s.write(outR);
  } else {
    g_pwm.write((int16_t)(outL >> 16));
    g_pwm.write((int16_t)(outR >> 16));
  }
}
