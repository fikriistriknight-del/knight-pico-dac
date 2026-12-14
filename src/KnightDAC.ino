```cpp
// src/KnightDAC.ino
#include <Arduino.h>
#include <I2S.h>
#include <PWMAudio.h>
#include "config.h"
#include "usb_audio_hid.h"
#include "dsp_audio.h"
#include "flash_storage.h"
#include "ui_display.h"
#include "serial_ctrl.h"

#ifndef PIN_PWM_AUDIO
#define PIN_PWM_AUDIO 18
#endif

// ============================================================================
// INSTANCE GLOBAL LINTAS-CORE
// ============================================================================
SharedAudioState  g_shared;
SystemConfig      g_sysCfg;
DapConfig         g_activeDap;
PresetSlot        g_presets[5];
DspPreparedParams g_dspStagingCopy;

AudioRingBuffer      g_audioRing;
Adafruit_USBD_UAC1   g_usbAudio;
Adafruit_USBD_WebUSB g_usbWeb;

static DisplayUi        g_ui;
static SerialController g_serialCtrl;
static DspEngine        g_dsp;

// Dua Driver Audio: I2S (PCM5102A: GP9/10/11) & PWM (Pico Bawaan: GP18/19)
static I2S      g_i2s(OUTPUT);
static PWMAudio g_pwm(PIN_PWM_AUDIO, true);

static volatile bool g_core0SetupDone = false;
static volatile bool g_core1Ready     = false;

// Tabel gelombang sinus 1 kHz murni @ 48 kHz di SRAM (48 sampel/siklus, level aman -12 dBFS)
__not_in_flash("kSine1kTable") static const int32_t kSine1kTable[48] = {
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
// CORE 0: SETUP & LOOP (USB AUDIO/WEBUSB/CDC, HITUNG DSP, OLED I2C, FLASH)
// ============================================================================
void setup() {
  loadAllFromFlash();
  g_shared.dacOutputMode.store(g_sysCfg.dacOutputMode, std::memory_order_release);

  // Izinkan Core 1 langsung menginisialisasi mesin audio sebelum USB & logo boot berjalan
  g_core0SetupDone = true;

  initUsbComposite();
  g_serialCtrl.begin();
  g_ui.begin();
}

void loop() {
  static uint32_t lastUiRefreshMs = 0;

  // Prioritaskan pengurasan FIFO TinyUSB Audio di awal setiap siklus Core 0
  uac2DrainRxTask();

  if (g_shared.recalcDspReq.exchange(false, std::memory_order_acquire)) {
    publishDapConfigToCore1(g_activeDap, g_shared.sampleRateHz.load(std::memory_order_acquire));
  }

  g_serialCtrl.poll(g_ui);
  uac2DrainRxTask();

  g_ui.updatePowerState();
  processFlashAutoSave();
  uac2DrainRxTask();

  uint32_t now = millis();
  uint32_t curSr = g_shared.sampleRateHz.load(std::memory_order_relaxed);
  uint32_t uiInterval = (curSr >= 96000U) ? 110U : 85U;
  if ((now - lastUiRefreshMs) >= uiInterval) {
    lastUiRefreshMs = now;
    uac2DrainRxTask();
    g_ui.render();
    uac2DrainRxTask();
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
  static uint8_t  activeMode     = 255;
  static uint32_t activeSr       = 48000;
  static int32_t  lastInL        = 0;
  static int32_t  lastInR        = 0;
  static uint8_t  toneIdx        = 0;
  static uint16_t toneVuCnt      = 0;
  static bool     primedStream   = false;
  static uint32_t lastSampleMs   = 0;
  static uint16_t driftGuardTick = 0;

  bool     testToneOn  = g_shared.pcmTestTone.load(std::memory_order_acquire);
  uint8_t  desiredMode = g_shared.dacOutputMode.load(std::memory_order_acquire);
  uint32_t desiredSr   = testToneOn ? 48000U : g_shared.sampleRateHz.load(std::memory_order_acquire);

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
      g_i2s.setBuffers(8, 256);
      g_i2s.begin(desiredSr);
    } else {
      g_pwm.setBuffers(8, 256);
      g_pwm.begin(desiredSr);
    }

    activeMode     = desiredMode;
    activeSr       = desiredSr;
    primedStream   = false;
    driftGuardTick = 0;
  }

  // Mode Tes Mandiri 1 kHz (berjalan di PCM I2S maupun PICO PWM)
  if (testToneOn) {
    int32_t s = kSine1kTable[toneIdx];
    toneIdx = (uint8_t)((toneIdx + 1U) % 48U);

    if (activeMode == DAC_OUT_PCM_I2S) {
      g_i2s.write(s);
      g_i2s.write(s);
    } else {
      g_pwm.write((int16_t)(s >> 16));
      g_pwm.write((int16_t)(s >> 16));
    }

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

  int32_t outL = 0, outR = 0;

  if (targetPlay) {
    uint32_t nowMs   = millis();
    bool     stalled = ((nowMs - lastSampleMs) >= 45U);

    // Target priming adaptif: 192 frame (~2 ms pada 96 kHz, ~4 ms pada 48 kHz)
    uint32_t primeTarget = (activeSr >= 96000U) ? 192U : 96U;

    if (!primedStream) {
      if (g_audioRing.available() >= primeTarget) {
        primedStream = true;
        lastSampleMs = nowMs;
      } else if (!stalled) {
        // Suapkan sampel hening ke I2S/PWM agar DMA tetap sinkron selama priming
        if (activeMode == DAC_OUT_PCM_I2S) {
          g_i2s.write((int32_t)0);
          g_i2s.write((int32_t)0);
        } else {
          g_pwm.write((int16_t)0);
          g_pwm.write((int16_t)0);
        }
        return;
      }
    }

    uint32_t availFrames = g_audioRing.available();

    // Kompensasi clock drift jangka panjang tanpa Feedback EP:
    // Jika buffer > 80% penuh, buang 1 sampel tiap 64 frame agar tidak meluap
    if (primedStream && availFrames > ((AUDIO_RING_FRAMES * 4U) / 5U)) {
      if ((++driftGuardTick & 0x3FU) == 0) {
        StereoSample24 skipSample;
        g_audioRing.pop(skipSample);
      }
    }

    StereoSample24 sample;
    if (primedStream && g_audioRing.pop(sample)) {
      lastInL = sample.l;
      lastInR = sample.r;
      lastSampleMs = nowMs;
      g_dsp.processFrame(sample.l, sample.r, true, outL, outR);
    } else if (primedStream && (nowMs - lastSampleMs) < 14U) {
      // Penyembunyian jitter singkat (<14 ms) dengan peluruhan halus tanpa bunyi klik
      lastInL = (lastInL * 254) >> 8;
      lastInR = (lastInR * 254) >> 8;
      g_dsp.processFrame(lastInL, lastInR, true, outL, outR);
    } else {
      primedStream = false;
      if ((nowMs - lastSampleMs) < 45U) {
        if (activeMode == DAC_OUT_PCM_I2S) {
          g_i2s.write((int32_t)0);
          g_i2s.write((int32_t)0);
        } else {
          g_pwm.write((int16_t)0);
          g_pwm.write((int16_t)0);
        }
        return;
      }
      g_dsp.processFrame(lastInL, lastInR, false, outL, outR);
      lastInL = 0;
      lastInR = 0;
    }
  } else {
    primedStream = false;
    lastSampleMs = millis();
    StereoSample24 dump;
    while (g_audioRing.pop(dump)) {}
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
```
