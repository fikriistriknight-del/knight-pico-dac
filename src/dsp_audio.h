#pragma once
#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include "config.h"

static constexpr int64_t DSP_FULL_SCALE_Q27 = (1LL << 27);
static constexpr int32_t DSP_FULL_SCALE_I32 = (1L << 27);
static constexpr int64_t BIQUAD_COEF_ONE_30 = (1LL << 30);

static constexpr float EQ_FREQS[5] = { 60.0f, 230.0f, 910.0f, 3600.0f, 14000.0f };

static inline int32_t __not_in_flash_func(clamp64ToDsp)(int64_t val) {
  const int64_t maxLim = (1LL << 31) - 1LL;
  if (val > maxLim)  return (int32_t)maxLim;
  if (val < -maxLim) return (int32_t)(-maxLim);
  return (int32_t)val;
}

static inline int32_t db01ToQ16(int16_t db01) {
  float lin = powf(10.0f, ((float)db01 / 10.0f) / 20.0f);
  int64_t q = llroundf(lin * 65536.0f);
  if (q > 1572864LL) q = 1572864LL; // Mendukung hingga > +24 dB (1,038,675)
  if (q < 0) q = 0;
  return (int32_t)q;
}

static inline BiquadCoefsQ30 calcPeakingQ30(float freqHz, float sampleRate, float qFactor, float gainDb) {
  BiquadCoefsQ30 c{};
  if (fabsf(gainDb) < 0.05f) {
    c.b0 = (int32_t)BIQUAD_COEF_ONE_30;
    c.b1 = c.b2 = c.a1 = c.a2 = 0;
    c.active = false;
    return c;
  }
  if (freqHz > sampleRate * 0.45f) freqHz = sampleRate * 0.45f;
  float A     = powf(10.0f, gainDb / 40.0f);
  float w0    = 2.0f * (float)M_PI * freqHz / sampleRate;
  float sn    = sinf(w0);
  float cs    = cosf(w0);
  float alpha = sn / (2.0f * qFactor);

  float fb0 = 1.0f + alpha * A;
  float fb1 = -2.0f * cs;
  float fb2 = 1.0f - alpha * A;
  float fa0 = 1.0f + alpha / A;
  float fa1 = -2.0f * cs;
  float fa2 = 1.0f - alpha / A;

  float scale = (float)BIQUAD_COEF_ONE_30 / fa0;
  c.b0 = (int32_t)llroundf(fb0 * scale);
  c.b1 = (int32_t)llroundf(fb1 * scale);
  c.b2 = (int32_t)llroundf(fb2 * scale);
  c.a1 = (int32_t)llroundf(fa1 * scale);
  c.a2 = (int32_t)llroundf(fa2 * scale);
  c.active = true;
  return c;
}

static inline BiquadCoefsQ30 calcLowPassQ30(float freqHz, float sampleRate, float qFactor) {
  BiquadCoefsQ30 c{};
  float w0    = 2.0f * (float)M_PI * freqHz / sampleRate;
  float sn    = sinf(w0);
  float cs    = cosf(w0);
  float alpha = sn / (2.0f * qFactor);

  float fb0 = (1.0f - cs) * 0.5f;
  float fb1 = 1.0f - cs;
  float fb2 = (1.0f - cs) * 0.5f;
  float fa0 = 1.0f + alpha;
  float fa1 = -2.0f * cs;
  float fa2 = 1.0f - alpha;

  float scale = (float)BIQUAD_COEF_ONE_30 / fa0;
  c.b0 = (int32_t)llroundf(fb0 * scale);
  c.b1 = (int32_t)llroundf(fb1 * scale);
  c.b2 = (int32_t)llroundf(fb2 * scale);
  c.a1 = (int32_t)llroundf(fa1 * scale);
  c.a2 = (int32_t)llroundf(fa2 * scale);
  c.active = true;
  return c;
}

// Dijalankan eksklusif di Core 0 agar Core 1 tidak pernah terbebani FPU
inline void publishDapConfigToCore1(const DapConfig& cfg, uint32_t sr = 0) {
  if (sr == 0) {
    sr = g_shared.sampleRateHz.load(std::memory_order_acquire);
    if (sr == 0) sr = 48000;
  }

  DspPreparedParams prep{};
  prep.sampleRate = sr;
  prep.cfg        = cfg;
  prep.preampQ16  = cfg.preampEnabled ? db01ToQ16(cfg.preamp01dB) : 65536;

  for (int i = 0; i < 5; i++) {
    float gDb = cfg.eqEnabled ? ((float)cfg.eqGain01dB[i] / 10.0f) : 0.0f;
    prep.eqCoefs[i] = calcPeakingQ30(EQ_FREQS[i], (float)sr, 1.41f, gDb);
  }

  prep.cfLpCoefs = calcLowPassQ30(700.0f, (float)sr, 0.707f);
  if (cfg.crossfeedEnabled) {
    int32_t mix = ((int32_t)cfg.crossfeedLevelPct * 29491) / 100;
    prep.crossfeedMixQ16    = mix;
    prep.crossfeedDirectQ16 = 65536 - (mix / 2);
  } else {
    prep.crossfeedMixQ16    = 0;
    prep.crossfeedDirectQ16 = 65536;
  }

  if (cfg.balanceEnabled) {
    if (cfg.balance01dB < 0) {
      prep.balLeftQ16  = 65536;
      prep.balRightQ16 = db01ToQ16(cfg.balance01dB);
    } else if (cfg.balance01dB > 0) {
      prep.balLeftQ16  = db01ToQ16(-cfg.balance01dB);
      prep.balRightQ16 = 65536;
    } else {
      prep.balLeftQ16 = prep.balRightQ16 = 65536;
    }
  } else {
    prep.balLeftQ16 = prep.balRightQ16 = 65536;
  }

  prep.limThreshQ27 = (int32_t)(((int64_t)DSP_FULL_SCALE_Q27 * db01ToQ16(cfg.limiterThresh01dB)) >> 16);
  if (prep.limThreshQ27 < 1024) prep.limThreshQ27 = 1024;
  float atkSamples = ((float)cfg.limiterAttackMs * (float)sr) / 1000.0f;
  float relSamples = ((float)cfg.limiterReleaseMs * (float)sr) / 1000.0f;
  if (atkSamples < 1.0f) atkSamples = 1.0f;
  if (relSamples < 1.0f) relSamples = 1.0f;
  prep.limAttackCoefQ16  = (uint32_t)(65536.0f * (1.0f - expf(-1.0f / atkSamples)));
  prep.limReleaseCoefQ16 = (uint32_t)(65536.0f * (1.0f - expf(-1.0f / relSamples)));
  if (prep.limAttackCoefQ16 < 1) prep.limAttackCoefQ16 = 1;
  if (prep.limReleaseCoefQ16 < 1) prep.limReleaseCoefQ16 = 1;

  prep.nightAtkQ16 = (uint32_t)(65536.0f * (1.0f - expf(-1.0f / (0.005f * sr))));
  prep.nightRelQ16 = (uint32_t)(65536.0f * (1.0f - expf(-1.0f / (0.180f * sr))));

  float fadeSamples = ((float)cfg.softFadeMs * (float)sr) / 1000.0f;
  if (fadeSamples < 16.0f) fadeSamples = 16.0f;
  prep.fadeStepQ16 = (int32_t)(65536.0f / fadeSamples);
  if (prep.fadeStepQ16 < 1) prep.fadeStepQ16 = 1;

  uint32_t base = g_shared.cfgSeq.load(std::memory_order_relaxed) & ~1U;
  g_shared.cfgSeq.store(base + 1U, std::memory_order_release);
  __dmb();
  g_dspStagingCopy = prep;
  __dmb();
  g_shared.cfgSeq.store(base + 2U, std::memory_order_release);
}

// Biquad Q30 dengan Error Feedback (1st-order noise shaping) agar 60 Hz bebas osilasi
struct BiquadFilter {
  BiquadCoefsQ30 c{ (int32_t)BIQUAD_COEF_ONE_30, 0, 0, 0, 0, false };
  int32_t x1[2]  = {0, 0}, x2[2] = {0, 0};
  int32_t y1[2]  = {0, 0}, y2[2] = {0, 0};
  int64_t err[2] = {0, 0};

  void resetState() {
    x1[0] = x1[1] = x2[0] = x2[1] = 0;
    y1[0] = y1[1] = y2[0] = y2[1] = 0;
    err[0] = err[1] = 0;
  }

  inline int32_t __not_in_flash_func(process)(int32_t x, uint8_t ch) {
    if (!c.active) return x;

    // Redam sisa ekor sub-LSB saat sinyal hening agar tidak pernah terjadi limit-cycle
    if (x == 0 && x1[ch] == 0 && x2[ch] == 0) {
      int32_t ay1 = (y1[ch] < 0) ? -y1[ch] : y1[ch];
      int32_t ay2 = (y2[ch] < 0) ? -y2[ch] : y2[ch];
      if (ay1 < 32 && ay2 < 32) {
        y1[ch] = y2[ch] = 0;
        err[ch] = 0;
        return 0;
      }
    }

    int64_t acc = (int64_t)c.b0 * x
                + (int64_t)c.b1 * x1[ch]
                + (int64_t)c.b2 * x2[ch]
                - (int64_t)c.a1 * y1[ch]
                - (int64_t)c.a2 * y2[ch]
                + err[ch];

    int32_t y = clamp64ToDsp(acc >> 30);
    err[ch]   = acc - ((int64_t)y << 30);

    x2[ch] = x1[ch];
    x1[ch] = x;
    y2[ch] = y1[ch];
    y1[ch] = y;
    return y;
  }
};

class DspEngine {
public:
  DspPreparedParams p{};
  uint32_t          lastSeq = 0;
  uint32_t          currentSampleRate = 48000;

  BiquadFilter      eqBands[5];
  BiquadFilter      crossfeedLp;

  int32_t           limEnvQ27 = 0;
  uint32_t          limLastGr01dB = 0;
  int32_t           nightEnvQ27 = 0;

  int32_t           fadeGainQ16 = 0;
  int32_t           vuPeakL = 0;
  int32_t           vuPeakR = 0;
  uint32_t          uiTickCounter = 0;

  void init(uint32_t sr) {
    currentSampleRate = sr;
    for (int i = 0; i < 5; i++) eqBands[i].resetState();
    crossfeedLp.resetState();
    fadeGainQ16 = 0;
  }

  // 100% operasi integer di SRAM tanpa memanggil fungsi math/flash
  void __not_in_flash_func(syncParameters)(uint32_t sr) {
    if (sr != currentSampleRate) {
      for (int i = 0; i < 5; i++) eqBands[i].resetState();
      crossfeedLp.resetState();
      limEnvQ27 = 0;
      nightEnvQ27 = 0;
      currentSampleRate = sr;
    }

    uint32_t seq = g_shared.cfgSeq.load(std::memory_order_acquire);
    if (seq == lastSeq || (seq & 1U)) return;

    DspPreparedParams snap = g_dspStagingCopy;
    __dmb();
    if (g_shared.cfgSeq.load(std::memory_order_acquire) != seq) return;

    p = snap;
    lastSeq = seq;
    for (int i = 0; i < 5; i++) {
      eqBands[i].c = p.eqCoefs[i];
    }
    crossfeedLp.c = p.cfLpCoefs;
  }

  inline void __not_in_flash_func(processFrame)(int32_t inL24, int32_t inR24, bool targetPlay, int32_t& outL32, int32_t& outR32) {
    const DapConfig& cfg = p.cfg;

    if (cfg.softFadeEnabled && !cfg.bitPerfectBypass) {
      if (targetPlay) {
        fadeGainQ16 += p.fadeStepQ16;
        if (fadeGainQ16 > 65536) fadeGainQ16 = 65536;
      } else {
        fadeGainQ16 -= p.fadeStepQ16;
        if (fadeGainQ16 < 0) fadeGainQ16 = 0;
      }
    } else {
      fadeGainQ16 = targetPlay ? 65536 : 0;
    }

    if (cfg.bitPerfectBypass) {
      int32_t rawL = targetPlay ? (inL24 << 8) : 0;
      int32_t rawR = targetPlay ? (inR24 << 8) : 0;
      outL32 = rawL;
      outR32 = rawR;
      updateTelemetry(targetPlay ? (inL24 << 4) : 0, targetPlay ? (inR24 << 4) : 0, 0);
      return;
    }

    // Skala 24-bit (±2^23) -> Q27 (±2^27 = DSP_FULL_SCALE_I32) agar unity gain sama persis dengan Bit-Perfect
    int32_t sL = inL24 << 4;
    int32_t sR = inR24 << 4;

    if (cfg.preampEnabled) {
      sL = clamp64ToDsp(((int64_t)sL * p.preampQ16) >> 16);
      sR = clamp64ToDsp(((int64_t)sR * p.preampQ16) >> 16);
    }

    if (cfg.eqEnabled) {
      for (int b = 0; b < 5; b++) {
        if (cfg.eqGain01dB[b] != 0) {
          sL = eqBands[b].process(sL, 0);
          sR = eqBands[b].process(sR, 1);
        }
      }
    }

    if (cfg.crossfeedEnabled) {
      int32_t lpL = crossfeedLp.process(sL, 0);
      int32_t lpR = crossfeedLp.process(sR, 1);
      int64_t mixL = ((int64_t)sL * p.crossfeedDirectQ16 + (int64_t)lpR * p.crossfeedMixQ16) >> 16;
      int64_t mixR = ((int64_t)sR * p.crossfeedDirectQ16 + (int64_t)lpL * p.crossfeedMixQ16) >> 16;
      sL = clamp64ToDsp(mixL);
      sR = clamp64ToDsp(mixR);
    }

    if (cfg.nightEnabled) {
      int32_t absL = (sL < 0) ? -sL : sL;
      int32_t absR = (sR < 0) ? -sR : sR;
      int32_t peak = (absL > absR) ? absL : absR;

      if (peak > nightEnvQ27) {
        nightEnvQ27 += (int32_t)(((int64_t)(peak - nightEnvQ27) * p.nightAtkQ16) >> 16);
      } else {
        nightEnvQ27 += (int32_t)(((int64_t)(peak - nightEnvQ27) * p.nightRelQ16) >> 16);
      }

      int32_t floorRef = DSP_FULL_SCALE_I32 >> 4;
      int32_t gainCompQ16 = 65536;
      if (nightEnvQ27 > 4096) {
        int64_t maxBoostQ16 = 65536LL + ((int64_t)cfg.nightIntensityPct * 1310LL);
        int64_t targetGain  = ((int64_t)floorRef << 16) / (nightEnvQ27 + (floorRef >> 2));
        if (targetGain > maxBoostQ16) targetGain = maxBoostQ16;
        if (targetGain < 32768) targetGain = 32768;
        gainCompQ16 = (int32_t)(65536LL + (((targetGain - 65536LL) * cfg.nightIntensityPct) / 100LL));
      }
      sL = clamp64ToDsp(((int64_t)sL * gainCompQ16) >> 16);
      sR = clamp64ToDsp(((int64_t)sR * gainCompQ16) >> 16);
    }

    if (cfg.balanceEnabled) {
      sL = clamp64ToDsp(((int64_t)sL * p.balLeftQ16) >> 16);
      sR = clamp64ToDsp(((int64_t)sR * p.balRightQ16) >> 16);
    }

    if (fadeGainQ16 < 65536) {
      sL = (int32_t)(((int64_t)sL * fadeGainQ16) >> 16);
      sR = (int32_t)(((int64_t)sR * fadeGainQ16) >> 16);
    }

    uint32_t gr01dB = 0;
    if (cfg.limiterEnabled && cfg.limiterMode != LIM_MODE_OFF) {
      int32_t absL = (sL < 0) ? -sL : sL;
      int32_t absR = (sR < 0) ? -sR : sR;
      int32_t peak = (absL > absR) ? absL : absR;

      if (peak > limEnvQ27) {
        limEnvQ27 += (int32_t)(((int64_t)(peak - limEnvQ27) * p.limAttackCoefQ16) >> 16);
      } else {
        limEnvQ27 += (int32_t)(((int64_t)(peak - limEnvQ27) * p.limReleaseCoefQ16) >> 16);
      }

      if (limEnvQ27 > p.limThreshQ27) {
        int32_t limGainQ16 = (int32_t)(((int64_t)p.limThreshQ27 << 16) / limEnvQ27);
        if (cfg.limiterMode == LIM_MODE_SOFT) {
          int64_t over = limEnvQ27 - p.limThreshQ27;
          int64_t softTarget = p.limThreshQ27 + (over >> 3);
          if (softTarget > DSP_FULL_SCALE_Q27) softTarget = DSP_FULL_SCALE_Q27;
          limGainQ16 = (int32_t)((softTarget << 16) / limEnvQ27);
        }
        sL = (int32_t)(((int64_t)sL * limGainQ16) >> 16);
        sR = (int32_t)(((int64_t)sR * limGainQ16) >> 16);

        int32_t attenRatio = 65536 - limGainQ16;
        gr01dB = (uint32_t)((attenRatio * 240) >> 16);
      }
    }

    if (sL >  (DSP_FULL_SCALE_I32 - 1)) sL =  (DSP_FULL_SCALE_I32 - 1);
    if (sL < -DSP_FULL_SCALE_I32)       sL = -DSP_FULL_SCALE_I32;
    if (sR >  (DSP_FULL_SCALE_I32 - 1)) sR =  (DSP_FULL_SCALE_I32 - 1);
    if (sR < -DSP_FULL_SCALE_I32)       sR = -DSP_FULL_SCALE_I32;

    outL32 = sL << 4;
    outR32 = sR << 4;

    updateTelemetry(sL, sR, gr01dB);
  }

private:
  inline void __not_in_flash_func(updateTelemetry)(int32_t sL, int32_t sR, uint32_t gr01dB) {
    int32_t aL = (sL < 0) ? -sL : sL;
    int32_t aR = (sR < 0) ? -sR : sR;
    if (aL > vuPeakL) vuPeakL = aL;
    if (aR > vuPeakR) vuPeakR = aR;
    if (gr01dB > limLastGr01dB) limLastGr01dB = gr01dB;

    if ((++uiTickCounter & 0x1FFU) == 0) {
      uint32_t lMilli = (uint32_t)(((int64_t)vuPeakL * 1000LL) / DSP_FULL_SCALE_Q27);
      uint32_t rMilli = (uint32_t)(((int64_t)vuPeakR * 1000LL) / DSP_FULL_SCALE_Q27);
      if (lMilli > 1000) lMilli = 1000;
      if (rMilli > 1000) rMilli = 1000;

      g_shared.vuLeftMilli.store(lMilli, std::memory_order_relaxed);
      g_shared.vuRightMilli.store(rMilli, std::memory_order_relaxed);
      g_shared.limiterGr01dB.store(limLastGr01dB, std::memory_order_relaxed);

      vuPeakL = (vuPeakL * 3) >> 2;
      vuPeakR = (vuPeakR * 3) >> 2;
      limLastGr01dB = (limLastGr01dB * 3) >> 2;
    }
  }
};
