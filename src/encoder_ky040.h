#pragma once
#include <Arduino.h>
#include "config.h"

struct EncoderEvents {
  int8_t step;       // -1, 0, atau +1 per detent
  bool   clicked;    // Klik singkat terdeteksi
  bool   wokeScreen; // True jika aksi pertama hanya membangunkan layar dari SLEEP
};

class Ky040Encoder {
public:
  void begin() {
    pinMode(PIN_ENC_CLK, INPUT_PULLUP);
    pinMode(PIN_ENC_DT,  INPUT_PULLUP);
    pinMode(PIN_ENC_SW,  INPUT_PULLUP);
    uint8_t a = digitalRead(PIN_ENC_CLK);
    uint8_t b = digitalRead(PIN_ENC_DT);
    _prevAB = (a << 1) | b;
    _lastBtnState = digitalRead(PIN_ENC_SW);
  }

  EncoderEvents poll(bool isScreenAsleep) {
    EncoderEvents ev = {0, false, false};

    static const int8_t kQuadTable[16] = {
       0, -1, +1,  0,
      +1,  0,  0, -1,
      -1,  0,  0, +1,
       0, +1, -1,  0
    };

    uint8_t currAB = ((uint8_t)digitalRead(PIN_ENC_CLK) << 1) | (uint8_t)digitalRead(PIN_ENC_DT);
    if (currAB != _prevAB) {
      int8_t delta = kQuadTable[(_prevAB << 2) | currAB];
      _prevAB = currAB;
      if (delta != 0) {
        _subSteps += delta;
        if (_subSteps >= 4) {
          _subSteps = 0;
          ev.step = +1;
        } else if (_subSteps <= -4) {
          _subSteps = 0;
          ev.step = -1;
        }
      }
    }

    bool rawBtn = digitalRead(PIN_ENC_SW);
    uint32_t now = millis();
    if (rawBtn != _lastBtnState) {
      _lastDebounceMs = now;
      _lastBtnState = rawBtn;
    }
    if ((now - _lastDebounceMs) >= 25) {
      if (rawBtn != _stableBtn) {
        _stableBtn = rawBtn;
        if (_stableBtn == LOW) {
          ev.clicked = true;
        }
      }
    }

    if (isScreenAsleep && (ev.step != 0 || ev.clicked)) {
      ev.step       = 0;
      ev.clicked    = false;
      ev.wokeScreen = true;
      _subSteps     = 0;
    }

    return ev;
  }

private:
  uint8_t  _prevAB = 3;
  int8_t   _subSteps = 0;
  bool     _lastBtnState = HIGH;
  bool     _stableBtn = HIGH;
  uint32_t _lastDebounceMs = 0;
};
