#include <Arduino.h>
#include <I2S.h>
#include <math.h>

// Pin I2S sesuai wiring Pico milik Master
#define TEST_PIN_DIN  9   // GP9  -> DIN
#define TEST_PIN_BCK  10  // GP10 -> BCK (GP11 otomatis LRCK)

I2S i2s(OUTPUT);

static const uint32_t SAMPLE_RATE = 44100;
static const float    AMP         = 8000.0f; // Level aman untuk IEM (~25% volume)

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);

  i2s.setDATA(TEST_PIN_DIN);
  i2s.setBCLK(TEST_PIN_BCK);
  i2s.setBitsPerSample(16);
  i2s.begin(SAMPLE_RATE);
}

void loop() {
  const uint32_t halfSecSamples = SAMPLE_RATE / 2;

  // 1. Tes Kanal Kiri (Nada 440 Hz) - LED Pico menyala
  digitalWrite(LED_BUILTIN, HIGH);
  for (uint32_t i = 0; i < halfSecSamples; i++) {
    float phase = (2.0f * PI * 440.0f * (float)i) / (float)SAMPLE_RATE;
    int16_t sL = (int16_t)(sinf(phase) * AMP);
    i2s.write(sL);
    i2s.write((int16_t)0);
  }

  // 2. Tes Kanal Kanan (Nada 660 Hz) - LED Pico tetap menyala
  for (uint32_t i = 0; i < halfSecSamples; i++) {
    float phase = (2.0f * PI * 660.0f * (float)i) / (float)SAMPLE_RATE;
    int16_t sR = (int16_t)(sinf(phase) * AMP);
    i2s.write((int16_t)0);
    i2s.write(sR);
  }

  // 3. Jeda Hening 0.5 detik - LED Pico mati
  digitalWrite(LED_BUILTIN, LOW);
  for (uint32_t i = 0; i < halfSecSamples; i++) {
    i2s.write((int16_t)0);
    i2s.write((int16_t)0);
  }
}
