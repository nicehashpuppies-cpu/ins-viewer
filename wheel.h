// wheel.h - Turns wheel pulses into speed. Plain C++ with no Arduino calls.
//
// The interrupt in the sketch keeps two numbers: the pulse count (down when
// rolling back) and the time of the last pulse. Timing the pulses is far finer
// than counting them: at 2 m/s only 8 pulses arrive between two readings.

#pragma once
#include <stdint.h>

struct Wheel {
  static constexpr float STEP = 0.05f;           // m per pulse, nominal
  static constexpr uint32_t STOPPED_US = 500000; // no pulse for this long = stopped

  float delay = 0;        // how old the last speed is, s (middle of its pulses)

  // Returns true when there is a new speed (m/s, negative = backwards)
  bool read(int32_t count, uint32_t pulseUs, uint32_t nowUs, float& speed) {
    if (count == lastCount) {
      if (nowUs - lastUs < STOPPED_US) return false;    // too soon to tell
      rolling = false;
      speed = 0;
      delay = STOPPED_US * 0.5e-6f;
      return true;
    }
    float s = (count - lastCount) * STEP * 1e6f / (float)(pulseUs - lastUs);
    bool usable = rolling && pulseUs != lastUs;         // first pulse only starts the clock
    delay = (nowUs - pulseUs + 0.5f * (pulseUs - lastUs)) * 1e-6f;
    lastCount = count; lastUs = pulseUs; rolling = true;
    if (usable) speed = s;
    return usable;
  }

 private:
  int32_t lastCount = 0;
  uint32_t lastUs = 0;
  bool rolling = false;
};
