// imu_noise.h - Realistic errors for a perfect simulated MPU-6050
//
// Wokwi's sensor is noise-free, which no real sensor is. This adds what a
// real one shows, on top of the readings:
//   white noise   through the sensor's 44/42 Hz low-pass filter. Accel: the
//                 datasheet's 400 ug/rtHz. Gyro: 0.010 deg/s/rtHz, measured on a
//                 real MPU-6050 (Rudyk et al., Sensors 2020, 20, 4841). That is
//                 twice the datasheet value
//   bias wander   a slow random walk of each axis (assumed values, not from
//                 the datasheet)
//   vibration     optional shaking at 17 and 31 Hz, like a nearby motor
//
// Plain C++ with no Arduino calls, so the desktop tests use the same model.

#pragma once
#include <math.h>
#include <stdint.h>

struct ImuNoise {
  float level = 0;                  // 0 = off, 1 = realistic noise, 2 = twice that
  float vib   = 0;                  // vibration amplitude, m/s^2

  float accStd  = 0.033f;           // m/s^2  = 400 ug/rtHz * sqrt(1.57 * 44 Hz)
  float gyrStd  = 0.00142f;         // rad/s  = 0.010 deg/s/rtHz * sqrt(1.57 * 42 Hz)
  float accWalk = 0.001f;           // m/s^2 per sqrt(s)   (0.1 mg)
  float gyrWalk = 0.00005f;         // rad/s per sqrt(s)   (0.003 deg/s)

  float ba[3] = {0, 0, 0}, bg[3] = {0, 0, 0};   // the wandering biases
  float t = 0;
  uint32_t seed = 2463534242u;

  void apply(float a[3], float w[3], float dt) {
    if (level > 0) {
      float s = level * sqrtf(dt);
      for (int i = 0; i < 3; i++) {
        ba[i] += accWalk * s * gauss();
        bg[i] += gyrWalk * s * gauss();
        a[i] += ba[i] + accStd * level * gauss();
        w[i] += bg[i] + gyrStd * level * gauss();
      }
    }
    if (vib > 0) {
      t += dt;
      if (t > 1) t -= 1;            // both tones repeat every second
      float s1 = sinf(6.2831853f * 17 * t), s2 = sinf(6.2831853f * 31 * t);
      a[0] += vib * 0.6f * s1;
      a[1] += vib * 0.4f * s2;
      a[2] += vib * (0.7f * s1 + 0.3f * s2);
    }
  }

  void clear() {
    level = vib = 0;
    for (int i = 0; i < 3; i++) ba[i] = bg[i] = 0;
  }

  float uniform() {                 // 0..1, xorshift generator
    seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5;
    return (seed >> 8) * (1.0f / 16777216.0f);
  }
  float gauss() {                   // normal, mean 0, std 1 (Box-Muller)
    float u = uniform() + 1e-7f;
    return sqrtf(-2 * logf(u)) * cosf(6.2831853f * uniform());
  }
};
