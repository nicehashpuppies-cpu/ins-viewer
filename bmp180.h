// bmp180.h - BMP180 pressure sensor arithmetic. Plain C++, no Arduino calls:
// the sketch does the I2C. Formulas are from the Bosch datasheet.

#pragma once
#include <math.h>
#include <stdint.h>

struct Bmp180 {
  static const int OSS = 3;                // highest resolution, 25.5 ms per reading
  int16_t ac1, ac2, ac3, b1, b2, mb, mc, md;
  uint16_t ac4, ac5, ac6;
  int32_t b5 = 0;                          // temperature term, used by pressure()

  // The 22 calibration bytes at register 0xAA. False if no sensor answered
  bool setCalibration(const uint8_t c[22]) {
    uint16_t w[11];
    for (int i = 0; i < 11; i++) {
      w[i] = (uint16_t)(c[2*i] << 8 | c[2*i + 1]);
      if (w[i] == 0 || w[i] == 0xFFFF) return false;
    }
    ac1 = w[0]; ac2 = w[1]; ac3 = w[2]; ac4 = w[3]; ac5 = w[4]; ac6 = w[5];
    b1 = w[6]; b2 = w[7]; mb = w[8]; mc = w[9]; md = w[10];
    return true;
  }

  float temperature(int32_t ut) {          // deg C; call before pressure()
    int32_t x1 = (int32_t)(((int64_t)(ut - ac6) * ac5) >> 15);
    int32_t x2 = ((int32_t)mc * 2048) / (x1 + md);
    b5 = x1 + x2;
    return ((b5 + 8) >> 4) * 0.1f;
  }

  int32_t pressure(int32_t up, int oss = OSS) const {   // Pa
    int32_t b6 = b5 - 4000;
    int32_t x1 = (b2 * ((b6 * b6) >> 12)) >> 11, x2 = (ac2 * b6) >> 11, x3 = x1 + x2;
    int32_t b3 = ((((int32_t)ac1 * 4 + x3) << oss) + 2) / 4;
    x1 = (ac3 * b6) >> 13; x2 = (b1 * ((b6 * b6) >> 12)) >> 16; x3 = (x1 + x2 + 2) >> 2;
    uint32_t b4 = ((uint32_t)ac4 * (uint32_t)(x3 + 32768)) >> 15;
    uint32_t b7 = ((uint32_t)up - b3) * (uint32_t)(50000 >> oss);
    int32_t p = b7 < 0x80000000u ? (int32_t)((b7 * 2) / b4) : (int32_t)((b7 / b4) * 2);
    x1 = (p >> 8) * (p >> 8); x1 = (x1 * 3038) >> 16; x2 = (-7357 * p) >> 16;
    return p + ((x1 + x2 + 3791) >> 4);
  }

  // Height above the place where the pressure was p0, m
  static float height(float p, float p0) { return 44330.0f * (1 - powf(p / p0, 0.1903f)); }
};
