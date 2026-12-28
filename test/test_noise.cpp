// Desktop test: does the filter still work when the sensor is noisy?
// Runs each case once with a perfect sensor and 40 times with random
// MPU-6050 noise (imu_noise.h), 65 s each, and compares with the true motion.
//   g++ -O2 test/test_noise.cpp -o test_noise && ./test_noise
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
#include "../ins_kf.h"
#include "../imu_noise.h"

using namespace ins;
const float G = 9.80665f, D = 3.14159265f / 180, DT = 0.01f;

struct Truth {                       // what really happens at time t
  float w[3] = {0}, acc[3] = {0};    // body rate rad/s, earth acceleration m/s^2
  float errA[3] = {0}, errW[3] = {0};// constant sensor errors
  float vib = 0;                     // vibration, m/s^2
};

void push(Truth& s, float t, float t0, float g) {   // +g for 1 s, then -g for 1 s
  if (t > t0 && t <= t0 + 1) s.acc[0] += g * G;
  else if (t > t0 + 1 && t <= t0 + 2) s.acc[0] -= g * G;
}

struct Case { const char* name; void (*f)(Truth& s, float t); };
Case cases[] = {
  {"Still",                  [](Truth&, float) {}},
  {"Accel error 0.01 g",     [](Truth& s, float t) { if (t > 5) s.errA[0] = 0.01f * G; }},
  {"Accel error 0.05 g",     [](Truth& s, float t) { if (t > 5) s.errA[0] = 0.05f * G; }},
  {"Gyro error 0.5 deg/s",   [](Truth& s, float t) { if (t > 5) s.errW[2] = 0.5f * D; }},
  {"Several errors at once", [](Truth& s, float t) { if (t > 5) { s.errA[0] = 0.01f * G; s.errA[1] = -0.005f * G;
                                                                  s.errW[2] = 0.5f * D; s.errW[0] = 0.3f * D; } }},
  {"Push 0.1 g (0.98 m)",    [](Truth& s, float t) { push(s, t, 5, 0.1f); }},
  {"Six pushes (5.9 m)",     [](Truth& s, float t) { for (int k = 0; k < 6; k++) push(s, t, 5 + 9 * k, 0.1f); }},
  {"Gentle push 0.03 g",     [](Truth& s, float t) { push(s, t, 5, 0.03f); }},
  {"Roll 90 deg",            [](Truth& s, float t) { if (t > 5 && t <= 8) s.w[0] = 30 * D; }},
  {"Vibration 0.02 g",       [](Truth& s, float)   { s.vib = 0.02f * G; }},
  {"Vibration 0.1 g",        [](Truth& s, float)   { s.vib = 0.1f * G; }},
};

struct Result { float kf, free, yaw, tilt, still; };

Result run(const Case& c, float level, uint32_t seed) {
  float qt[4] = {1, 0, 0, 0}, vt[3] = {0}, pt[3] = {0}, sa[3] = {0}, sw[3] = {0};
  FreeINS fr; Filter kf; ImuNoise nz;
  nz.seed = seed * 2654435761u | 1; nz.level = level;
  for (int i = 0; i < 30; i++) nz.uniform();
  int still = 0, steps = 0;
  for (int n = 0; n < 6500; n++) {
    Truth s; c.f(s, n * DT);
    float th[3] = {s.w[0]*DT, s.w[1]*DT, s.w[2]*DT}; quatRotate(qt, th);
    for (int i = 0; i < 3; i++) { float v0 = vt[i]; vt[i] += s.acc[i]*DT; pt[i] += 0.5f*(v0 + vt[i])*DT; }
    float R[3][3], fe[3] = {s.acc[0], s.acc[1], s.acc[2] + G}, a[3], w[3]; quatToR(qt, R);
    for (int i = 0; i < 3; i++) {
      a[i] = R[0][i]*fe[0] + R[1][i]*fe[1] + R[2][i]*fe[2] + s.errA[i];
      w[i] = s.w[i] + s.errW[i];
    }
    nz.vib = s.vib; nz.apply(a, w, DT);
    for (int i = 0; i < 3; i++) {                      // sensor resolution
      a[i] = roundf(a[i] / (G / 16384)) * (G / 16384);
      w[i] = roundf(w[i] / (D / 131)) * (D / 131);
    }
    if (n < 200) { for (int i = 0; i < 3; i++) { sa[i] += a[i] / 200; sw[i] += w[i] / 200; } continue; }
    if (n == 200) {                                    // same calibration as the sketch
      float g = sqrtf(sa[0]*sa[0] + sa[1]*sa[1] + sa[2]*sa[2]);
      float r = atan2f(sa[1], sa[2]), p = atan2f(-sa[0], sqrtf(sa[1]*sa[1] + sa[2]*sa[2]));
      kf.init(r, p, sw, g);
      quatFromRollPitch(r, p, fr.q); fr.g = g; for (int i = 0; i < 3; i++) fr.bg[i] = sw[i];
    }
    fr.step(a, w, DT); kf.step(a, w, DT);
    steps++; still += kf.still;
  }
  auto dist = [&](const float* p) { return sqrtf(powf(p[0]-pt[0], 2) + powf(p[1]-pt[1], 2) + powf(p[2]-pt[2], 2)); };
  float r, p, y, rt, ptc, yt; quatToEuler(kf.q, r, p, y); quatToEuler(qt, rt, ptc, yt);
  return {dist(kf.p), dist(fr.p), fabsf(remainderf(y - yt, 2 * 3.14159265f)) / D,
          std::max(fabsf(r - rt), fabsf(p - ptc)) / D, 100.0f * still / steps};
}

int main() {
  for (float level : {0.0f, 1.0f}) {
    int runs = level > 0 ? 40 : 1;
    printf("\nNoise %.0f x realistic, %d run(s). Position errors in m: median / worst\n", level, runs);
    for (auto& c : cases) {
      std::vector<float> k, f, y, ti; float st = 0;
      for (int i = 1; i <= runs; i++) {
        Result r = run(c, level, i);
        k.push_back(r.kf); f.push_back(r.free); y.push_back(r.yaw); ti.push_back(r.tilt); st += r.still / runs;
      }
      for (auto* v : {&k, &f, &y, &ti}) std::sort(v->begin(), v->end());
      printf("%-23s KF %7.3f / %7.3f   free INS %7.1f / %7.1f   yaw err %.2f  tilt err %.2f deg  still %3.0f%%\n",
             c.name, k[runs/2], k.back(), f[runs/2], f.back(), y[runs/2], ti[runs/2], st);
    }
  }
}
