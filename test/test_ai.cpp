// Desktop test for the shaking mode ("ai 1"). No GPS and no wheel sensor, so the
// filter lives or dies by knowing when it is still. Noise is on in every run.
//   g++ -O2 test/test_ai.cpp -o test_ai && ./test_ai            (300 runs a case)
//   g++ -O2 -DAVERAGE test/test_ai.cpp -o test_avg && ./test_avg
// AVERAGE replaces the network with a plain 0.25 s average, as a yardstick.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>
#ifdef AVERAGE
struct Average {
  static const int W = 25;
  float b[W][6] = {}; int at = 0, seen = 0, run = 0;
  void reset() { at = seen = run = 0; }
  bool step(const float a[3], const float w[3]) {
    for (int i = 0; i < 3; i++) { b[at][i] = a[i]; b[at][3 + i] = w[i]; }
    at = (at + 1) % W; if (seen < W) { seen++; return false; }
    float m[6] = {}; for (auto& r : b) for (int i = 0; i < 6; i++) m[i] += r[i] / W;
    bool ok = hypotf(hypotf(m[0], m[1]), m[2]) < 0.15f && hypotf(hypotf(m[3], m[4]), m[5]) < 0.0175f;
    run = ok ? run + 1 : 0; return run >= 20;
  }
};
#define MOTION_DETECTOR Average
#endif
#include "../ins_kf.h"
#include "../imu_noise.h"

using namespace ins;
const float G = 9.80665f, DT = 0.01f, PI2 = 6.2831853f;

enum { CALM, README, RANDOM, ROCKING };   // README: the 17 + 31 Hz of "vib 0.1"
struct Shake {                            // 1-3 random tones that swell and fade
  int n = 0; float f[3], amp[3][3], ph[3][3], gyro[3], mf, mp, mix;
  void pick(ImuNoise& r, int kind) {
    bool rock = kind == ROCKING;
    n = 1 + (int)(r.uniform() * (rock ? 1.99f : 2.99f));
    float size = (0.03f + (rock ? 0.09f : 0.17f) * r.uniform()) * G;
    mf = 0.1f + 0.8f * r.uniform(); mp = PI2 * r.uniform(); mix = 0.6f * r.uniform();
    for (int i = 0; i < n; i++) {
      f[i] = rock ? 1.5f + 4.5f * r.uniform() : 6 + 39 * r.uniform();
      for (int k = 0; k < 3; k++) { amp[i][k] = size * (2 * r.uniform() - 1) / n; ph[i][k] = PI2 * r.uniform(); }
    }
    for (int k = 0; k < 3; k++) gyro[k] = (rock ? 0.01f : 0.02f) * r.uniform();
  }
  void add(float t, float a[3], float w[3]) const {
    if (!n) return;
    float m = 1 - mix * (0.5f + 0.5f * sinf(PI2 * mf * t + mp));
    for (int i = 0; i < n; i++) for (int k = 0; k < 3; k++) {
      float s = sinf(PI2 * f[i] * t + ph[i][k]) * m; a[k] += amp[i][k] * s; w[k] += gyro[k] * s / n;
    }
  }
};

float drive(float t, float t0, float up, float cruise, float g) {   // speed up, cruise, brake
  if (t > t0 && t <= t0 + up) return g * G;
  if (t > t0 + up + cruise && t <= t0 + 2 * up + cruise) return -g * G;
  return 0;
}
float parked(float) { return 0; }
float push(float t)   { return drive(t, 10, 1, 0, 0.1f); }
float gentle(float t) { return drive(t, 10, 1, 0, 0.05f); }
float trip(float t)   { return drive(t, 10, 2, 10, 0.1f); }
float stops(float t)  { float a = 0; for (int k = 0; k < 5; k++) a += drive(t, 10 + 30 * k, 2, 6, 0.1f); return a; }
float softStart(float t) { return drive(t, 10, 10, 15, 0.02f); }
float cruise(float t) { return drive(t, 10, 2, 60, 0.1f); }

struct Case { const char* name; float T; int shake; float (*acc)(float); };
Case cases[] = {
  {"Parked, README shaking, 1 min", 62, README, parked}, {"Parked, README shaking, 10 min", 602, README, parked},
  {"Parked, random shaking, 10 min", 602, RANDOM, parked}, {"Parked, rocking, 10 min", 602, ROCKING, parked},
  {"Push 0.98 m, random shaking", 62, RANDOM, push}, {"Push 0.49 m, random shaking", 62, RANDOM, gentle},
  {"Drive 23.5 m, README shaking", 62, README, trip}, {"Drive 23.5 m, random shaking", 62, RANDOM, trip},
  {"Drive 23.5 m, rocking", 62, ROCKING, trip}, {"5 drives, random shaking", 170, RANDOM, stops},
  {"5 drives, rocking", 170, ROCKING, stops}, {"Start at 0.02 g, README shaking", 62, README, softStart},
  {"Cruise 60 s, README shaking", 102, README, cruise},
  {"Calm: parked", 62, CALM, parked}, {"Calm: push 0.98 m", 62, CALM, push}, {"Calm: drive 23.5 m", 62, CALM, trip},
};

float run(const Case& c, bool ai, uint32_t seed) {
  ImuNoise nz, pick; nz.seed = seed * 2654435761u | 1; nz.level = 1; pick.seed = seed * 2246822519u | 1;
  for (int i = 0; i < 30; i++) { nz.uniform(); pick.uniform(); }
  Shake sh; if (c.shake >= RANDOM) sh.pick(pick, c.shake);
  Filter kf; float v = 0, sa[3] = {0}, sw[3] = {0}; double x = 0;
  for (int n = 0; n < (int)(c.T / DT); n++) {
    float t = n * DT, acc = c.acc(t); x += (v + 0.5f * acc * DT) * DT; v += acc * DT;
    float a[3] = {acc, 0, G}, w[3] = {0, 0, 0};
    nz.vib = n >= 200 && c.shake == README ? 0.1f * G : 0; nz.apply(a, w, DT);   // calibration is calm
    if (n < 200) { for (int i = 0; i < 3; i++) { sa[i] += a[i] / 200; sw[i] += w[i] / 200; } continue; }
    sh.add(t, a, w);
    if (n == 200) {
      float g = sqrtf(sa[0]*sa[0] + sa[1]*sa[1] + sa[2]*sa[2]);
      kf.init(atan2f(sa[1], sa[2]), atan2f(-sa[0], hypotf(sa[1], sa[2])), sw, g); kf.useAi(ai);
    }
    kf.step(a, w, DT);
  }
  return (float)hypot(kf.p[0] - x, kf.p[1]);
}

int main(int argc, char** argv) {
  int runs = argc > 1 ? atoi(argv[1]) : 300; uint32_t first = argc > 2 ? atoi(argv[2]) : 1;
  printf("%d runs a case. Lost = more than 10 m off at the end. Typical = median error\n", runs);
  for (auto& c : cases) {
    printf("%-33s", c.name);
    for (int ai = 0; ai < 2; ai++) {
      std::vector<float> e; int lost = 0;
      for (int i = 0; i < runs; i++) { e.push_back(run(c, ai, first + i)); lost += e.back() > 10; }
      std::sort(e.begin(), e.end());
      printf(" | ai %d: lost %5.1f%%  typical %10.3f  worst %10.2f m", ai, 100.0f * lost / runs, e[runs / 2], e.back());
    }
    printf("\n");
  }
}
