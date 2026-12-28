// Desktop test for the GPS: runs the real chip code (gps-neo6m.chip.c), reads
// its NMEA text with gps.h, and fuses it in the filter. Noise is on in every
// run. Compares with the same runs without GPS.
//   g++ -O2 -Itest/mock test/test_gps.cpp -o test_gps && ./test_gps
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
#include "../gps-neo6m.chip.c"
#include "../gps.h"
#include "../imu_noise.h"
#include "../ins_kf.h"

using namespace ins;
const float G = 9.80665f, DT = 0.01f;

// Forward at 0.1 g for `up` s, cruise, brake: a straight drive starting at t0
float drive(float t, float t0, float up, float cruise) {
  if (t > t0 && t <= t0 + up) return 0.1f * G;
  if (t > t0 + up + cruise && t <= t0 + 2 * up + cruise) return -0.1f * G;
  return 0;
}
// Gentle start: 0.02 g for 10 s, too soft for the still detector to notice
float gentle(float t) { return t > 5 && t <= 15 ? 0.02f * G : t > 35 && t <= 45 ? -0.02f * G : 0; }

struct Case { const char* name; float (*acc)(float t); float vib; float lostFrom, lostTo; float T;
              float (*fake)(float t) = nullptr; };   // m added to the GPS position
Case cases[] = {
  {"Still, 60 s",                    [](float) { return 0.0f; }, 0, 0, 0, 62},
  {"Still, 10 min",                  [](float) { return 0.0f; }, 0, 0, 0, 602},
  {"Push 0.98 m",                    [](float t) { return drive(t, 5, 1, 0); }, 0, 0, 0, 62},
  {"Strong vibration, 60 s",         [](float) { return 0.0f; }, 0.1f, 0, 0, 62},
  {"Strong vibration, 10 min",       [](float) { return 0.0f; }, 0.1f, 0, 0, 602},
  {"Drive 23.5 m, stop",             [](float t) { return drive(t, 5, 2, 10); }, 0, 0, 0, 40},
  {"Drive 23.5 m with vibration",    [](float t) { return drive(t, 5, 2, 10); }, 0.1f, 0, 0, 40},
  {"Drive, GPS lost for 10 s",       [](float t) { return drive(t, 5, 2, 20); }, 0, 12, 22, 60},
  {"Gentle start, cruise",           gentle, 0, 0, 0, 60},
  {"Vibration, GPS lost 60 s",       [](float) { return 0.0f; }, 0.1f, 20, 80, 140},
  {"Still, faked 100 m jump",        [](float) { return 0.0f; }, 0, 0, 0, 62, [](float t) { return t > 20 ? 100.0f : 0; }},
  {"Drive, faked 1 km jump",         [](float t) { return drive(t, 5, 2, 20); }, 0, 0, 0, 60, [](float t) { return t > 12 ? 1000.0f : 0; }},
  {"Drive+vib, faked 100 m, 30 s",   [](float t) { return drive(t, 5, 2, 20); }, 0.1f, 0, 0, 60, [](float t) { return t > 12 && t < 42 ? 100.0f : 0; }},
  {"Drive+vib, reflections of 60 m", [](float t) { return drive(t, 5, 2, 20); }, 0.1f, 0, 0, 60, [](float t) { return fmodf(t, 7) < 1 && t > 6 ? 60.0f : 0; }},
  {"Still, faked slow walk 0.5 m/s", [](float) { return 0.0f; }, 0, 0, 0, 122, [](float t) { return t > 20 ? (t - 20) * 0.5f : 0; }},
  {"Vibration, faked slow walk",     [](float) { return 0.0f; }, 0.1f, 0, 0, 122, [](float t) { return t > 20 ? (t - 20) * 0.5f : 0; }},
};
struct Res { float end, worst, free, bad; };
enum { NO_GPS, NO_CHECK, CHECKED };

Res run(const Case& c, int mode, uint32_t seed) {
  mock.nanos = seed * 7919u; mock.out.clear(); mock.signal = 1; chip_init();
  ImuNoise nz; nz.seed = seed * 2654435761u | 1; nz.level = 1; nz.vib = c.vib * G;
  for (int i = 0; i < 30; i++) nz.uniform();
  Filter kf; FreeINS fr; Gps gps; int bad = 0, fixes = 0;
  if (mode == NO_CHECK) kf.gpsPosGate = kf.gpsVelGate = 0;
  float v = 0, x = 0, sa[3] = {0}, sw[3] = {0}, worst = 0;
  for (int n = 0; n < (int)(c.T / DT); n++) {
    float t = n * DT, acc = c.acc(t), v0 = v;
    v += acc * DT; x += 0.5f * (v0 + v) * DT;
    float a[3] = {acc, 0, G}, w[3] = {0, 0, 0};
    nz.apply(a, w, DT);
    if (n % 10 == 5) {                                // sketch tells the chip the truth
      char s[80]; snprintf(s, sizeof s, "$SIM,%.3f,0.000,0.000,%.3f,0.000\n", x + (c.fake ? c.fake(t) : 0), v);
      for (char* p = s; *p; p++) mock.uart.rx_data(mock.uart.user_data, *p);
    }
    if (n < 200) for (int i = 0; i < 3; i++) { sa[i] += a[i] / 200; sw[i] += w[i] / 200; }
    if (n == 200) {
      float g = sqrtf(sa[0]*sa[0] + sa[1]*sa[1] + sa[2]*sa[2]);
      float r = atan2f(sa[1], sa[2]), p = atan2f(-sa[0], sqrtf(sa[1]*sa[1] + sa[2]*sa[2]));
      kf.init(r, p, sw, g); quatFromRollPitch(r, p, fr.q); fr.g = g;
      for (int i = 0; i < 3; i++) fr.bg[i] = sw[i];
    }
    if (n >= 200) { kf.step(a, w, DT); fr.step(a, w, DT); }
    mock.signal = !(t > c.lostFrom && t < c.lostTo);
    if (n % 100 == 99) {
      mock.timer.callback(mock.timer.user_data);
      std::string s; s.swap(mock.out);
      for (char ch : s) if (gps.feed(ch) && mode != NO_GPS && n >= 200) {
        if (!gps.haveOrigin()) { if (!gps.settled()) continue; gps.setOrigin(kf.p); }
        float p[3]; gps.toLocal(p); fixes++; bad += !kf.updateGps(p, gps.ve, gps.vn);
      }
    }
    if (n > 200) worst = std::max(worst, sqrtf(powf(kf.p[0] - x, 2) + powf(kf.p[1], 2)));
  }
  if (gps.badSums) printf("CHECKSUM ERRORS %u\n", gps.badSums);
  return {sqrtf(powf(kf.p[0] - x, 2) + powf(kf.p[1], 2)), worst, sqrtf(powf(fr.p[0] - x, 2) + powf(fr.p[1], 2)),
          fixes ? 100.0f * bad / fixes : 0};
}

int main() {
  mock.nanos = 1; chip_init(); mock.timer.callback(mock.timer.user_data);
  printf("Sample GPS output:\n%s\n", mock.out.c_str());
  printf("Horizontal error in m, median of 40 noisy runs (end / worst moment)\n");
  for (auto& c : cases) {
    std::vector<float> e[3], w[3], f; float bad = 0;
    for (int m = 0; m < 3; m++) for (int i = 1; i <= 40; i++) {
      Res r = run(c, m, i); e[m].push_back(r.end); w[m].push_back(r.worst);
      if (m == CHECKED) { f.push_back(r.free); bad += r.bad / 40; }
    }
    for (auto* v : {&e[0], &e[1], &e[2], &w[0], &w[1], &w[2], &f}) std::sort(v->begin(), v->end());
    printf("%-31s plain %8.1f | no GPS %8.2f | GPS unchecked %7.2f /%7.2f | GPS checked %6.2f /%6.2f, worst run %6.2f, %3.0f%% ignored\n",
           c.name, f[20], e[0][20], e[1][20], w[1][20], e[2][20], w[2][20], w[2][39], bad);
  }
}
