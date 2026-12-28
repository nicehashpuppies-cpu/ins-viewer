// Desktop test for the whole vehicle: motion sensor + GPS + wheel + barometer.
// Runs the real chip code for the GPS and the wheel. Noise is on in every run.
//   g++ -O2 -Itest/mock test/test_vehicle.cpp -o test_vehicle && ./test_vehicle
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "wokwi-api.h"
namespace gpsChip {
#include "../gps-neo6m.chip.c"
}
#undef DEG
namespace wheelChip {
#include "../wheel.chip.c"
}
#include "../bmp180.h"
#include "../gps.h"
#include "../imu_noise.h"
#include "../ins_kf.h"
#include "../wheel.h"

using namespace ins;
const float G = 9.80665f, DT = 0.01f;

int32_t pulses; uint32_t pulseUs, nowUs;
void onPulse() { pulses += mocks[1].b ? -1 : 1; pulseUs = nowUs; }

float ramp(float t, float t0, float up, float cruise, float g) {   // speed up, cruise, brake
  if (t > t0 && t <= t0 + up) return g * G;
  if (t > t0 + up + cruise && t <= t0 + 2 * up + cruise) return -g * G;
  return 0;
}
struct In { float acc = 0, turn = 0, vib = 0, fake = 0; bool gps = true; int grip = 100; };  // turn in rad/s
struct Case { const char* name; float T; void (*f)(In& s, float t); };
#define CITY s.acc = ramp(t, 5, 5, 280, 0.1f); s.turn = t > 12 && t < 290 ? 0.25f * sinf(t * 0.13f) : 0   // 5 m/s, 1.4 km, winding
Case cases[] = {
  {"Still, 60 s",                         62, [](In&, float) {}},
  {"Gentle 0.03 g push, no GPS",          62, [](In& s, float t) { s.gps = 0; s.acc = ramp(t, 5, 1, 0, 0.03f); }},
  {"Vibration 0.1 g, no GPS, 60 s",       62, [](In& s, float) { s.gps = 0; s.vib = 0.1f; }},
  {"Vibration, no GPS, 10 min",          602, [](In& s, float) { s.gps = 0; s.vib = 0.1f; }},
  {"Vibration, slow fake GPS to 51 m",   122, [](In& s, float t) { s.vib = 0.1f; s.fake = t > 20 ? (t - 20) * 0.5f : 0; }},
  {"Gentle start 0.02 g, no GPS",         60, [](In& s, float t) { s.gps = 0; s.acc = ramp(t, 5, 10, 20, 0.02f); }},
  {"Winding 1.4 km, GPS",                310, [](In& s, float t) { CITY; }},
  {"Winding 1.4 km, no GPS",             310, [](In& s, float t) { CITY; s.gps = 0; }},
  {"Winding, GPS lost last 4 min",       310, [](In& s, float t) { CITY; s.gps = t < 70; }},
  {"Winding + vibration, GPS lost 4 min",310, [](In& s, float t) { CITY; s.gps = t < 70; s.vib = 0.1f; }},
  {"Winding, fake GPS jump 1 km at 70 s",310, [](In& s, float t) { CITY; s.fake = t > 70 ? 1000 : 0; }},
  {"Wheel jams for 20 s, GPS",           310, [](In& s, float t) { CITY; s.grip = t > 100 && t < 120 ? 0 : 100; }},
  {"Wheel jams for 20 s, no GPS",        310, [](In& s, float t) { CITY; s.gps = 0; s.grip = t > 100 && t < 120 ? 0 : 100; }},
  {"Wheel spins double for 20 s, GPS",   310, [](In& s, float t) { CITY; s.grip = t > 100 && t < 120 ? 200 : 100; }},
};
struct Res { float end, worst, up, yaw, scale; };

Res run(const Case& c, bool wheelOn, uint32_t seed) {
  mockNow = 0; mock = Mock(); mock.nanos = seed * 7919u; gpsChip::chip_init();
  mockNow = 1; mock = Mock(); mock.nanos = seed * 7919u; mock.rising = onPulse; wheelChip::chip_init();
  float size = ((wheelChip::chip_state_t*)mock.timer.user_data)->size;
  ImuNoise nz; nz.seed = seed * 2654435761u | 1; nz.level = 1;
  for (int i = 0; i < 30; i++) nz.uniform();
  Filter kf; Gps gps; Wheel wheel;
  pulses = 0; pulseUs = nowUs = 0;
  double x = 0, y = 0; float v = 0, yaw = 0, sa[3] = {0}, sw[3] = {0}, worst = 0, weather = 0;
  for (int n = 0; n < (int)(c.T / DT); n++) {
    float t = n * DT; In s; c.f(s, t);
    if (v <= 0 && s.acc < 0) s.acc = 0;
    float vm = v + 0.5f * s.acc * DT, ym = yaw + 0.5f * s.turn * DT;
    x += vm * cosf(ym) * DT; y += vm * sinf(ym) * DT; v += s.acc * DT; yaw += s.turn * DT;
    float a[3] = {s.acc, v * s.turn, G}, w[3] = {0, 0, s.turn};
    nz.vib = s.vib * G; nz.apply(a, w, DT);
    mocks[0].signal = s.gps; mocks[1].grip = s.grip;
    if (n % 10 == 5) {
      char b[96]; snprintf(b, sizeof b, "$SIM,%.3f,%.3f,0,%.3f,%.3f,%.3f\n", x + s.fake, y, v * cosf(yaw), v * sinf(yaw), v);
      mocks[0].hear(b); mocks[1].hear(b);
    }
    for (int k = 0; k < 5; k++) { nowUs = n * 10000 + k * 2000; mocks[1].tick(); }
    if (n < 200) for (int i = 0; i < 3; i++) { sa[i] += a[i] / 200; sw[i] += w[i] / 200; }
    if (n == 200) {
      float g = sqrtf(sa[0]*sa[0] + sa[1]*sa[1] + sa[2]*sa[2]);
      kf.init(atan2f(sa[1], sa[2]), atan2f(-sa[0], sqrtf(sa[1]*sa[1] + sa[2]*sa[2])), sw, g);
    }
    if (n >= 200) kf.step(a, w, DT);
    if (n % 100 == 99) {
      mockNow = 0; mock.tick(); std::string o; o.swap(mock.out); mockNow = 1;
      for (char ch : o) if (gps.feed(ch) && n >= 200) {
        if (!gps.haveOrigin()) { if (!gps.settled()) continue; gps.setOrigin(kf.p); }
        float p[3]; gps.toLocal(p); kf.updateGps(p, gps.ve, gps.vn);
      }
    }
    if (n >= 200 && n % 20 == 7) {
      float sp;
      if (wheel.read(pulses, pulseUs, nowUs, sp) && wheelOn) kf.updateWheel(sp, wheel.delay);
      weather += 0.01f * nz.gauss();                         // slow pressure change, assumed
      if (wheelOn) kf.updateHeight(weather + 0.25f * nz.gauss());
    }
    if (n > 200) worst = std::max(worst, (float)hypot(kf.p[0] - x, kf.p[1] - y));
  }
  float r, p, ky; quatToEuler(kf.q, r, p, ky);
  return {(float)hypot(kf.p[0] - x, kf.p[1] - y), worst, fabsf(kf.p[2]), fabsf(remainderf(ky - yaw, 2 * 3.14159265f)) * 57.3f,
          fabsf((1 + kf.ws) * size - 1) * 100};
}

int main() {
  // Worked example from the BMP180 datasheet: 15.0 deg C, 69964 Pa
  Bmp180 b; b.ac1 = 408; b.ac2 = -72; b.ac3 = -14383; b.ac4 = 32741; b.ac5 = 32757; b.ac6 = 23153;
  b.b1 = 6190; b.b2 = 4; b.mb = -32768; b.mc = -8711; b.md = 2868;
  float tc = b.temperature(27898); int pa = b.pressure(23843, 0);
  printf("BMP180 datasheet example: %.1f C, %d Pa (%s)\n\n", tc, pa, pa == 69964 ? "correct" : "WRONG");
  printf("Median of 40 noisy runs. Horizontal error in m: end / worst moment\n");
  for (auto& c : cases) {
    std::vector<float> e[2], w[2], up[2], yw, sc;
    for (int k = 0; k < 2; k++) for (int i = 1; i <= 40; i++) {
      Res r = run(c, k, i); e[k].push_back(r.end); w[k].push_back(r.worst); up[k].push_back(r.up);
      if (k) { yw.push_back(r.yaw); sc.push_back(r.scale); }
    }
    for (auto* v : {&e[0], &e[1], &w[0], &w[1], &up[0], &up[1], &yw, &sc}) std::sort(v->begin(), v->end());
    printf("%-37s before %8.2f /%8.2f | with wheel+baro %6.2f /%6.2f, worst run %6.2f | height %7.2f -> %.2f | yaw %.1f deg, wheel size off %.2f%%\n",
           c.name, e[0][20], w[0][20], e[1][20], w[1][20], w[1][39], up[0][20], up[1][20], yw[20], sc[20]);
  }
}
