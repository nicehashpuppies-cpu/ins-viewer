// A simulated drive for testing and training the GPS network: a vehicle with noisy
// sensors, the real GPS and wheel chip code, and trouble for the GPS. Timing is as
// in the sketch: text arrives at 9600 baud and is read every 0.1 s.
#pragma once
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
#define TICK_US 500                // drives here reach 15 m/s
namespace wheelChip {
#include "../wheel.chip.c"
}
#include "../gps.h"
#include "../gps_ai.h"
#include "../imu_noise.h"
#include "../ins_kf.h"
#include "../wheel.h"

const float G = 9.80665f, DT = 0.01f, PI2 = 6.2831853f;
static int32_t pulses; static uint32_t pulseUs, nowUs;
static void onPulse() { pulses += mocks[1].b ? -1 : 1; pulseUs = nowUs; }

struct Move  { float from, to, acc, turn; };                       // m/s^2, rad/s
enum Kind { JAM, BLOCK, FAKE_JUMP, FAKE_WALK, FAKE_WALK_SMART };
struct Trouble { Kind kind; float from, to, size, dir; };          // dB | 0..1 | m | m/s | m/s, speed too
struct Drive {
  float T = 120, vib = 0; bool wheel = true;
  std::vector<Move> moves; std::vector<Trouble> troubles;
};

enum Mode { SKETCH, GUARD };                                       // as before | with the network
struct Second {                                                    // what happened in one GPS second
  float t, jam, block, fake, errE, errN, errVe, errVn, kfErr; bool fix; const GpsGuard* g; const Gps* gps;
};

template <class F> void play(const Drive& d, Mode mode, uint32_t seed, F each) {
  mockNow = 0; mock = Mock(); mock.nanos = seed * 7919u; gpsChip::chip_init();
  mockNow = 1; mock = Mock(); mock.nanos = seed * 7919u; mock.rising = onPulse; wheelChip::chip_init();
  ImuNoise nz; nz.seed = seed * 2654435761u | 1; nz.level = 1;
  for (int i = 0; i < 30; i++) nz.uniform();
  ins::Filter kf; Gps gps; Wheel wheel; GpsGuard guard;
  pulses = 0; pulseUs = nowUs = 0;
  double x = 0, y = 0; float v = 0, yaw = 0, sa[3] = {0}, sw[3] = {0}, weather = 0;
  std::string wire; size_t read = 0; int sent = 0; Second s = {}; bool ready = false;
  double fx = 0, fy = 0; float fvx = 0, fvy = 0; std::vector<double> walk(d.troubles.size(), 0);
  for (int n = 0; n < (int)(d.T / DT); n++) {
    float t = n * DT, acc = 0, turn = 0;
    for (auto& m : d.moves) if (t >= m.from && t < m.to) { acc += m.acc; turn += m.turn; }
    if (v + acc * DT < 0) acc = -v / DT;
    if (v < 0.3f) turn = 0;
    float vm = v + 0.5f * acc * DT, ym = yaw + 0.5f * turn * DT;
    x += vm * cosf(ym) * DT; y += vm * sinf(ym) * DT; v += acc * DT; yaw += turn * DT;
    float a[3] = {acc, v * turn, G}, w[3] = {0, 0, turn};
    nz.vib = n >= 200 ? d.vib * G : 0; nz.apply(a, w, DT);
    mocks[0].nanos = mocks[1].nanos = (uint64_t)n * 10000000;

    float jam = 0, block = 0, fe = 0, fn = 0, fve = 0, fvn = 0; bool fake = false;   // the trouble now
    for (size_t i = 0; i < d.troubles.size(); i++) {
      auto& q = d.troubles[i]; if (t < q.from || t >= q.to) continue;
      float c = cosf(q.dir), z = sinf(q.dir);
      if (q.kind == JAM) jam = std::max(jam, q.size * std::min(1.0f, (t - q.from) / 3 + 0.3f));
      else if (q.kind == BLOCK) block = std::max(block, q.size);
      else {
        fake = true;
        if (q.kind == FAKE_JUMP) walk[i] = q.size; else walk[i] += q.size * DT;
        fe += walk[i] * c; fn += walk[i] * z;
        if (q.kind == FAKE_WALK_SMART) { fve += q.size * c; fvn += q.size * z; }
      }
    }
    if (n % 10 == 5) {
      char b[96]; snprintf(b, sizeof b, "$SIM,%.3f,%.3f,0,%.3f,%.3f,%.3f\n", x + fe, y + fn, v * cosf(yaw) + fve, v * sinf(yaw) + fvn, v);
      mocks[0].hear(b); mocks[1].hear(b);
      snprintf(b, sizeof b, "$ATK,%.1f,%.0f,%d\n", jam, block * 100, fake); mocks[0].hear(b);
    }
    for (int k = 0; k < 20; k++) { nowUs = n * 10000 + k * TICK_US; mocks[1].tick(); }
    if (n < 200) for (int i = 0; i < 3; i++) { sa[i] += a[i] / 200; sw[i] += w[i] / 200; }
    if (n == 200) {
      float g = sqrtf(sa[0]*sa[0] + sa[1]*sa[1] + sa[2]*sa[2]);
      kf.init(atan2f(sa[1], sa[2]), atan2f(-sa[0], hypotf(sa[1], sa[2])), sw, g);
    }
    if (n < 200) continue;
    kf.step(a, w, DT);
    if (n % 100 == 99) {                                           // the GPS second
      mockNow = 0; mock.out.clear(); mock.tick(); wire = mock.out; mockNow = 1; read = 0; sent = n;
      s = {t, jam, block, hypotf(fe, fn), 0, 0, 0, 0, 0, false, &guard, &gps}; if (!fake) s.fake = -1;
      fx = x; fy = y; fvx = v * cosf(yaw); fvy = v * sinf(yaw);
    }
    if (n % 10 == 5) {                                             // read what has arrived
      size_t upTo = std::min(wire.size(), (size_t)((n - sent) * DT * 960));
      for (; read < upTo; read++) {
        bool fix = gps.feed(wire[read]);
        if (fix && !gps.haveOrigin() && gps.settled()) gps.setOrigin(kf.p);
        if (mode == SKETCH && fix && gps.haveOrigin()) { float p[3]; gps.toLocal(p); kf.updateGps(p, gps.ve, gps.vn); }
        if (gps.report) { gps.report = false; ready = true; }
      }
      if (ready) {
        ready = false;
        s.fix = gps.fixOk && gps.haveOrigin();
        guard.act = mode == GUARD;
        guard.step(gps, kf, (n - sent) * DT);
        if (s.fix) { float p[3]; gps.toLocal(p); s.errE = p[0] - fx; s.errN = p[1] - fy; s.errVe = gps.ve - fvx; s.errVn = gps.vn - fvy; }
        s.kfErr = hypot(kf.p[0] - x, kf.p[1] - y);
        each(s);
      }
    }
    if (n % 20 == 7 && d.wheel) {
      float sp; if (wheel.read(pulses, pulseUs, nowUs, sp)) kf.updateWheel(sp, wheel.delay);
      weather += 0.01f * nz.gauss(); kf.updateHeight(weather + 0.25f * nz.gauss());
    }
  }
  free(mocks[0].uart.user_data); free(mocks[1].uart.user_data);
}

// A random drive: up to 15 m/s, stops, turns, and up to 3 kinds of trouble
inline Drive randomDrive(uint32_t seed) {
  ImuNoise r; r.seed = seed * 2246822519u | 1; for (int i = 0; i < 30; i++) r.uniform();
  auto u = [&](float a, float b) { return a + (b - a) * r.uniform(); };
  Drive d; d.T = 150; d.wheel = r.uniform() < 0.6f; d.vib = r.uniform() < 0.4f ? u(0.02f, 0.15f) : 0;
  if (r.uniform() < 0.85f) {
    float t = u(4, 25), v = 0;
    while (t < d.T) {
      float target = r.uniform() < 0.25f ? 0 : u(1, 15), g = u(0.02f, 0.25f) * G, dt = fabsf(target - v) / g;
      if (dt > 0.1f) d.moves.push_back({t, t + dt, target > v ? g : -g, 0});
      t += dt; v = target; float hold = u(3, 30);
      if (r.uniform() < 0.6f && v > 1) { float w = u(-0.3f, 0.3f); d.moves.push_back({t + 1, t + 1 + u(2, hold), 0, w}); }
      t += hold;
    }
  }
  int k = (int)u(0, 3.99f); float t = u(12, 50);
  if (r.uniform() < 0.12f) { float end = u(15, 60); d.troubles.push_back({JAM, -10, end, u(8, 24), 0}); t = end + u(8, 30); }   // jammed at power-up
  for (int i = 0; i < k && t < d.T - 10; i++) {
    float len = u(5, 60), what = r.uniform(), dir = u(0, PI2);
    if (what < 0.32f)      d.troubles.push_back({JAM, t, t + len, u(4, 34), dir});
    else if (what < 0.55f) d.troubles.push_back({BLOCK, t, t + len * 0.7f, r.uniform() < 0.25f ? 1 : u(0.3f, 0.95f), dir});
    else if (what < 0.75f) d.troubles.push_back({FAKE_JUMP, t, t + len, expf(u(logf(15), logf(3000))), dir});
    else if (what < 0.87f) d.troubles.push_back({FAKE_WALK, t, t + len, u(0.5f, 8), dir});
    else                   d.troubles.push_back({FAKE_WALK_SMART, t, t + len, u(0.5f, 8), dir});
    t += len + u(8, 40);
  }
  return d;
}
