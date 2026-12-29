// Desktop test for the GPS network ("gpsai 1"). Runs the real chip code with noise on.
//   g++ -O2 -w -Itest/mock test/test_gps_ai.cpp -o test_gps_ai && ./test_gps_ai     (200 runs a case)
// Add -DGPS_RULES to replace the network with a few simple rules, as a yardstick.
#include "gps_world.h"
static Move go(float at, float g, float s) { return {at, at + s, g * G, 0}; }
// 10 m/s along a winding road
static std::vector<Move> road(float T) {
  std::vector<Move> m = {go(5, 0.1f, 10.2f)};
  for (float t = 20; t < T; t += 16) { m.push_back({t, t + 6, 0, 0.12f}); m.push_back({t + 8, t + 14, 0, -0.12f}); }
  return m;
}
struct Case { const char* name; Drive d; };
int main(int argc, char** argv) {
  int runs = argc > 1 ? atoi(argv[1]) : 200; uint32_t first = argc > 2 ? atoi(argv[2]) : 500000;
  std::vector<Case> cases;
  auto add = [&](const char* n, std::vector<Trouble> q, float T = 120, bool moving = true, float vib = 0) {
    for (int w = 1; w >= 0; w--) { Drive d; d.T = T; d.vib = vib; d.wheel = w; if (moving) d.moves = road(T); d.troubles = q; cases.push_back({n, d}); } };
  add("No trouble", {});
  add("Parked, shaking, no trouble", {}, 120, false, 0.1f);
  add("Weak jammer (12 dB), 40 s", {{JAM, 50, 90, 12, 0}});
  add("Medium jammer (18 dB), 40 s", {{JAM, 50, 90, 18, 0}});
  add("Strong jammer (30 dB), 30 s", {{JAM, 50, 80, 30, 0}});
  add("Street with reflections, 40 s", {{BLOCK, 50, 90, 0.8f, 0}});
  add("Tunnel, 30 s", {{BLOCK, 50, 80, 1, 0}});
  add("Fake jumps 100 m, 40 s", {{FAKE_JUMP, 50, 90, 100, 2}});
  add("Fake jumps 1 km, 60 s", {{FAKE_JUMP, 50, 110, 1000, 1}});
  add("Fake creeps 2 m/s, 50 s", {{FAKE_WALK, 50, 100, 2, 1}});
  add("Clever fake creeps 2 m/s, 50 s", {{FAKE_WALK_SMART, 50, 100, 2, 1}});
  add("Clever fake creeps 0.7 m/s, 60 s", {{FAKE_WALK_SMART, 50, 110, 0.7f, 1}});
  add("Jammed from the start, 18 dB, 60 s", {{JAM, 0, 60, 18, 0}});
  printf("Position error in m, all along the drive: typical run / worst 1 in 20 / the very worst moment\n");
  long clean = 0, falseJam = 0, falseFake = 0;
  for (auto& c : cases) {
    std::vector<float> e[2], w[2]; long jam = 0, jamOn = 0, fk = 0, fkOn = 0, blk = 0, blkJam = 0, seenJ = 0, seenF = 0; double delayJ = 0, delayF = 0;
    for (int m = 0; m < 2; m++) for (int i = 0; i < runs; i++) {
      double sum = 0, big = 0; int n = 0; float firstJ = -1, firstF = -1, tJ = -1, tF = -1;
      play(c.d, m ? GUARD : SKETCH, first + i, [&](const Second& s) {
        sum += s.kfErr * s.kfErr; big = std::max(big, (double)s.kfErr); n++;
        if (!m) return;
        bool J = s.g->jammed, F = s.g->faked;
        if (s.jam > 0) { if (tJ < 0) tJ = s.t; jam++; jamOn += J; if (J && firstJ < 0) firstJ = s.t; }
        if (s.fake > 10) { if (tF < 0) tF = s.t; fk++; fkOn += F; if (F && firstF < 0) firstF = s.t; }
        if (s.block > 0) { blk++; blkJam += J; }
        if (s.jam <= 0 && s.fake < 0 && c.d.troubles.empty()) { clean++; falseJam += J; falseFake += F; }
      });
      e[m].push_back(sqrt(sum / n)); w[m].push_back(big);
      if (firstJ >= 0) { seenJ++; delayJ += firstJ - tJ; } if (firstF >= 0) { seenF++; delayF += firstF - tF; }
    }
    printf("%-33s %-8s", c.name, c.d.wheel ? "wheel" : "no wheel");
    for (int m = 0; m < 2; m++) { std::sort(e[m].begin(), e[m].end()); std::sort(w[m].begin(), w[m].end());
      printf(" | %s %7.2f /%8.2f /%8.1f", m ? "AI " : "old", e[m][runs / 2], e[m][runs * 19 / 20], w[m][runs - 1]); }
    if (jam) printf(" | jam seen in %.1f%% of runs, after %.1f s, %.0f%% of the time", 100.0 * seenJ / runs, seenJ ? delayJ / seenJ : 0, 100.0 * jamOn / jam);
    if (fk) printf(" | fake seen in %.1f%% of runs, after %.1f s, %.0f%% of the time", 100.0 * seenF / runs, seenF ? delayF / seenF : 0, 100.0 * fkOn / fk);
    if (blk) printf(" | wrongly called jamming %.2f%% of the time", 100.0 * blkJam / blk);
    printf("\n"); fflush(stdout);
  }
  // Drives with random speed, turns, shaking and trouble, none of them used in training
  std::vector<float> e[2]; long all = 0, ff = 0, fj = 0, jm = 0, jh = 0, fm = 0, fh = 0;
  for (int m = 0; m < 2; m++) for (int i = 0; i < 5 * runs; i++) {
    double sum = 0; int n = 0; float sinceJ = 99, sinceF = 99;
    play(randomDrive(first + 200000 + i), m ? GUARD : SKETCH, first + 200000 + i, [&](const Second& s) {
      sum += s.kfErr * s.kfErr; n++; if (!m) return;
      sinceJ = s.jam > 0 ? 0 : sinceJ + 1; sinceF = s.fake >= 0 ? 0 : sinceF + 1;
      if (s.jam > 0) { jm++; jh += s.g->jammed; } else if (sinceJ > 4) { all++; fj += s.g->jammed; }
      if (s.fake > 10) { fm++; fh += s.g->faked; } else if (sinceF > 4) ff += s.g->faked;
    });
    e[m].push_back(sqrt(sum / n));
  }
  for (auto& q : e) std::sort(q.begin(), q.end());
  printf("%d random drives: old %.2f /%.2f, AI %.2f /%.2f | jamming seen %.1f%% of the time, false %.3f%% | fakes seen %.1f%%, false %.3f%%\n", 5 * runs,
         e[0][e[0].size() / 2], e[0][e[0].size() * 19 / 20], e[1][e[1].size() / 2], e[1][e[1].size() * 19 / 20], 100.0 * jh / jm, 100.0 * fj / all, 100.0 * fh / fm, 100.0 * ff / all);
  printf("False alarms with no trouble, %ld s: jamming %.3f%%, fake %.3f%% of the time\n", clean, 100.0 * falseJam / clean, 100.0 * falseFake / clean);
}
