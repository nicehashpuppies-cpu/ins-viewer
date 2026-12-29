// Writes one row a second of simulated driving for train_gps_ai.py:
// drive number, 18 clues, jam dB, blocked, fake m, has fix, 4 errors
#include "../test/gps_world.h"
int main(int argc, char** argv) {
  uint32_t first = atoi(argv[1]), count = atoi(argv[2]); Mode m = atoi(argv[3]) ? GUARD : SKETCH;
  FILE* f = fopen(argv[4], "wb");
  for (uint32_t i = first; i < first + count; i++)
    play(randomDrive(i), m == GUARD && i % 5 == 0 ? SKETCH : m, i, [&](const Second& s) {
      const int C = GpsGuard::CLUES; float r[GpsGuard::CLUES + 9] = {(float)(i - first)};
      memcpy(r + 1, s.g->clue[GpsGuard::SECONDS - 1], C * sizeof(float));
      float e[8] = {s.jam, s.block, s.fake, (float)s.fix, s.errE, s.errN, s.errVe, s.errVn}; memcpy(r + 1 + C, e, sizeof e);
      fwrite(r, sizeof r, 1, f);
    });
  fclose(f);
}
