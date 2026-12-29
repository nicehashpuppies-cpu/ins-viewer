// gps-neo6m.chip.c - Simulated NEO-6M GPS module for Wokwi (custom chip)
//
// Sends standard NMEA text (RMC, GGA, GSV) once a second at 9600 baud, like the
// real module, and u-blox's own MON-HW message, which carries the noise level and
// the receiver gain (AGC). A real module sends MON-HW only after being asked to.
// Errors follow the datasheet: 2.5 m CEP position, 0.1 m/s speed. Position errors
// wander slowly, as real ones do (60 s is an assumed value). The PPS pin pulses at
// the exact moment each position belongs to; the text arrives up to 0.4 s later.
//
// Simulation only: a real GPS knows where it is from satellites. This one is
// told by the sketch, which sends the true motion to the RX pin as
//   $SIM,x,y,z,vx,vy        (metres east, north, up; m/s)
//   $ATK,jam,block,fake     (jammer dB over the noise, sky blocked %, fake 0/1)
//
// How trouble looks, all assumed but in line with published descriptions:
//   jammer    every satellite gets weaker at once, noise goes up, gain goes down
//   blocked   some satellites vanish and reflections shift the position; noise
//             and gain stay normal
//   fake      the position is wrong. Half the fakes also show equal, slightly
//             too strong satellites; the other half look perfect
//
// Click the chip while it runs to cut the signal, scale the errors, jam or block it.

#include "wokwi-api.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define START_LAT 51.4779        // where the simulation starts (Greenwich)
#define START_LON -0.0015
#define START_ALT 46.0
#define EARTH_R 6378137.0
#define DEG (3.14159265358979 / 180)

#define POS_STD 2.12f            // m per axis = 2.5 m CEP / 1.177
#define ALT_STD 4.0f             // m, assumed
#define VEL_STD 0.1f             // m/s
#define TAU 60.0f                // s, how slowly the position error wanders
#define MAX_SATS 11
#define LOCK_DB 22.0f            // dB-Hz, weaker satellites are lost (assumed)

typedef struct {
  uart_dev_t uart;
  uint32_t signal_attr, error_attr, jam_attr, block_attr;
  pin_t pps;
  uint64_t began, heard;         // when this line, and the last $SIM line, began, ns
  float truth[5];                // x, y, z, vx, vy
  float err[3];
  uint32_t seed, seconds;
  char line[80];
  uint32_t len;
  char tx[600];
  // signal quality. Has its own random numbers, so the ones above never change
  uint32_t seed2;
  float jam, block, fake;        // from $ATK
  int sats, tone, loud;          // satellites in view; kind of jammer; kind of fake
  float base[MAX_SATS], shade[MAX_SATS];
  float bounce[2], rough[2];     // errors from reflections and from weak signals, m
} chip_state_t;

static float uniform(chip_state_t *c) {
  c->seed ^= c->seed << 13; c->seed ^= c->seed >> 17; c->seed ^= c->seed << 5;
  return (c->seed >> 8) * (1.0f / 16777216.0f);
}
static float gauss(chip_state_t *c) {
  float u = uniform(c) + 1e-7f;
  return sqrtf(-2 * logf(u)) * cosf(6.2831853f * uniform(c));
}

static float uniform2(chip_state_t *c) {
  uint32_t keep = c->seed; c->seed = c->seed2;
  float u = uniform(c); c->seed2 = c->seed; c->seed = keep;
  return u;
}
static float gauss2(chip_state_t *c) {
  float u = uniform2(c) + 1e-7f;
  return sqrtf(-2 * logf(u)) * cosf(6.2831853f * uniform2(c));
}

// Add "*checksum\r\n" to a sentence
static void finish(char *s) {
  uint8_t sum = 0;
  for (const char *p = s + 1; *p; p++) sum ^= (uint8_t)*p;
  sprintf(s + strlen(s), "*%02X\r\n", sum);
}

// 51.4779 -> "5128.67400,N"  (degrees and minutes, as NMEA wants)
static void angle(char *out, double deg, int width, char pos, char neg) {
  long m = (long)(fabs(deg) * 6e6 + 0.5);          // in 1/100000 minutes
  sprintf(out, "%0*ld%02ld.%05ld,%c", width, m / 6000000, m % 6000000 / 100000,
          m % 100000, deg < 0 ? neg : pos);
}

static float larger(float a, float b) { return a > b ? a : b; }

// u-blox 6 MON-HW: 68 bytes of data, of which three matter here
static uint32_t mon_hw(uint8_t *m, uint32_t noise, uint32_t agc, uint32_t cw) {
  memset(m, 0, 76);
  m[0] = 0xB5; m[1] = 0x62; m[2] = 0x0A; m[3] = 0x09; m[4] = 68;
  m[6 + 16] = noise; m[6 + 17] = noise >> 8;
  m[6 + 18] = agc;   m[6 + 19] = agc >> 8;
  m[6 + 53] = cw;
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 74; i++) { a += m[i]; b += a; }
  m[74] = a; m[75] = b;
  return 76;
}

static void pps_low(void *user_data) { pin_write(((chip_state_t *)user_data)->pps, LOW); }

static void send_fix(void *user_data) {
  chip_state_t *c = (chip_state_t *)user_data;
  pin_write(c->pps, HIGH);
  float k = attr_read(c->error_attr) / 100.0f;
  int ok = attr_read(c->signal_attr) != 0;
  c->seconds++;

  // Signal strength of each satellite, in dB-Hz (0 = lost)
  float jam = larger(c->jam, attr_read(c->jam_attr)), block = larger(c->block, attr_read(c->block_attr)) / 100;
  float walls = block;                                               // reflections
  if (!ok) block = 1;
  float loss = jam > 0 ? 10 * log10f(1 + powf(10, jam / 10)) : 0, weak = 0;
  if (jam <= 0) c->tone = uniform2(c) < 0.5f;
  if (c->fake <= 0) c->loud = uniform2(c) < 0.5f;
  int loud = c->fake > 0 && c->loud, used = 0, cn0[MAX_SATS];
  for (int i = 0; i < c->sats; i++) {
    c->shade[i] += 0.1f * (gauss2(c) * 1.5f - c->shade[i]);          // slow fading
    float s = loud ? 47 + 0.4f * gauss2(c) : c->base[i] + c->shade[i] + 0.7f * gauss2(c);
    float cover = 1.1f * (i + 0.5f) / c->sats;                       // lowest satellites go first
    if (cover < block || block >= 1) s -= 14 + 14 * uniform2(c);
    s -= loss;
    cn0[i] = s < LOCK_DB || block >= 1 ? 0 : (int)(s + 0.5f);
    if (cn0[i]) { used++; weak += powf(10, (44 - s) / 10); }
  }
  if (used < 4) ok = 0;
  float hdop = used ? powf(8.0f / used, 1.3f) : 99.9f;
  weak = used ? 0.45f * hdop * sqrtf(larger(0, weak / used - 3)) : 0;   // m of extra noise
  for (int i = 0; i < 2; i++) {
    c->rough[i]  = 0.6f * c->rough[i] + 0.8f * weak * gauss2(c);
    c->bounce[i] = 0.88f * c->bounce[i] + 0.47f * 15 * walls * walls * gauss2(c);
  }
  uint32_t agc = (5200 + 25 * gauss2(c)) * powf(10, -(loss + (loud ? 2 : 0)) / 45);
  uint32_t noise = (95 + 2 * gauss2(c)) * powf(10, (loss + (loud ? 1 : 0)) / 25);
  uint32_t cw = jam > 0 && c->tone ? 255 * (1 - expf(-loss / 8)) : 6 + 5 * uniform2(c);

  float a = expf(-1 / TAU), b = sqrtf(1 - a * a);
  for (int i = 0; i < 3; i++) c->err[i] = a * c->err[i] + b * (i < 2 ? POS_STD : ALT_STD) * gauss(c);
  float late = (get_sim_nanos() - c->heard) * 1e-9f;                  // since the last $SIM
  if (late > 0.5f) late = 0;
  double x = c->truth[0] + c->truth[3] * late + k * (c->err[0] + c->rough[0] + c->bounce[0]);
  double y = c->truth[1] + c->truth[4] * late + k * (c->err[1] + c->rough[1] + c->bounce[1]);
  float alt = START_ALT + c->truth[2] + k * c->err[2];
  float vs = k * (VEL_STD + 0.05f * weak + 0.4f * walls * walls);
  float ve = c->truth[3] + vs * gauss(c), vn = c->truth[4] + vs * gauss(c);
  float course = atan2f(ve, vn) / (float)DEG;
  if (course < 0) course += 360;

  char la[32], lo[32], tm[32];
  angle(la, START_LAT + y / EARTH_R / DEG, 2, 'N', 'S');
  angle(lo, START_LON + x / (EARTH_R * cos(START_LAT * DEG)) / DEG, 3, 'E', 'W');
  sprintf(tm, "%02u%02u%02u.00", (unsigned)(12 + c->seconds / 3600) % 24,
          (unsigned)(c->seconds / 60) % 60, (unsigned)c->seconds % 60);

  if (ok) sprintf(c->tx, "$GPRMC,%s,A,%s,%s,%.3f,%.2f,251226,,,A", tm, la, lo,
                  sqrtf(ve * ve + vn * vn) / 0.514444f, course);
  else    sprintf(c->tx, "$GPRMC,%s,V,,,,,,,251226,,,N", tm);
  finish(c->tx);
  char *g = c->tx + strlen(c->tx);
  if (ok) sprintf(g, "$GPGGA,%s,%s,%s,1,%02d,%.1f,%.1f,M,47.0,M,,", tm, la, lo, used, hdop, alt);
  else    sprintf(g, "$GPGGA,%s,,,,,0,%02d,99.9,,,,,,", tm, used);
  finish(g);
  int lines = (c->sats + 3) / 4;
  for (int n = 0; n < lines; n++) {                                  // satellites, four a line
    g = c->tx + strlen(c->tx);
    sprintf(g, "$GPGSV,%d,%d,%02d", lines, n + 1, c->sats);
    for (int i = 4 * n; i < c->sats && i < 4 * n + 4; i++) {
      sprintf(g + strlen(g), ",%02d,%02d,%03d,", 2 + 3 * i, 12 + 6 * i, (37 * i) % 360);
      if (cn0[i]) sprintf(g + strlen(g), "%02d", cn0[i]);
    }
    finish(g);
  }
  uint32_t n = strlen(c->tx);
  n += mon_hw((uint8_t *)c->tx + n, noise, agc > 8191 ? 8191 : agc, cw);
  uart_write(c->uart, (uint8_t *)c->tx, n);
}

static void on_byte(void *user_data, uint8_t byte) {
  chip_state_t *c = (chip_state_t *)user_data;
  if (byte == '$') c->began = get_sim_nanos();
  if (byte != '\n') {
    if (c->len < sizeof(c->line) - 1) c->line[c->len++] = (char)byte;
    return;
  }
  c->line[c->len] = 0;
  c->len = 0;
  char *p = c->line + 5;
  if (!strncmp(c->line, "$ATK,", 5)) {
    c->jam = strtof(p, &p); if (*p == ',') p++;
    c->block = strtof(p, &p); if (*p == ',') p++;
    c->fake = strtof(p, &p);
    return;
  }
  if (strncmp(c->line, "$SIM,", 5)) return;
  c->heard = c->began;
  for (int i = 0; i < 5; i++) {
    c->truth[i] = strtof(p, &p);
    if (*p == ',') p++;
  }
}

void chip_init(void) {
  chip_state_t *c = (chip_state_t *)calloc(1, sizeof(chip_state_t));
  c->seed = 2463534242u ^ (uint32_t)get_sim_nanos();
  c->signal_attr = attr_init("signal", 1);
  c->error_attr = attr_init("error", 100);
  c->jam_attr = attr_init("jam", 0);
  c->block_attr = attr_init("block", 0);
  for (int i = 0; i < 20; i++) uniform(c);
  for (int i = 0; i < 3; i++) c->err[i] = (i < 2 ? POS_STD : ALT_STD) * gauss(c);

  c->seed2 = c->seed ^ 0x5bd1e995u;
  if (!c->seed2) c->seed2 = 1;
  for (int i = 0; i < 20; i++) uniform2(c);
  c->sats = 8 + (int)(uniform2(c) * 3.99f);
  for (int i = 0; i < c->sats; i++) c->base[i] = 37 + 8.0f * i / c->sats + 2 * uniform2(c);

  uart_config_t uart = {0};
  uart.tx = pin_init("TX", INPUT_PULLUP);
  uart.rx = pin_init("RX", INPUT);
  uart.baud_rate = 9600;
  uart.rx_data = on_byte;
  uart.user_data = c;
  c->uart = uart_init(&uart);

  c->pps = pin_init("PPS", OUTPUT_LOW);
  timer_config_t timer = {0};
  timer.user_data = c;
  timer.callback = pps_low;                                          // ends each pulse
  timer_start(timer_init(&timer), 100000, true);
  timer.callback = send_fix;
  timer_start(timer_init(&timer), 1000000, true);
}
