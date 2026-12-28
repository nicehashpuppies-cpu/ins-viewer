// gps-neo6m.chip.c - Simulated NEO-6M GPS module for Wokwi (custom chip)
//
// Sends standard NMEA text (RMC and GGA) once a second at 9600 baud, like the
// real module. Errors follow the datasheet: 2.5 m CEP position, 0.1 m/s speed.
// Position errors wander slowly, as real ones do (60 s is an assumed value).
//
// Simulation only: a real GPS knows where it is from satellites. This one is
// told by the sketch, which sends the true motion to the RX pin as
//   $SIM,x,y,z,vx,vy        (metres east, north, up; m/s)
//
// Click the chip while it runs to cut the signal or scale the errors.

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

typedef struct {
  uart_dev_t uart;
  uint32_t signal_attr, error_attr;
  float truth[5];                // x, y, z, vx, vy
  float err[3];
  uint32_t seed, seconds;
  char line[80];
  uint32_t len;
  char tx[200];
} chip_state_t;

static float uniform(chip_state_t *c) {
  c->seed ^= c->seed << 13; c->seed ^= c->seed >> 17; c->seed ^= c->seed << 5;
  return (c->seed >> 8) * (1.0f / 16777216.0f);
}
static float gauss(chip_state_t *c) {
  float u = uniform(c) + 1e-7f;
  return sqrtf(-2 * logf(u)) * cosf(6.2831853f * uniform(c));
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

static void send_fix(void *user_data) {
  chip_state_t *c = (chip_state_t *)user_data;
  float k = attr_read(c->error_attr) / 100.0f;
  int ok = attr_read(c->signal_attr) != 0;
  c->seconds++;

  float a = expf(-1 / TAU), b = sqrtf(1 - a * a);
  for (int i = 0; i < 3; i++) c->err[i] = a * c->err[i] + b * (i < 2 ? POS_STD : ALT_STD) * gauss(c);
  double x = c->truth[0] + k * c->err[0], y = c->truth[1] + k * c->err[1];
  float alt = START_ALT + c->truth[2] + k * c->err[2];
  float ve = c->truth[3] + k * VEL_STD * gauss(c), vn = c->truth[4] + k * VEL_STD * gauss(c);
  float course = atan2f(ve, vn) / (float)DEG;
  if (course < 0) course += 360;

  char la[24], lo[24], tm[16];
  angle(la, START_LAT + y / EARTH_R / DEG, 2, 'N', 'S');
  angle(lo, START_LON + x / (EARTH_R * cos(START_LAT * DEG)) / DEG, 3, 'E', 'W');
  sprintf(tm, "%02u%02u%02u.00", (unsigned)(12 + c->seconds / 3600) % 24,
          (unsigned)(c->seconds / 60) % 60, (unsigned)c->seconds % 60);

  if (ok) sprintf(c->tx, "$GPRMC,%s,A,%s,%s,%.3f,%.2f,251226,,,A", tm, la, lo,
                  sqrtf(ve * ve + vn * vn) / 0.514444f, course);
  else    sprintf(c->tx, "$GPRMC,%s,V,,,,,,,251226,,,N", tm);
  finish(c->tx);
  char *g = c->tx + strlen(c->tx);
  if (ok) sprintf(g, "$GPGGA,%s,%s,%s,1,08,1.0,%.1f,M,47.0,M,,", tm, la, lo, alt);
  else    sprintf(g, "$GPGGA,%s,,,,,0,00,99.9,,,,,,", tm);
  finish(g);
  uart_write(c->uart, (uint8_t *)c->tx, strlen(c->tx));
}

static void on_byte(void *user_data, uint8_t byte) {
  chip_state_t *c = (chip_state_t *)user_data;
  if (byte != '\n') {
    if (c->len < sizeof(c->line) - 1) c->line[c->len++] = (char)byte;
    return;
  }
  c->line[c->len] = 0;
  c->len = 0;
  if (strncmp(c->line, "$SIM,", 5)) return;
  char *p = c->line + 5;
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
  for (int i = 0; i < 20; i++) uniform(c);
  for (int i = 0; i < 3; i++) c->err[i] = (i < 2 ? POS_STD : ALT_STD) * gauss(c);

  uart_config_t uart = {0};
  uart.tx = pin_init("TX", INPUT_PULLUP);
  uart.rx = pin_init("RX", INPUT);
  uart.baud_rate = 9600;
  uart.rx_data = on_byte;
  uart.user_data = c;
  c->uart = uart_init(&uart);

  timer_config_t timer = {0};
  timer.callback = send_fix;
  timer.user_data = c;
  timer_start(timer_init(&timer), 1000000, true);
}
