// wheel.chip.c - Simulated wheel speed sensor for Wokwi (custom chip)
//
// Like a real wheel encoder: one pulse on A for every 5 cm of travel, and B is
// low during that rising edge when rolling forward, high when rolling back.
// The tyre is up to 2% off its nominal size, as real ones are; the filter has
// to work that out for itself.
//
// Simulation only: it learns the true speed from the sketch, by listening to
// the same line as the GPS module:  $SIM,x,y,z,vx,vy,forward speed
//
// Click the chip while it runs to make the wheel jam (0%) or spin (200%).

#include "wokwi-api.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define STEP_M 0.05              // metres per pulse
#ifndef TICK_US
#define TICK_US 2000             // good up to 6 m/s; faster needs shorter ticks
#endif

typedef struct {
  pin_t a, b;
  uint32_t grip_attr;
  double turns;                  // travel in pulses
  float speed, size;             // m/s; actual tyre size / nominal
  char line[80];
  uint32_t len;
} chip_state_t;

static void tick(void *user_data) {
  chip_state_t *c = (chip_state_t *)user_data;
  if (c->speed == 0) return;
  c->turns += c->speed * attr_read(c->grip_attr) / 100.0 / c->size * (TICK_US * 1e-6) / STEP_M;
  double part = c->turns - floor(c->turns);
  pin_write(c->b, part >= 0.25 && part < 0.75 ? HIGH : LOW);
  pin_write(c->a, part < 0.5 ? HIGH : LOW);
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
  char *p = strrchr(c->line, ',');
  c->speed = strtof(p + 1, NULL);
}

void chip_init(void) {
  chip_state_t *c = (chip_state_t *)calloc(1, sizeof(chip_state_t));
  c->a = pin_init("A", OUTPUT_LOW);
  c->b = pin_init("B", OUTPUT_LOW);
  c->grip_attr = attr_init("grip", 100);
  c->turns = 0.6;
  c->size = 1.012f + 0.0001f * ((uint32_t)get_sim_nanos() % 80) - 0.0032f * ((uint32_t)get_sim_nanos() / 80 % 10);

  uart_config_t uart = {0};
  uart.tx = pin_init("TX", INPUT_PULLUP);   // unused, but NO_PIN here stops chip_init in Wokwi
  uart.rx = pin_init("SIM", INPUT);
  uart.baud_rate = 9600;
  uart.rx_data = on_byte;
  uart.user_data = c;
  uart_init(&uart);

  timer_config_t timer = {0};
  timer.callback = tick;
  timer.user_data = c;
  timer_start(timer_init(&timer), TICK_US, true);
}
