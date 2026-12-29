// Stand-in for Wokwi's chip API, so the desktop tests can run the real chip
// code. `mock` is the chip in use: mocks[0] is the GPS, mocks[1] the wheel.
#pragma once
#include <stdint.h>
#include <string>
typedef int pin_t; typedef uint32_t uart_dev_t; typedef uint32_t timer_t_;
#define timer_t timer_t_
#ifndef HIGH
#define LOW 0
#define HIGH 1
#endif
#define NO_PIN (-1)
enum { INPUT, OUTPUT, INPUT_PULLUP, OUTPUT_LOW = 16 };
typedef struct { void* user_data; pin_t rx, tx; uint32_t baud_rate;
  void (*rx_data)(void*, uint8_t); void (*write_done)(void*); } uart_config_t;
typedef struct { void* user_data; void (*callback)(void*); } timer_config_t;
struct Mock { uart_config_t uart; timer_config_t timer; std::string out; uint32_t signal = 1, error = 100, grip = 100, jam = 0, block = 0;
  uint64_t nanos = 0; int a = 0, b = 0; void (*rising)() = nullptr;
  void hear(const char* s) { for (; *s; s++) uart.rx_data(uart.user_data, *s); }
  void tick() { timer.callback(timer.user_data); } };
static Mock mocks[2];
static int mockNow = 0;
#define mock mocks[mockNow]
static pin_t pin_init(const char* n, uint32_t) { return n[0]; }
static void pin_write(pin_t p, uint32_t v) {
  if (p == 'P') return;          // the GPS's PPS pulse: the tests know the time
  if (p == 'B') mock.b = v;
  else { bool up = v && !mock.a; mock.a = v; if (up && mock.rising) mock.rising(); }
}
static uint32_t attr_init(const char* n, uint32_t) { return n[0]; }
static uint32_t attr_read(uint32_t id) { return id == 's' ? mock.signal : id == 'e' ? mock.error : id == 'j' ? mock.jam : id == 'b' ? mock.block : mock.grip; }
static uart_dev_t uart_init(const uart_config_t* c) { mock.uart = *c; return 0; }
static bool uart_write(uart_dev_t, uint8_t* b, uint32_t n) { mock.out.append((char*)b, n); return true; }
static timer_t timer_init(const timer_config_t* c) { mock.timer = *c; return 0; }
static void timer_start(timer_t, uint32_t, bool) {}
static uint64_t get_sim_nanos(void) { return mock.nanos; }
