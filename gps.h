// gps.h - Reads a GPS module: NMEA text (RMC, GGA, GSV) and u-blox's MON-HW
//
// Written for the NEO-6M; tried with the simulated one only. Plain C++ with no
// Arduino calls. Feed it characters; feed() returns true when a new fix is
// complete. `report` turns true a little later, once everything about this
// second has arrived, also when there is no fix. The caller sets it back.

#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

struct Gps {
  double lat = 0, lon = 0;         // degrees
  float alt = 0;                   // m
  float ve = 0, vn = 0;            // speed east and north, m/s
  uint32_t fixes = 0, badSums = 0;

  bool report = false, fixOk = false;
  int   used = 0, seen = 0;        // satellites used, and with any signal
  float hdop = 99.9f;              // how well they are spread, 1 = good
  float cn0 = 0, cn0Spread = 0;    // mean signal strength and its spread, dB-Hz
  float agc = 0, noise = 0, cw = 0;   // receiver gain, noise, jamming indicator
  bool  haveHw = false;            // MON-HW seen

  bool feed(char ch) {
    if (binary(ch)) return false;
    if (ch == '$') { len = 0; }
    if (ch == '\r') return false;
    if (ch != '\n') { if (len < sizeof buf - 1) buf[len++] = ch; return false; }
    buf[len] = 0; len = 0;
    return sentence();
  }

  // Two fixes in a row close together? Used before trusting one as the origin
  bool settled() const { return fixes > 1 && hypot((lon - prevLon) * cos(lat * RAD), lat - prevLat) * RAD * EARTH < 10; }

  // Sets the map origin so that the current fix lands on local position p
  bool haveOrigin() const { return originSet; }
  void setOrigin(const float p[3]) {
    lat0 = lat - p[1] / EARTH / RAD;
    lon0 = lon - p[0] / (EARTH * cos(lat * RAD)) / RAD;
    alt0 = alt - p[2];
    originSet = true;
  }
  // Fix as metres east (x), north (y) and up (z) of the origin
  void toLocal(float p[3]) const {
    p[0] = (float)((lon - lon0) * RAD * EARTH * cos(lat0 * RAD));
    p[1] = (float)((lat - lat0) * RAD * EARTH);
    p[2] = alt - alt0;
  }

 private:
  static constexpr double EARTH = 6378137.0, RAD = 3.14159265358979 / 180;
  uint8_t ubx[80];                 // a u-blox message being read
  uint8_t at = 0;
  float sum1 = 0, sum2 = 0;        // satellites of this second, added up
  int   sats = 0;

  // u-blox messages start with B5 62, which never appear in NMEA text
  bool binary(char ch) {
    uint8_t b = (uint8_t)ch;
    if (at == 0) { if (b != 0xB5) return false; ubx[at++] = b; return true; }
    if (at == 1 && b != 0x62) { at = 0; return false; }
    ubx[at++] = b;
    if (at < 6) return true;
    int size = ubx[4] | ubx[5] << 8;
    if (size > (int)sizeof ubx - 8) { at = 0; return true; }     // too long for us
    if (at < size + 8) return true;
    at = 0;
    uint8_t x = 0, y = 0;
    for (int i = 2; i < size + 6; i++) { x += ubx[i]; y += x; }
    if (x != ubx[size + 6] || y != ubx[size + 7]) { badSums++; return true; }
    if (ubx[2] == 0x0A && ubx[3] == 0x09 && size == 68) {        // MON-HW, u-blox 6
      const uint8_t* m = ubx + 6;
      noise = m[16] | m[17] << 8; agc = m[18] | m[19] << 8; cw = m[53];
      report = haveHw; haveHw = true;
    }
    return true;
  }

  char buf[100];
  uint8_t len = 0;
  bool originSet = false, rmcOk = false;
  double lat0 = 0, lon0 = 0, prevLat = 0, prevLon = 0;
  float alt0 = 0;

  static double angle(const char* f, const char* hemi) {   // "5128.67400","N"
    double v = atof(f);
    int deg = (int)(v / 100);
    v = deg + (v - deg * 100) / 60;
    return (*hemi == 'S' || *hemi == 'W') ? -v : v;
  }

  bool sentence() {
    char* star = strchr(buf, '*');
    if (buf[0] != '$' || !star) return false;
    uint8_t sum = 0;
    for (char* p = buf + 1; p < star; p++) sum ^= (uint8_t)*p;
    if (sum != strtoul(star + 1, nullptr, 16)) { badSums++; return false; }
    *star = 0;

    const char* f[24] = {buf};                             // split at commas
    int n = 1;
    for (char* p = buf; *p && n < 24; p++) if (*p == ',') { *p = 0; f[n++] = p + 1; }
    if (strlen(f[0]) < 6) return false;

    if (!strcmp(f[0] + 3, "RMC") && n > 8) {
      rmcOk = *f[2] == 'A';
      if (rmcOk) {
        prevLat = lat; prevLon = lon;
        lat = angle(f[3], f[4]); lon = angle(f[5], f[6]);
        float speed = atof(f[7]) * 0.514444f, course = atof(f[8]) * (float)RAD;
        ve = speed * sinf(course); vn = speed * cosf(course);
      }
    } else if (!strcmp(f[0] + 3, "GGA") && n > 9) {
      used = atoi(f[7]); hdop = atof(f[8]);
      fixOk = rmcOk && atoi(f[6]) > 0;
      if (rmcOk && atoi(f[6]) > 0) { alt = atof(f[9]); fixes++; return true; }
    } else if (!strcmp(f[0] + 3, "GSV") && n > 3) {
      if (atoi(f[2]) == 1) { sum1 = sum2 = 0; sats = 0; }
      for (int i = 7; i < n; i += 4) if (float s = atof(f[i])) { sum1 += s; sum2 += s * s; sats++; }
      if (atoi(f[2]) == atoi(f[1])) {                          // last line of the list
        seen = sats; cn0 = sats ? sum1 / sats : 0;
        float v = sats ? sum2 / sats - cn0 * cn0 : 0; cn0Spread = v > 0 ? sqrtf(v) : 0;
        report = !haveHw;
      }
    }
    return false;
  }
};
