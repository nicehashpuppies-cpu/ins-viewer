// gps.h - Reads NMEA text from a GPS module (RMC and GGA sentences)
//
// Works with a real NEO-6M or the simulated one. Plain C++ with no Arduino
// calls. Feed it characters; feed() returns true when a new fix is complete.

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

  bool feed(char ch) {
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

    const char* f[16] = {buf};                             // split at commas
    int n = 1;
    for (char* p = buf; *p && n < 16; p++) if (*p == ',') { *p = 0; f[n++] = p + 1; }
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
      if (rmcOk && atoi(f[6]) > 0) { alt = atof(f[9]); fixes++; return true; }
    }
    return false;
  }
};
