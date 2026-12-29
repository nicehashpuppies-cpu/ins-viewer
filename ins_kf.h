// ins_kf.h - Strapdown INS with a 16-state error-state Kalman filter (ESKF)
//
// Plain C++ with no Arduino calls, so the same file runs on the ESP32 and
// in a desktop test program.
//
// Nominal state (kept as normal numbers):
//   q   orientation quaternion, body -> earth (w, x, y, z)
//   v   velocity, earth frame, m/s   (z up)
//   p   position, earth frame, m
//   ba  accelerometer bias, m/s^2
//   bg  gyro bias, rad/s
//   ws  wheel scale error (0.01 = the wheel sensor reads 1% high)
//
// Error state (what the filter estimates, 16 numbers):
//   [ dp(3)  dv(3)  dth(3)  dba(3)  dbg(3)  dws(1) ]
//   dth is a small rotation in the BODY frame: q_true = q * dq(dth)
//
// Measurements, used only while the sensor is detected as still:
//   ZUPT  - zero velocity update:      v = 0
//   ZARU  - zero angular rate update:  gyro reading = gyro bias
//   Tilt  - gravity update:            accel reading = R^T * g + accel bias
// These stop velocity and position drift while the sensor rests and let the
// filter learn the sensor biases. Heading (yaw) cannot be observed from them,
// only its drift rate.
//
// GPS, when there is a fix, works at any time:
//   position and horizontal speed. They limit drift while moving or shaking,
//   and a clear GPS speed also stops the filter from calling a steady cruise
//   "still", which the motion sensor alone cannot tell apart.
//   Each fix is first checked against what the filter expects. One that is too
//   far off (a reflection, or a faked signal) is ignored.
//
// Wheel sensor: forward speed, and a vehicle does not slide sideways or jump.
//   Works without GPS, and tells "still" from "cruising".
// Barometer: height.
//
// Shaking mode (aiOn, off by default): a small neural network (motion_ai.h) also
// votes "still", and shaken readings are trusted less. Off, none of it runs.

#pragma once
#include <math.h>
#include <string.h>
#ifndef MOTION_DETECTOR            // the tests can swap in something simpler
#include "motion_ai.h"
#define MOTION_DETECTOR MotionAI
#endif

namespace ins {

const int N = 16;
enum { P0 = 0, V0 = 3, TH = 6, BA = 9, BG = 12, WS = 15 };

// ---- small vector / quaternion helpers ----
inline void quatMul(const float a[4], const float b[4], float o[4]) {
  o[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
  o[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
  o[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
  o[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
}

inline void quatNormalize(float q[4]) {
  float m = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
  for (int i = 0; i < 4; i++) q[i] /= m;
}

// q <- q * exp(rotation vector th)
inline void quatRotate(float q[4], const float th[3]) {
  float ang = sqrtf(th[0]*th[0] + th[1]*th[1] + th[2]*th[2]);
  float dq[4];
  if (ang > 1e-9f) {
    float s = sinf(ang / 2) / ang;
    dq[0] = cosf(ang / 2); dq[1] = s*th[0]; dq[2] = s*th[1]; dq[3] = s*th[2];
  } else {
    dq[0] = 1; dq[1] = th[0]/2; dq[2] = th[1]/2; dq[3] = th[2]/2;
  }
  float nq[4];
  quatMul(q, dq, nq);
  memcpy(q, nq, sizeof nq);
  quatNormalize(q);
}

// Rotation matrix (body -> earth) from quaternion
inline void quatToR(const float q[4], float R[3][3]) {
  float w = q[0], x = q[1], y = q[2], z = q[3];
  R[0][0] = 1 - 2*(y*y + z*z); R[0][1] = 2*(x*y - w*z);     R[0][2] = 2*(x*z + w*y);
  R[1][0] = 2*(x*y + w*z);     R[1][1] = 1 - 2*(x*x + z*z); R[1][2] = 2*(y*z - w*x);
  R[2][0] = 2*(x*z - w*y);     R[2][1] = 2*(y*z + w*x);     R[2][2] = 1 - 2*(x*x + y*y);
}

inline void quatToEuler(const float q[4], float& roll, float& pitch, float& yaw) {
  float W = q[0], X = q[1], Y = q[2], Z = q[3];
  roll = atan2f(2*(W*X + Y*Z), 1 - 2*(X*X + Y*Y));
  float sp = 2*(W*Y - Z*X); sp = sp > 1 ? 1 : (sp < -1 ? -1 : sp);
  pitch = asinf(sp);
  yaw = atan2f(2*(W*Z + X*Y), 1 - 2*(Y*Y + Z*Z));
}

// Quaternion for a given roll and pitch, yaw = 0 (ZYX order)
inline void quatFromRollPitch(float roll, float pitch, float q[4]) {
  float cr = cosf(roll/2), sr = sinf(roll/2), cp = cosf(pitch/2), sp = sinf(pitch/2);
  q[0] = cr*cp; q[1] = sr*cp; q[2] = cr*sp; q[3] = -sr*sp;
}

// ---- plain strapdown INS, no filter (kept for comparison) ----
struct FreeINS {
  float q[4] = {1, 0, 0, 0}, v[3] = {0, 0, 0}, p[3] = {0, 0, 0};
  float bg[3] = {0, 0, 0};   // fixed gyro bias from start-up calibration
  float g = 9.80665f;

  void step(const float a[3], const float w[3], float dt) {
    float th[3] = {(w[0]-bg[0])*dt, (w[1]-bg[1])*dt, (w[2]-bg[2])*dt};
    quatRotate(q, th);
    float R[3][3]; quatToR(q, R);
    for (int i = 0; i < 3; i++) {
      float an = R[i][0]*a[0] + R[i][1]*a[1] + R[i][2]*a[2] - (i == 2 ? g : 0);
      float v0 = v[i];
      v[i] += an * dt;
      p[i] += 0.5f * (v0 + v[i]) * dt;
    }
  }
};

// ---- INS + error-state Kalman filter ----
struct Filter {
  // nominal state
  float q[4] = {1, 0, 0, 0}, v[3] = {0, 0, 0}, p[3] = {0, 0, 0};
  float ba[3] = {0, 0, 0}, bg[3] = {0, 0, 0};
  float ws = 0;
  float g = 9.80665f;

  // error covariance
  float P[N][N];

  // tuning (units per sqrt(s) for noise densities)
  float accNoise   = 0.05f;    // m/s^2/sqrt(Hz)   white noise on accel
  float gyroNoise  = 0.002f;   // rad/s/sqrt(Hz)   white noise on gyro
  float accWalk    = 0.001f;   // m/s^2/sqrt(s)    accel bias random walk
  float gyroWalk   = 0.0001f;  // rad/s/sqrt(s)    gyro bias random walk
  float zuptStd    = 0.02f;    // m/s
  float tiltStd    = 0.1f;     // m/s^2
  float zaruStd    = 0.002f;   // rad/s

  // Still detector, with limits set for real MPU-6050 noise (see imu_noise.h).
  // Two ways to be called still:
  //  fast: for 0.2 s the smoothed accelerometer agrees with the gravity and
  //        bias the filter already expects, and there is no rotation
  //  slow: for 3 s the reading is steady and as long as gravity, whatever its
  //        direction. This recovers when the filter's own tilt is wrong; real
  //        pushes are rarely that steady for that long
  float stillAcc   = 0.25f;    // fast: smoothed accel mismatch, m/s^2
  float steadyAcc  = 0.05f;    // slow: | |a| - g | of the smoothed accel, m/s^2
  float jitterAcc  = 0.25f;    // slow: one reading against the smoothed one, m/s^2
  float stillGyro  = 0.0175f;  // smoothed |w - bg|, rad/s (1 deg/s)
  int   stillNeed  = 20;       // samples in a row for fast (0.2 s at 100 Hz)
  int   steadyNeed = 300;      // samples in a row for slow (3 s)
  int   stillCount = 0, steadyCount = 0;
  bool  still      = false;
  float lpA[3] = {0, 0, 0}, lpW[3] = {0, 0, 0};   // smoothed readings

  // Shaking mode
  bool  aiOn       = false;
  MOTION_DETECTOR ai;
  float shakeTrust = 3;        // extra measurement noise per unit of shaking
  void useAi(bool on) { aiOn = on; aiStill = false; shakeA = shakeW = 0; ai.reset(); }

  // GPS. Its position error wanders slowly, so fixes are not independent;
  // gpsPosStd is set above the datasheet value to allow for that.
  float gpsPosStd  = 6.0f;     // m
  float gpsAltStd  = 12.0f;    // m
  float gpsVelStd  = 0.15f;    // m/s
  float gpsMoving  = 0.5f;     // speed above this means not still, m/s
  float gpsPosGate = 3.0f;     // ignore a fix further off than this many
  float gpsVelGate = 5.0f;     //   standard deviations (0 = accept everything)
  float gpsNewSpeed = 3.0f;    // largest speed GPS may reveal while "still", m/s
  float gpsSpeed   = 0;
  float gpsAge     = 1e6f;     // s since the last accepted fix
  int   gpsBad     = 0;        // fixes ignored in a row
  bool  keepCruise = false;    // see detectStill; on when the GPS network is on

  float wheelStd    = 0.05f;   // m/s
  float slideStd    = 0.1f;    // sideways and vertical speed of a vehicle, m/s
  float wheelGate   = 5.0f;    // ignore a speed further off than this many sigmas
  float wheelJump   = 0.3f;    // largest speed the wheel may reveal while "still"
  float wheelSpeed  = 0;
  float wheelAge    = 1e6f;    // s since the last accepted wheel speed
  int   wheelBad    = 0;       // speeds ignored in a row
  float baroStd     = 0.7f;    // m, includes slow weather changes

  float dx[N];

  void init(float roll, float pitch, const float gyroBias[3], float gravity) {
    quatFromRollPitch(roll, pitch, q);
    memset(v, 0, sizeof v); memset(p, 0, sizeof p); memset(ba, 0, sizeof ba);
    ws = 0;
    memcpy(bg, gyroBias, sizeof bg);
    g = gravity;
    float R[3][3]; quatToR(q, R);
    for (int i = 0; i < 3; i++) { lpA[i] = R[2][i] * g; lpW[i] = 0; }
    stillCount = steadyCount = 0;
    memset(P, 0, sizeof P);
    const float d2r = 3.14159265f / 180;
    float sd[N] = {0.001f, 0.001f, 0.001f,            // position, m
                   0.01f, 0.01f, 0.01f,               // velocity, m/s
                   1*d2r, 1*d2r, 0.1f*d2r,            // roll, pitch, yaw error
                   0.1f, 0.1f, 0.1f,                  // accel bias, m/s^2
                   0.002f, 0.002f, 0.002f,            // gyro bias, rad/s
                   0.02f};                            // wheel scale
    for (int i = 0; i < N; i++) P[i][i] = sd[i] * sd[i];
  }

  // One IMU sample: a in m/s^2 (specific force), w in rad/s, dt in s
  void step(const float aRaw[3], const float wRaw[3], float dt) {
    if (aiOn) aiStill = ai.step(restA, restW);
    float a[3], w[3];
    for (int i = 0; i < 3; i++) { a[i] = aRaw[i] - ba[i]; w[i] = wRaw[i] - bg[i]; }

    // 1. Nominal state propagation
    float th[3] = {w[0]*dt, w[1]*dt, w[2]*dt};
    quatRotate(q, th);
    float R[3][3]; quatToR(q, R);
    for (int i = 0; i < 3; i++) {
      float an = R[i][0]*a[0] + R[i][1]*a[1] + R[i][2]*a[2] - (i == 2 ? g : 0);
      float v0 = v[i];
      v[i] += an * dt;
      p[i] += 0.5f * (v0 + v[i]) * dt;
    }

    // 2. Covariance propagation: P = F P F^T + Q, with F = I + A dt
    propagateCovariance(R, a, w, dt);

    // 3. Still detection
    gpsAge += dt; wheelAge += dt;
    fwdSum += (a[0] - g * 2 * (q[1]*q[3] - q[0]*q[2])) * dt;   // forward, gravity removed
    fwdTime += dt;
    detectStill(R, aRaw, w);
    trailAt = (trailAt + 1) & (KEEP - 1);
    for (int i = 0; i < 3; i++) { trail[trailAt][i] = p[i] - fixP[i]; trail[trailAt][3 + i] = v[i] - fixV[i]; }

    // 4. Measurement updates while still
    if (still) {
      // The more it shakes, the less one reading says about tilt and gyro bias
      float zaruVar = zaruStd * zaruStd, tiltVar = tiltStd * tiltStd;
      if (aiOn) { zaruVar += shakeTrust * shakeTrust * shakeW; tiltVar += shakeTrust * shakeTrust * shakeA; }
      memset(dx, 0, sizeof dx);
      float h[N];

      // ZUPT: 0 = v + dv
      for (int i = 0; i < 3; i++) {
        memset(h, 0, sizeof h); h[V0 + i] = 1;
        scalarUpdate(h, 0 - v[i], zuptStd * zuptStd);
      }

      // ZARU: wRaw = bg + dbg
      for (int i = 0; i < 3; i++) {
        memset(h, 0, sizeof h); h[BG + i] = 1;
        scalarUpdate(h, wRaw[i] - bg[i], zaruVar);
      }

      // Tilt: aRaw = gb + [gb]x dth + ba + dba,  gb = R^T (0,0,g)
      float gb[3] = {R[2][0]*g, R[2][1]*g, R[2][2]*g};
      float S[3][3] = {{0, -gb[2], gb[1]}, {gb[2], 0, -gb[0]}, {-gb[1], gb[0], 0}};
      for (int i = 0; i < 3; i++) {
        memset(h, 0, sizeof h);
        for (int j = 0; j < 3; j++) h[TH + j] = S[i][j];
        h[BA + i] = 1;
        scalarUpdate(h, aRaw[i] - (gb[i] + ba[i]), tiltVar);
      }

      inject();
    }
  }

  // One GPS fix: position (east, north, up) in m, speed east and north in m/s.
  // Returns false if the fix was ignored. The allowance grows with the filter's
  // own uncertainty, so after a long outage a distant fix is believed again.
  bool updateGps(const float pos[3], float ve, float vn) {
    // A motion sensor cannot tell a steady cruise from standing still. So if
    // the filter thinks it is still and GPS reports a believable speed, make
    // the filter unsure of its own speed instead of rejecting the GPS.
    float de = ve - v[0], dn = vn - v[1], dv2 = de*de + dn*dn;
    if (still && !wheelStopped() && ve*ve + vn*vn > gpsMoving * gpsMoving && dv2 < gpsNewSpeed * gpsNewSpeed) {
      P[V0][V0] += dv2; P[V0 + 1][V0 + 1] += dv2;
    }
    return useFix(pos, ve, vn, p, v, gpsPosStd, gpsAltStd, gpsVelStd);
  }

  // The same for a fix that is `age` seconds old, with an error the caller judged
  // (posStd and velStd). It is compared with where the filter was at that moment.
  bool updateGps(const float pos[3], float ve, float vn, float age, float posStd, float velStd) {
    float pOld[3], vOld[3]; past(age, pOld, vOld);
    float de = ve - vOld[0], dn = vn - vOld[1], dv2 = de*de + dn*dn;
    if (still && !wheelStopped() && ve*ve + vn*vn > gpsMoving * gpsMoving && dv2 < gpsNewSpeed * gpsNewSpeed && velStd < 0.3f) {
      P[V0][V0] += dv2; P[V0 + 1][V0 + 1] += dv2;
    }
    return useFix(pos, ve, vn, pOld, vOld, posStd, 2 * posStd, velStd);
  }

  // The GPS is judged good but the filter keeps refusing it, so the filter must be
  // the one that is wrong: make it unsure enough to believe this fix
  void doubtSelf(const float pos[3], float ve, float vn, float age) {
    float pOld[3], vOld[3]; past(age, pOld, vOld);
    float gap[2] = {pos[0] - pOld[0], pos[1] - pOld[1]}, dv[2] = {ve - vOld[0], vn - vOld[1]};
    for (int i = 0; i < 2; i++) { P[P0 + i][P0 + i] += gap[i] * gap[i]; P[V0 + i][V0 + i] += dv[i] * dv[i]; }
    P[TH + 2][TH + 2] += 0.03f;                       // heading, about 10 degrees
  }

  // Position and speed `age` seconds ago (up to 1.27 s), as known now: later
  // corrections are included
  void past(float age, float pOld[3], float vOld[3]) const {
    int back = (int)(age * 100 + 0.5f);
    if (back < 0) back = 0;
    if (back > KEEP - 1) back = KEEP - 1;
    const float* h = trail[(trailAt - back) & (KEEP - 1)];
    for (int i = 0; i < 3; i++) { pOld[i] = h[i] + fixP[i]; vOld[i] = h[3 + i] + fixV[i]; }
  }

  // Position `ahead` seconds after the last sample, for reading between samples
  void positionAt(float ahead, float out[3]) const { for (int i = 0; i < 3; i++) out[i] = p[i] + v[i] * ahead; }

  // How unsure the filter is, one standard deviation, per axis
  float posStd() const { return sqrtf(0.5f * (P[P0][P0] + P[P0 + 1][P0 + 1])); }
  float velStd() const { return sqrtf(0.5f * (P[V0][V0] + P[V0 + 1][V0 + 1])); }
  bool  speedKnown() const { return still || wheelAge < 1; }

 private:
  bool useFix(const float pos[3], float ve, float vn, const float p[3], const float v[3],
              float posStd, float altStd, float velStd) {
    if (tooFar(P0, pos[0], pos[1], p, posStd, gpsPosGate) ||
        tooFar(V0, ve, vn, v, velStd, gpsVelGate)) { gpsBad++; return false; }
    gpsBad = 0;
    gpsAge = 0;
    gpsSpeed = sqrtf(ve*ve + vn*vn);
    float vel[2] = {ve, vn}, h[N];
    memset(dx, 0, sizeof dx);
    for (int i = 0; i < 2; i++) {
      memset(h, 0, sizeof h); h[V0 + i] = 1;
      scalarUpdate(h, vel[i] - v[i], velStd * velStd);
    }
    for (int i = 0; i < 3; i++) {
      float s = i < 2 ? posStd : altStd;
      memset(h, 0, sizeof h); h[P0 + i] = 1;
      scalarUpdate(h, pos[i] - p[i], s * s);
    }
    inject();
    return true;
  }

 public:
  // Forward speed from the wheel sensor, m/s. It is an average over the time
  // between pulses, so it is `delay` seconds old; the measured acceleration
  // brings it up to date. Returns false if it was ignored (a jammed or
  // spinning wheel).
  bool updateWheel(float raw, float delay) {
    float speed = raw + (fwdTime > 0 ? fwdSum / fwdTime * delay : 0);
    fwdSum = fwdTime = 0;
    float R[3][3], vb[3], h[N]; quatToR(q, R);
    for (int i = 0; i < 3; i++) vb[i] = R[0][i]*v[0] + R[1][i]*v[1] + R[2][i]*v[2];
    float e = speed - (1 + ws) * vb[0];
    // As with GPS: a gentle start can go unnoticed, so doubt "still" first.
    // A sudden jump would have been felt, so that is a spinning wheel.
    if (still && fabsf(raw) > 0.1f && fabsf(e) < wheelJump) {
      P[V0][V0] += e*e; P[V0 + 1][V0 + 1] += e*e;
    }
    bodySpeedRow(R, vb, 0, 1 + ws, h);
    h[WS] = vb[0];
    bool ok = e*e < wheelGate*wheelGate * (variance(h) + wheelStd*wheelStd);
    memset(dx, 0, sizeof dx);
    if (ok) {
      scalarUpdate(h, e, wheelStd * wheelStd);
      wheelSpeed = raw; wheelAge = 0; wheelBad = 0;
    } else wheelBad++;
    for (int i = 1; i < 3; i++) {            // no sliding, no jumping
      bodySpeedRow(R, vb, i, 1, h);
      scalarUpdate(h, 0 - vb[i], slideStd * slideStd);
    }
    inject();
    return ok;
  }

  // Height from the barometer, m above the start
  void updateHeight(float z) {
    float h[N] = {0}; h[P0 + 2] = 1;
    memset(dx, 0, sizeof dx);
    scalarUpdate(h, z - p[2], baroStd * baroStd);
    inject();
  }

 private:
  bool  aiStill = false;
  float restA[3] = {0, 0, 0}, restW[3] = {0, 0, 0};   // last reading minus what was expected
  float lastSpeed = 0;                                // last measured speed, m/s
  float shakeA = 0, shakeW = 0;                       // how hard it shakes, squared
  static const int KEEP = 128;                        // 1.28 s at 100 Hz
  float trail[KEEP][6] = {};                          // recent position and speed, without the corrections
  float fixP[3] = {0, 0, 0}, fixV[3] = {0, 0, 0};     // all corrections added up
  int   trailAt = 0;
  float fwdSum = 0, fwdTime = 0;   // forward acceleration since the last wheel speed

  bool wheelStopped() const { return wheelAge < 1 && fabsf(wheelSpeed) < 0.1f; }

  // h for body speed i:  scale * (R^T v)_i,  with R_true = R (I + [dth]x)
  void bodySpeedRow(const float R[3][3], const float vb[3], int i, float scale, float h[N]) const {
    float S[3][3] = {{0, -vb[2], vb[1]}, {vb[2], 0, -vb[0]}, {-vb[1], vb[0], 0}};
    memset(h, 0, N * sizeof h[0]);
    for (int j = 0; j < 3; j++) { h[V0 + j] = scale * R[j][i]; h[TH + j] = scale * S[i][j]; }
  }

  float variance(const float h[N]) const {   // h P h^T
    float s = 0;
    for (int i = 0; i < N; i++) if (h[i] != 0)
      for (int j = 0; j < N; j++) s += h[i] * P[i][j] * h[j];
    return s;
  }

  // Is a horizontal measurement (e, n) more than `gate` sigmas from state s?
  bool tooFar(int at, float e, float n, const float s[3], float std, float gate) const {
    float de = e - s[0], dn = n - s[1];
    float d2 = de*de / (P[at][at] + std*std) + dn*dn / (P[at+1][at+1] + std*std);
    return gate > 0 && d2 > gate * gate;
  }

  static float len3(const float x[3]) { return sqrtf(x[0]*x[0] + x[1]*x[1] + x[2]*x[2]); }

  // w has the gyro bias already removed
  void detectStill(const float R[3][3], const float aRaw[3], const float w[3]) {
    float now[3], smooth[3], jitter[3];
    for (int i = 0; i < 3; i++) {
      lpA[i] += 0.05f * (aRaw[i] - lpA[i]);
      lpW[i] += 0.05f * (w[i] - lpW[i]);
      float expected = R[2][i] * g + ba[i];
      now[i]    = aRaw[i] - expected;
      smooth[i] = lpA[i] - expected;
      jitter[i] = aRaw[i] - lpA[i];
    }
    if (aiOn) {
      memcpy(restA, now, sizeof restA); memcpy(restW, w, sizeof restW);
      float sway[3] = {w[0] - lpW[0], w[1] - lpW[1], w[2] - lpW[2]};
      shakeA += 0.02f * (len3(jitter) * len3(jitter) - shakeA);
      shakeW += 0.02f * (len3(sway) * len3(sway) - shakeW);
    }
    bool noTurn = len3(lpW) < stillGyro && len3(w) < 3 * stillGyro;
    bool fast = noTurn && len3(smooth) < stillAcc && len3(now) < 3 * stillAcc;
    bool slow = noTurn && fabsf(len3(lpA) - g) < steadyAcc && len3(jitter) < jitterAcc;
    stillCount  = fast ? (stillCount  < 1000 ? stillCount + 1  : 1000) : 0;
    steadyCount = slow ? (steadyCount < 1000 ? steadyCount + 1 : 1000) : 0;
    // A steady cruise feels like standing still. Don't believe "still" while a
    // fresh wheel or GPS speed, or the filter's own if it is sure, says moving
    float speed = sqrtf(v[0]*v[0] + v[1]*v[1]);
    float speedStd = sqrtf(P[V0][V0] > P[V0+1][V0+1] ? P[V0][V0] : P[V0+1][V0+1]);
    bool moving = wheelAge < 1    ? fabsf(wheelSpeed) > 0.1f
                : gpsAge   < 1.5f ? gpsSpeed > gpsMoving
                                  : speed > gpsMoving && speed > (aiOn ? 1 : 2) * speedStd;
    // On a long stretch without any speed sensor the filter becomes unsure and may
    // take a steady cruise for a stop. A real stop would have slowed it down first
    if (keepCruise) {
      if (wheelAge < 1) lastSpeed = fabsf(wheelSpeed); else if (gpsAge < 1.5f) lastSpeed = gpsSpeed;
      else if (speed > gpsMoving && lastSpeed > 1 && speed > 0.35f * lastSpeed) moving = true;
    }
    if (moving) stillCount = steadyCount = 0;
    still = stillCount >= stillNeed || steadyCount >= steadyNeed || (aiOn && aiStill && !moving);
  }

  // F = I + A dt, A has these non-zero blocks:
  //   dp'  = dv
  //   dv'  = -R [a]x dth - R dba
  //   dth' = -[w]x dth   - dbg
  // F is mostly zeros, so each product below touches only those blocks. That
  // replaces two full 16x16x16 products (8192 multiplies) with about 850.
  void propagateCovariance(const float R[3][3], const float a[3], const float w[3], float dt) {
    static float T[N][N];
    float Sa[3][3] = {{0, -a[2], a[1]}, {a[2], 0, -a[0]}, {-a[1], a[0], 0}};
    float Sw[3][3] = {{0, -w[2], w[1]}, {w[2], 0, -w[0]}, {-w[1], w[0], 0}};
    float VT[3][3], VB[3][3], TT[3][3];   // F blocks: dv<-dth, dv<-dba, dth<-dth
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) {
        VT[i][j] = -(R[i][0]*Sa[0][j] + R[i][1]*Sa[1][j] + R[i][2]*Sa[2][j]) * dt;
        VB[i][j] = -R[i][j] * dt;
        TT[i][j] = (i == j ? 1.0f : 0.0f) - Sw[i][j] * dt;
      }

    // T = F P (the bias rows of F are identity, so those rows are copied)
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < N; j++) {
        T[P0 + i][j] = P[P0 + i][j] + dt * P[V0 + i][j];
        T[V0 + i][j] = P[V0 + i][j]
                     + VT[i][0]*P[TH][j] + VT[i][1]*P[TH + 1][j] + VT[i][2]*P[TH + 2][j]
                     + VB[i][0]*P[BA][j] + VB[i][1]*P[BA + 1][j] + VB[i][2]*P[BA + 2][j];
        T[TH + i][j] = TT[i][0]*P[TH][j] + TT[i][1]*P[TH + 1][j] + TT[i][2]*P[TH + 2][j]
                     - dt * P[BG + i][j];
      }
    memcpy(T[BA], P[BA], (N - BA) * sizeof T[0]);

    // P = T F^T, upper triangle only, mirrored so P stays exactly symmetric
    for (int i = 0; i < N; i++) {
      const float* t = T[i];
      for (int j = i; j < N; j++) {
        float s;
        if (j < V0)      s = t[j] + dt * t[j + 3];
        else if (j < TH) {
          int k = j - V0;
          s = t[j] + VT[k][0]*t[TH] + VT[k][1]*t[TH + 1] + VT[k][2]*t[TH + 2]
                   + VB[k][0]*t[BA] + VB[k][1]*t[BA + 1] + VB[k][2]*t[BA + 2];
        } else if (j < BA) {
          int k = j - TH;
          s = TT[k][0]*t[TH] + TT[k][1]*t[TH + 1] + TT[k][2]*t[TH + 2] - dt * t[BG + k];
        } else           s = t[j];
        P[i][j] = P[j][i] = s;
      }
    }

    // + Q (accel noise is the same in every direction, so R Qa R^T = Qa)
    for (int i = 0; i < 3; i++) {
      P[V0 + i][V0 + i] += accNoise * accNoise * dt;
      P[TH + i][TH + i] += gyroNoise * gyroNoise * dt;
      P[BA + i][BA + i] += accWalk * accWalk * dt;
      P[BG + i][BG + i] += gyroWalk * gyroWalk * dt;
    }
    P[WS][WS] += 1e-10f * dt;                // tyre size barely changes
  }

  // One scalar measurement y = h * dx + noise(r). Applied one at a time,
  // so no matrix inverse is needed.
  void scalarUpdate(const float h[N], float y, float r) {
    float Ph[N] = {0};
    float S = r, innov = y;
    for (int j = 0; j < N; j++) {
      if (h[j] == 0) continue;            // most of h is zero
      for (int i = 0; i < N; i++) Ph[i] += P[j][i] * h[j];
      innov -= h[j] * dx[j];
    }
    for (int j = 0; j < N; j++) if (h[j] != 0) S += h[j] * Ph[j];
    float invS = 1.0f / S;                // one divide, not one per element
    for (int i = 0; i < N; i++) {
      float K = Ph[i] * invS;
      dx[i] += K * innov;
      for (int j = i; j < N; j++) P[j][i] = P[i][j] -= K * Ph[j];
    }
  }

  // Move the estimated errors into the nominal state, then reset them to zero
  void inject() {
    for (int i = 0; i < 3; i++) {
      p[i]  += dx[P0 + i]; fixP[i] += dx[P0 + i];
      v[i]  += dx[V0 + i]; fixV[i] += dx[V0 + i];
      ba[i] += dx[BA + i];
      bg[i] += dx[BG + i];
    }
    ws += dx[WS];
    float th[3] = {dx[TH], dx[TH + 1], dx[TH + 2]};
    quatRotate(q, th);
  }
};

}  // namespace ins
