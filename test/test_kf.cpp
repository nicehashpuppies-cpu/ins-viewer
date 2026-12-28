// Desktop test for ins_kf.h: simulate a noise-free MPU-6050 like Wokwi's,
// inject the errors a user would set with the sliders, and compare the
// plain INS with the Kalman-filtered one.
#include <cstdio>
#include <cmath>
#include "../ins_kf.h"

using namespace ins;
const float G0 = 9.80665f, D2R = 3.14159265f / 180, ACC_LSB = G0 / 16384, GYR_LSB = D2R / 131;
float quant(float v, float lsb) { return roundf(v / lsb) * lsb; }

struct Case {
  const char* name;
  // fills true body rate w (rad/s), true earth accel ae (m/s^2), sensor bias,
  // and an optional fake specific force override (Wokwi-style slider tilt)
  void (*f)(float t, float w[3], float ae[3], float ba[3], float bg[3], float fake[3], bool& useFake);
};

void still(float, float w[3], float ae[3], float ba[3], float bg[3], float*, bool&) {
  for (int i = 0; i < 3; i++) w[i] = ae[i] = ba[i] = bg[i] = 0;
}

void accBias(float t, float w[3], float ae[3], float ba[3], float bg[3], float* fk, bool& u) {
  still(t, w, ae, ba, bg, fk, u); if (t > 5) ba[0] = 0.01f * G0;
}
void gyroBias(float t, float w[3], float ae[3], float ba[3], float bg[3], float* fk, bool& u) {
  still(t, w, ae, ba, bg, fk, u); if (t > 5) bg[2] = 0.5f * D2R;
}
void push(float t, float w[3], float ae[3], float ba[3], float bg[3], float* fk, bool& u) {
  still(t, w, ae, ba, bg, fk, u);
  if (t > 5 && t <= 6) ae[0] = 0.1f * G0;
  else if (t > 6 && t <= 7) ae[0] = -0.1f * G0;
}
void roll90(float t, float w[3], float ae[3], float ba[3], float bg[3], float* fk, bool& u) {
  still(t, w, ae, ba, bg, fk, u); if (t > 5 && t <= 8) w[0] = 30 * D2R;
}
void both(float t, float w[3], float ae[3], float ba[3], float bg[3], float* fk, bool& u) {
  still(t, w, ae, ba, bg, fk, u);
  if (t > 5) { ba[0] = 0.01f * G0; ba[1] = -0.005f * G0; bg[2] = 0.5f * D2R; bg[0] = 0.3f * D2R; }
}
void sliderTilt(float t, float w[3], float ae[3], float ba[3], float bg[3], float* fk, bool& u) {
  still(t, w, ae, ba, bg, fk, u);
  if (t > 5) { u = true; fk[0] = -0.5f * G0; fk[1] = 0; fk[2] = 0.866f * G0; }  // accel says 30 deg pitch, gyro says nothing
}

void run(const Case& c, float T) {
  float qt[4] = {1, 0, 0, 0}, vt[3] = {0}, pt[3] = {0};
  FreeINS fr; Filter kf;
  const float dt = 0.01f;
  float sa[3] = {0}, sw[3] = {0};
  int stillSteps = 0, steps = 0;
  for (int n = 0; n < (int)(T / dt); n++) {
    float t = n * dt, w[3], ae[3], ba[3], bg[3], fk[3]; bool useFake = false;
    c.f(t, w, ae, ba, bg, fk, useFake);
    // truth
    float th[3] = {w[0]*dt, w[1]*dt, w[2]*dt}; quatRotate(qt, th);
    for (int i = 0; i < 3; i++) { float v0 = vt[i]; vt[i] += ae[i]*dt; pt[i] += 0.5f*(v0+vt[i])*dt; }
    // sensor
    float R[3][3]; quatToR(qt, R);
    float fe[3] = {ae[0], ae[1], ae[2] + G0}, a[3], gy[3];
    for (int i = 0; i < 3; i++) {
      float f = useFake ? fk[i] : R[0][i]*fe[0] + R[1][i]*fe[1] + R[2][i]*fe[2];
      a[i] = quant(f + ba[i], ACC_LSB);
      gy[i] = quant(w[i] + bg[i], GYR_LSB);
    }
    if (t < 2) { for (int i = 0; i < 3; i++) { sa[i] += a[i]; sw[i] += gy[i]; } continue; }
    if (n == (int)(2 / dt)) {
      int N0 = (int)(2 / dt);
      float g = sqrtf(sa[0]*sa[0] + sa[1]*sa[1] + sa[2]*sa[2]) / N0;
      float gb[3] = {sw[0]/N0, sw[1]/N0, sw[2]/N0};
      float r = atan2f(sa[1], sa[2]), p = atan2f(-sa[0], sqrtf(sa[1]*sa[1] + sa[2]*sa[2]));
      kf.init(r, p, gb, g);
      quatFromRollPitch(r, p, fr.q); fr.g = g; for (int i = 0; i < 3; i++) fr.bg[i] = gb[i];
    }
    fr.step(a, gy, dt); kf.step(a, gy, dt);
    steps++; stillSteps += kf.still;
  }
  float r1, p1, y1, r2, p2, y2, rt, ptc, yt;
  quatToEuler(fr.q, r1, p1, y1); quatToEuler(kf.q, r2, p2, y2); quatToEuler(qt, rt, ptc, yt);
  printf("\n== %s (%.0f s)\n", c.name, T);
  printf("  truth    roll %7.2f pitch %7.2f yaw %7.2f   pos %8.3f %8.3f %8.3f\n", rt/D2R, ptc/D2R, yt/D2R, pt[0], pt[1], pt[2]);
  printf("  free INS roll %7.2f pitch %7.2f yaw %7.2f   pos %8.3f %8.3f %8.3f\n", r1/D2R, p1/D2R, y1/D2R, fr.p[0], fr.p[1], fr.p[2]);
  printf("  KF       roll %7.2f pitch %7.2f yaw %7.2f   pos %8.3f %8.3f %8.3f\n", r2/D2R, p2/D2R, y2/D2R, kf.p[0], kf.p[1], kf.p[2]);
  printf("  KF bias  acc %7.4f %7.4f %7.4f m/s2   gyro %6.3f %6.3f %6.3f deg/s   still %.0f%%\n",
         kf.ba[0], kf.ba[1], kf.ba[2], kf.bg[0]/D2R, kf.bg[1]/D2R, kf.bg[2]/D2R, 100.0 * stillSteps / steps);
  bool finite = true; for (int i = 0; i < N; i++) for (int j = 0; j < N; j++) if (!std::isfinite(kf.P[i][j])) finite = false;
  float minDiag = 1; for (int i = 0; i < N; i++) if (kf.P[i][i] < minDiag) minDiag = kf.P[i][i];
  printf("  P finite %s, min diag %.2e\n", finite ? "yes" : "NO", minDiag);
}

int main() {
  Case cases[] = {
    {"Still, no errors", still},
    {"Accel X bias 0.01 g from t=5", accBias},
    {"Gyro Z bias 0.5 deg/s from t=5", gyroBias},
    {"Push: +0.1 g for 1 s, -0.1 g for 1 s (true move 0.98 m)", push},
    {"Roll 90 deg at 30 deg/s, then still", roll90},
    {"Several biases at once", both},
    {"Wokwi slider tilt: accel says 30 deg pitch, gyro 0", sliderTilt},
  };
  for (auto& c : cases) run(c, 65);
}
