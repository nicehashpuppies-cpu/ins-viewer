// sketch.ino - Virtual INS for the Wokwi simulator (ESP32 + MPU-6050)
// Same wiring as the real build: 3V3->VCC, GND->GND, D21->SDA, D22->SCL
//
// What it does:
//  1. Calibrates for 2 s (assumes the sensor is still)
//  2. Then runs a 100 Hz inertial navigation loop on the ESP32:
//     gyro -> orientation (quaternion), accel -> earth frame -> minus gravity
//     -> velocity -> position
//  3. Prints orientation and position 10 times a second
//
// Try it: start the simulation, wait for "Navigating", then click the
// MPU-6050 and move its sliders. The simulated sensor is perfect, so YOU
// add the errors: e.g. accelX = 0.01 g acts like a sensor bias -> watch x drift.

#include <Wire.h>
#include <math.h>

const uint8_t MPU = 0x68;
const float G0 = 9.80665f;
const float ACC_SCALE = G0 / 16384.0f;               // counts -> m/s^2 (+/-2 g)
const float GYR_SCALE = (PI / 180.0f) / 131.0f;      // counts -> rad/s (+/-250 deg/s)

float q[4] = {1, 0, 0, 0};       // orientation quaternion (w, x, y, z), body -> earth
float vel[3] = {0, 0, 0};        // m/s, earth frame (z up)
float pos[3] = {0, 0, 0};        // m,   earth frame
float gyroBias[3] = {0, 0, 0};
float gravity = G0;

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void readIMU(float a[3], float w[3]) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, (uint8_t)14);
  int16_t v[7];
  for (int i = 0; i < 7; i++) v[i] = (Wire.read() << 8) | Wire.read();
  for (int i = 0; i < 3; i++) {
    a[i] = v[i] * ACC_SCALE;
    w[i] = v[i + 4] * GYR_SCALE;
  }
}

void quatMul(const float a[4], const float b[4], float out[4]) {
  out[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
  out[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
  out[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
  out[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
}

// Rotate a body-frame vector into the earth frame
void bodyToEarth(const float v[3], float out[3]) {
  float w = q[0], x = q[1], y = q[2], z = q[3];
  out[0] = (1 - 2*(y*y + z*z))*v[0] + 2*(x*y - w*z)*v[1] + 2*(x*z + w*y)*v[2];
  out[1] = 2*(x*y + w*z)*v[0] + (1 - 2*(x*x + z*z))*v[1] + 2*(y*z - w*x)*v[2];
  out[2] = 2*(x*z - w*y)*v[0] + 2*(y*z + w*x)*v[1] + (1 - 2*(x*x + y*y))*v[2];
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  writeReg(0x6B, 0x00);   // wake up
  writeReg(0x1A, 0x03);   // low-pass filter
  writeReg(0x1B, 0x00);   // gyro +/-250 deg/s
  writeReg(0x1C, 0x00);   // accel +/-2 g
  delay(100);

  // ---- Calibration: 2 s still ----
  Serial.println("Calibrating - keep still (2 s)...");
  float sa[3] = {0}, sw[3] = {0}, a[3], w[3];
  const int N = 200;
  for (int n = 0; n < N; n++) {
    readIMU(a, w);
    for (int i = 0; i < 3; i++) { sa[i] += a[i]; sw[i] += w[i]; }
    delay(10);
  }
  for (int i = 0; i < 3; i++) { sa[i] /= N; gyroBias[i] = sw[i] / N; }
  gravity = sqrtf(sa[0]*sa[0] + sa[1]*sa[1] + sa[2]*sa[2]);

  // Starting tilt from gravity (heading assumed 0)
  float roll = atan2f(sa[1], sa[2]);
  float pitch = atan2f(-sa[0], sqrtf(sa[1]*sa[1] + sa[2]*sa[2]));
  float cr = cosf(roll/2), sr = sinf(roll/2), cp = cosf(pitch/2), sp = sinf(pitch/2);
  q[0] = cr*cp; q[1] = sr*cp; q[2] = cr*sp; q[3] = -sr*sp;

  Serial.printf("Gravity %.3f m/s^2, start roll %.1f deg, pitch %.1f deg\n",
                gravity, roll * 180 / PI, pitch * 180 / PI);
  Serial.println("Navigating! Click the MPU-6050 and change its values.");
}

void loop() {
  static uint32_t last = micros();
  static uint32_t next = micros();
  static uint32_t count = 0;
  static float t = 0;

  if ((int32_t)(micros() - next) < 0) return;    // 100 Hz
  next += 10000;
  uint32_t now = micros();
  float dt = (now - last) * 1e-6f;
  last = now;
  t += dt;

  float a[3], w[3];
  readIMU(a, w);

  // 1. Orientation update from gyro
  float dth[3], angle = 0;
  for (int i = 0; i < 3; i++) { dth[i] = (w[i] - gyroBias[i]) * dt; angle += dth[i]*dth[i]; }
  angle = sqrtf(angle);
  if (angle > 1e-9f) {
    float s = sinf(angle / 2) / angle;
    float dq[4] = {cosf(angle / 2), s*dth[0], s*dth[1], s*dth[2]};
    float nq[4];
    quatMul(q, dq, nq);
    float m = sqrtf(nq[0]*nq[0] + nq[1]*nq[1] + nq[2]*nq[2] + nq[3]*nq[3]);
    for (int i = 0; i < 4; i++) q[i] = nq[i] / m;
  }

  // 2. Acceleration into earth frame, remove gravity
  float an[3];
  bodyToEarth(a, an);
  an[2] -= gravity;

  // 3. Integrate twice
  for (int i = 0; i < 3; i++) {
    float v0 = vel[i];
    vel[i] += an[i] * dt;
    pos[i] += 0.5f * (v0 + vel[i]) * dt;
  }

  // 4. Print 10 times a second
  if (++count % 10 == 0) {
    float W = q[0], X = q[1], Y = q[2], Z = q[3];
    float roll = atan2f(2*(W*X + Y*Z), 1 - 2*(X*X + Y*Y)) * 180 / PI;
    float sp = 2*(W*Y - Z*X); sp = sp > 1 ? 1 : (sp < -1 ? -1 : sp);
    float pitch = asinf(sp) * 180 / PI;
    float yaw = atan2f(2*(W*Z + X*Y), 1 - 2*(Y*Y + Z*Z)) * 180 / PI;
    Serial.printf("t=%5.1fs  roll=%6.1f pitch=%6.1f yaw=%6.1f deg  |  x=%8.2f y=%8.2f z=%8.2f m\n",
                  t, roll, pitch, yaw, pos[0], pos[1], pos[2]);
  }
}
