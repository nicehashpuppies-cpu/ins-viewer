// sketch.ino - Virtual INS with a Kalman filter for the Wokwi simulator
// (ESP32 + MPU-6050 + NEO-6M GPS + wheel sensor + BMP180 barometer). Wiring:
//   MPU-6050: 3V3->VCC, GND->GND, D21->SDA, D22->SCL
//   BMP180:   3V3->VCC, GND->GND, D21->SDA, D22->SCL (shares the I2C bus)
//   GPS:      3V3->VCC, GND->GND, RX2 (16)->TX, TX2 (17)->RX, D34->PPS
//   Wheel:    3V3->VCC, GND->GND, D32->A, D33->B (and, simulation only, TX2->SIM)
//
// What it does:
//  1. Joins Wokwi's virtual WiFi and a public MQTT broker
//  2. Calibrates for 2 s (assumes the sensor is still)
//  3. Runs two navigators side by side at 100 Hz on the same IMU data:
//       - free INS: plain strapdown integration (drifts)
//       - KF: the same INS plus a 16-state error-state Kalman filter that
//         uses zero-velocity, zero-rate and gravity updates whenever the
//         sensor is still, learns the accel and gyro biases, and uses the
//         GPS (1 Hz), the wheel sensor and the barometer (5 Hz each)
//  4. 10 times a second: prints the KF solution to Serial and publishes both
//     solutions as JSON over MQTT for the live 3D viewer
//
// Try it: start the simulation, wait for "Navigating", then type a command in
// the box under the serial output and press Enter:
//    ax 0.01   add a 0.01 g accel error -> free INS x runs away, KF holds
//    gz 0.5    add a 0.5 deg/s gyro error -> free INS yaw drifts, KF learns it
//    push      a real 0.98 m move along x -> both navigators see it
//    drive     a real 23.5 m drive along x that cruises at 2 m/s
//    gps 0     ignore the GPS (gps 1 = use it again)
//    jam 18    jam the GPS, 18 dB over the noise -> "JAM"; jam 0 ends it
//    block 80  block 80% of the sky, as between tall buildings (100 = tunnel)
//    gpsai 0   turn off the neural network that judges the GPS (gpsai 1 = on)
//    spoof 100 fake GPS signal, 100 m off -> KF ignores it ("FAKE"); spoof 0 ends it
//    wheel 0   ignore the wheel sensor (wheel 1 = use it again); same for baro
//    noise 1   realistic sensor noise -> free INS drifts, KF holds
//    vib 0.1   strong vibration, 0.1 g -> KF never sees "still"; wheel and GPS
//              hold it (add wheel 0 and gps 0 to see it drift)
//    ai 1      shaking mode: a small neural network helps the KF see "still" while
//              it shakes. Try: vib 0.1, wheel 0, gps 0, then ai 1 (ai 0 = off)
//    clear     remove all added errors, noise and vibration, and turn shaking mode off
// (ax, ay, az are in g; gx, gy, gz are in deg/s. Wokwi's own sliders move in
// steps of 0.05 g and 1 deg/s, too coarse to act like a sensor bias.)
//
// "true" in the output is the real position along x, for checking the others.
//
// Files: sketch.ino, ins_kf.h (the navigator and filter), gps.h (reads the GPS
// text), wheel.h (pulses to speed), bmp180.h (pressure to height), imu_noise.h
// (sensor noise model), motion_ai.h and gps_ai.h (the two neural
// networks), gps-neo6m.chip.* and wheel.chip.* (the simulated GPS
// module and wheel sensor), libraries.txt

#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include "ins_kf.h"
#include "imu_noise.h"
#include "gps.h"
#include "gps_ai.h"
#include "wheel.h"
#include "bmp180.h"

// ---- MQTT settings: the viewer must use the same broker and topic ----
// Each run picks its own 5-digit code, so people running it at once do not mix
const char* MQTT_HOST  = "broker.hivemq.com";
const int   MQTT_PORT  = 1883;
char runCode[6];                 // typed into the viewer
char mqttTopic[40];              // maurice-ins-484083/<code>/state

WiFiClient net;
PubSubClient mqtt(net);

const uint8_t MPU = 0x68;
const float G0 = 9.80665f;
const float ACC_SCALE = G0 / 16384.0f;               // counts -> m/s^2  (+/-2 g)
const float GYR_SCALE = (PI / 180.0f) / 131.0f;      // counts -> rad/s  (+/-250 deg/s)
const float R2D = 180.0f / PI;

ins::FreeINS freeIns;
ins::Filter kf;

// ---- Test errors added to the sensor readings by serial command ----
float errA[3] = {0, 0, 0};       // m/s^2
float errW[3] = {0, 0, 0};       // rad/s
ImuNoise noise;                  // off until "noise 1" or "vib 0.1" is typed

// ---- Real moves along x: speed up at 0.1 g, cruise, brake ----
int   moveStep = -1, moveUp = 0, moveCruise = 0;   // in samples, -1 = not moving
float trueX = 0, trueV = 0;      // where the board really is, m and m/s

Gps gps;
bool gpsOn = true;
float spoof = 0;                 // m added to the position the GPS reports
float jam = 0, block = 0;        // simulated jammer, dB over the noise; sky blocked, %

// ---- GPS network: judges every GPS second, see gps_ai.h ----
GpsGuard guard;
bool gpsAi = true;
const int PPS = 34;              // pulses at the exact moment a GPS position is for
volatile uint32_t ppsUs = 0;
volatile bool ppsSeen = false;
uint32_t sampleUs = 0;           // when the last motion sample was taken

void IRAM_ATTR onPps() { ppsUs = micros(); ppsSeen = true; }

// ---- Wheel sensor: the interrupt counts pulses and notes when the last came ----
const int WHEEL_A = 32, WHEEL_B = 33;
volatile int32_t pulses = 0;
volatile uint32_t pulseUs = 0;
Wheel wheel;
bool wheelOn = true;

void IRAM_ATTR onWheelPulse() {
  pulses = pulses + (digitalRead(WHEEL_B) ? -1 : 1);
  pulseUs = micros();
}

const uint8_t BMP = 0x77;
Bmp180 bmp;
bool baroFound = false, baroOn = true;
float startPressure = 0;         // Pa
float weather = 0;               // slow pressure change under "noise", as m of height

void writeReg(uint8_t dev, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(dev);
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
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();            // two statements: C++ does not fix the
    uint8_t lo = Wire.read();            // order of two reads in one expression
    v[i] = (int16_t)((hi << 8) | lo);
  }
  for (int i = 0; i < 3; i++) {
    a[i] = v[i] * ACC_SCALE;
    w[i] = v[i + 4] * GYR_SCALE;
  }
}

// Read n bytes, highest first, as one number
int32_t readBmp(uint8_t reg, int n) {
  Wire.beginTransmission(BMP);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(BMP, (uint8_t)n);
  int32_t v = 0;
  while (n--) v = v << 8 | (uint8_t)Wire.read();
  return v;
}

void bmpStartTemperature() { writeReg(BMP, 0xF4, 0x2E); }                       // ready in 4.5 ms
void bmpStartPressure()    { writeReg(BMP, 0xF4, 0x34 | Bmp180::OSS << 6); }    // ready in 25.5 ms
void bmpReadTemperature()  { bmp.temperature(readBmp(0xF6, 2)); }
int32_t bmpReadPressure()  { return bmp.pressure(readBmp(0xF6, 3) >> (8 - Bmp180::OSS)); }

// Find the barometer and note the pressure at the start
void startBaro() {
  uint8_t cal[22];
  for (int i = 0; i < 22; i++) cal[i] = readBmp(0xAA + i, 1);
  baroFound = bmp.setCalibration(cal);
  if (!baroFound) { Serial.println("No barometer found, going on without it"); return; }
  for (int i = 0; i < 8; i++) {
    bmpStartTemperature(); delay(5);  bmpReadTemperature();
    bmpStartPressure();    delay(26); startPressure += bmpReadPressure() / 8.0f;
  }
  bmpStartTemperature();
}

// Called every 0.1 s. Never waits: one call takes the temperature and starts
// the pressure reading, the next takes the pressure and gives the filter a height
void readBaro() {
  static bool pressureNext = false;
  if (!baroFound) return;
  if (!pressureNext) {
    bmpReadTemperature();
    bmpStartPressure();
  } else {
    float z = Bmp180::height(bmpReadPressure(), startPressure);
    bmpStartTemperature();
    if (noise.level > 0) {                 // 0.03 hPa = 0.25 m, plus the weather
      weather += 0.01f * noise.level * noise.gauss();
      z += weather + 0.25f * noise.level * noise.gauss();
    }
    if (baroOn) kf.updateHeight(z);
  }
  pressureNext = !pressureNext;
}

void readWheel() {
  noInterrupts();
  int32_t n = pulses;
  uint32_t at = pulseUs;
  interrupts();
  float speed;
  if (wheel.read(n, at, micros(), speed) && wheelOn) kf.updateWheel(speed, wheel.delay);
}

void runCommand(const char* s) {
  char kind, axis;
  float val;
  if (!strcmp(s, "clear")) {
    for (int i = 0; i < 3; i++) errA[i] = errW[i] = 0;
    noise.clear();
    gpsOn = wheelOn = baroOn = true;
    spoof = jam = block = weather = 0;
    gpsAi = true;
    kf.useAi(false);
    Serial.println("Added errors removed");
  } else if (!strcmp(s, "push")) {
    moveStep = 0; moveUp = 100; moveCruise = 0;
    Serial.println("Pushing: +0.1 g for 1 s, then -0.1 g for 1 s");
  } else if (!strcmp(s, "drive")) {
    moveStep = 0; moveUp = 200; moveCruise = 1000;
    Serial.println("Driving: speed up for 2 s, cruise 10 s, brake 2 s");
  } else if (sscanf(s, "gps %f", &val) == 1) {
    gpsOn = val > 0;
    Serial.println(gpsOn ? "GPS in use" : "GPS ignored");
  } else if (sscanf(s, "wheel %f", &val) == 1) {
    wheelOn = val > 0;
    Serial.println(wheelOn ? "Wheel sensor in use" : "Wheel sensor ignored");
  } else if (sscanf(s, "baro %f", &val) == 1) {
    baroOn = val > 0;
    Serial.println(baroOn ? "Barometer in use" : "Barometer ignored");
  } else if (sscanf(s, "gpsai %f", &val) == 1) {
    gpsAi = val > 0;
    if (!gpsAi) kf.keepCruise = false;
    guard = GpsGuard();
    Serial.println(gpsAi ? "GPS network on" : "GPS network off");
  } else if (sscanf(s, "jam %f", &val) == 1) {
    jam = constrain(val, 0.0f, 40.0f);
    Serial.printf("GPS jammer: %.0f dB over the noise\n", jam);
  } else if (sscanf(s, "block %f", &val) == 1) {
    block = constrain(val, 0.0f, 100.0f);
    Serial.printf("Sky blocked: %.0f%%\n", block);
  } else if (sscanf(s, "ai %f", &val) == 1) {
    kf.useAi(val > 0);
    Serial.println(kf.aiOn ? "AI shaking mode on" : "AI off");
  } else if (sscanf(s, "spoof %f", &val) == 1) {
    spoof = val;
    Serial.printf("GPS position faked by %.0f m\n", spoof);
  } else if (sscanf(s, "noise %f", &val) == 1) {
    noise.level = constrain(val, 0.0f, 10.0f);
    Serial.printf("Sensor noise: %.1f x realistic\n", noise.level);
  } else if (sscanf(s, "vib %f", &val) == 1) {
    noise.vib = constrain(val, 0.0f, 1.0f) * G0;
    Serial.printf("Vibration: %.3f g\n", noise.vib / G0);
  } else if (sscanf(s, "%c%c %f", &kind, &axis, &val) == 3 &&
             (kind == 'a' || kind == 'g') && axis >= 'x' && axis <= 'z') {
    if (kind == 'a') errA[axis - 'x'] = val * G0;
    else             errW[axis - 'x'] = val / R2D;
    Serial.printf("Added error on %c%c: %.3f %s\n", kind, axis, val, kind == 'a' ? "g" : "deg/s");
  } else {
    Serial.println("Commands: ax 0.01 | gz 0.5 | push | drive | noise 1 | vib 0.1 | gps 0 | wheel 0 | baro 0 | spoof 100 | jam 18 | block 80 | gpsai 0 | ai 1 | clear");
  }
}

// Collect typed characters without waiting; run the command at end of line
void readCommands() {
  static char buf[24];
  static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      buf[len] = 0;
      if (len) runCommand(buf);
      len = 0;
    } else if (len < sizeof buf - 1) buf[len++] = tolower(c);
  }
}

// Acceleration of the current real move, m/s^2
float moveAccel() {
  if (moveStep < 0) return 0;
  int s = moveStep++;
  if (s < moveUp) return 0.1f * G0;
  if (s < moveUp + moveCruise) return 0;
  if (s < 2 * moveUp + moveCruise) return -0.1f * G0;
  moveStep = -1;
  return 0;
}

// Let the network judge this GPS second, and say so when something changes
void judgeGps() {
  bool wasJam = guard.jammed, wasFake = guard.faked;
  noInterrupts();
  uint32_t at = ppsUs;
  interrupts();
  float age = ppsSeen ? (int32_t)(sampleUs - at) * 1e-6f : 0.45f;   // no PPS wire: a typical delay
  if (age < 0 || age > 1.2f) age = 0.45f;
  guard.step(gps, kf, age);
  if (guard.jammed != wasJam)
    Serial.println(guard.jammed ? ">>> ALERT: GPS JAMMING DETECTED. Trusting the GPS less" : ">>> GPS jamming has ended");
  if (guard.faked != wasFake)
    Serial.println(guard.faked ? ">>> ALERT: FAKE GPS SIGNAL DETECTED. Ignoring the GPS" : ">>> GPS signal looks real again");
}

// One word for the state of the GPS
const char* gpsWord() {
  if (!gpsOn) return "off ";
  if (gpsAi && guard.faked)  return "FAKE";
  if (gpsAi && guard.jammed) return "JAM ";
  return kf.gpsBad ? "BAD " : kf.gpsAge < 1.5f ? "ok  " : "none";
}

// Read whatever the GPS has sent, and give each new fix to the filter
void readGps() {
  while (Serial2.available()) {
    bool fix = gps.feed(Serial2.read());
    if (gps.report) {                        // all news of this second is in
      gps.report = false;
      if (gpsOn && gpsAi) judgeGps();
    }
    if (!fix || !gpsOn) continue;
    if (!gps.haveOrigin()) {
      if (!gps.settled()) continue;
      gps.setOrigin(kf.p);
    }
    if (gpsAi) continue;                     // judgeGps() uses it once the rest has arrived
    float p[3];
    gps.toLocal(p);
    kf.updateGps(p, gps.ve, gps.vn);
  }
}

void connectWiFi() {
  Serial.print("Connecting to WiFi");
  WiFi.begin("Wokwi-GUEST", "", 6);      // Wokwi's virtual access point, no password
  while (WiFi.status() != WL_CONNECTED) { delay(100); Serial.print("."); }
  Serial.println(" connected");
}

// Try to (re)connect to MQTT at most every 2 s, so the nav loop never waits long
void keepMqtt() {
  static uint32_t lastTry = 0;
  if (mqtt.connected()) { mqtt.loop(); return; }
  if (millis() - lastTry < 2000) return;
  lastTry = millis();
  char id[24];
  snprintf(id, sizeof id, "ins-esp32-%04lx", (unsigned long)(esp_random() & 0xffff));
  if (mqtt.connect(id)) Serial.printf("MQTT connected, publishing to %s\n", mqttTopic);
  else Serial.printf("MQTT connect failed (state %d), retrying\n", mqtt.state());
}

void setup() {
  Serial.setTxBufferSize(1024);   // room for whole lines, so printing never blocks
  Serial.begin(115200);
  Serial2.setRxBufferSize(1024);             // a GPS second is about 450 bytes
  Serial2.begin(9600, SERIAL_8N1, 16, 17);   // GPS
  // Ask a real u-blox module for its MON-HW message (gain, noise) once a second
  const uint8_t ask[] = {0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0x0A, 0x09, 0x01, 0x1E, 0x70, '\n'};
  Serial2.write(ask, sizeof ask);
  pinMode(PPS, INPUT);
  attachInterrupt(digitalPinToInterrupt(PPS), onPps, RISING);
  Wire.begin(21, 22);
  Wire.setClock(400000);          // fast I2C, the MPU-6050's maximum
  writeReg(MPU, 0x6B, 0x00);   // wake up
  writeReg(MPU, 0x1A, 0x03);   // low-pass filter
  writeReg(MPU, 0x1B, 0x00);   // gyro +/-250 deg/s
  writeReg(MPU, 0x1C, 0x00);   // accel +/-2 g
  delay(100);
  startBaro();
  pinMode(WHEEL_A, INPUT_PULLUP);
  pinMode(WHEEL_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(WHEEL_A), onWheelPulse, RISING);

  connectWiFi();
  snprintf(runCode, sizeof runCode, "%05lu", (unsigned long)(esp_random() % 100000));
  snprintf(mqttTopic, sizeof mqttTopic, "maurice-ins-484083/%s/state", runCode);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(512);
  mqtt.setSocketTimeout(2);   // seconds; limits how long a failed connect can stall
  keepMqtt();

  // ---- Calibration: 2 s still ----
  Serial.println("Calibrating - keep still (2 s)...");
  float sa[3] = {0}, sw[3] = {0}, a[3], w[3];
  const int N = 200;
  for (int n = 0; n < N; n++) {
    readIMU(a, w);
    for (int i = 0; i < 3; i++) { sa[i] += a[i]; sw[i] += w[i]; }
    delay(10);
  }
  noise.seed = esp_random() | 1;
  float gyroBias[3];
  for (int i = 0; i < 3; i++) { sa[i] /= N; gyroBias[i] = sw[i] / N; }
  float gravity = sqrtf(sa[0]*sa[0] + sa[1]*sa[1] + sa[2]*sa[2]);

  // Starting tilt from gravity (heading assumed 0)
  float roll = atan2f(sa[1], sa[2]);
  float pitch = atan2f(-sa[0], sqrtf(sa[1]*sa[1] + sa[2]*sa[2]));

  kf.init(roll, pitch, gyroBias, gravity);
  while (Serial2.available()) Serial2.read();   // drop GPS text from before now
  ins::quatFromRollPitch(roll, pitch, freeIns.q);
  freeIns.g = gravity;
  for (int i = 0; i < 3; i++) freeIns.bg[i] = gyroBias[i];

  Serial.printf("Gravity %.3f m/s^2, start roll %.1f deg, pitch %.1f deg\n",
                gravity, roll * R2D, pitch * R2D);
  Serial.println("Navigating! Type a command: ax 0.01 | gz 0.5 | push | drive | noise 1 | vib 0.1 | gps 0 | wheel 0 | baro 0 | spoof 100 | jam 18 | block 80 | gpsai 0 | ai 1 | clear");
}

void loop() {
  static uint32_t last = micros();
  static uint32_t next = micros();
  static uint32_t count = 0;
  static uint32_t rateStart = micros();
  static float t = 0;

  int32_t wait = next - micros();      // 100 Hz
  if (wait > 0) {
    if (wait > 2000) delay(1);         // sleep, so the simulator runs faster
    return;
  }
  next += 10000;
  uint32_t now = micros();
  if ((int32_t)(now - next) > 50000) next = now;  // after a stall, don't rush to catch up
  float dt = (now - last) * 1e-6f;
  last = sampleUs = now;
  t += dt;

  float a[3], w[3];
  readIMU(a, w);
  for (int i = 0; i < 3; i++) { a[i] += errA[i]; w[i] += errW[i]; }
  float acc = moveAccel(), v0 = trueV;
  trueV += acc * dt;
  trueX += 0.5f * (v0 + trueV) * dt;
  a[0] += acc;
  noise.apply(a, w, dt);
  freeIns.step(a, w, dt);
  kf.step(a, w, dt);

  // Print and publish 10 times a second
  if (++count % 10 == 0) {
    float rate = 10e6f / (now - rateStart);      // measured loop rate, Hz
    rateStart = now;
    float roll, pitch, yaw, fr, fp, fy;
    ins::quatToEuler(kf.q, roll, pitch, yaw);
    ins::quatToEuler(freeIns.q, fr, fp, fy);
    float ahead = (micros() - now) * 1e-6f, here[3];   // bring the position up to this moment
    kf.positionAt(ahead, here);
    float freeDist = sqrtf(freeIns.p[0]*freeIns.p[0] + freeIns.p[1]*freeIns.p[1]);

    Serial.printf("t=%7.3fs  roll=%6.1f pitch=%6.1f yaw=%6.1f deg  |  x=%8.2f y=%8.2f z=%8.2f m"
                  "  |  %s%s  freeINS=%8.2f m  bgz=%5.2f dps  bax=%6.3f"
                  "  true=%8.2f m  GPS %s +-%3.0f m  wheel %s  %3.0f Hz  viewer code %s\n",
                  t + ahead, roll * R2D, pitch * R2D, yaw * R2D, here[0], here[1], here[2],
                  kf.still ? "STILL " : "MOVING", kf.aiOn ? " (AI on)" : "", freeDist, kf.bg[2] * R2D, kf.ba[0],
                  trueX, gpsWord(), gpsAi ? 2 * fmaxf(guard.posErr, 1) : 5.0f,
                  !wheelOn ? "off" : kf.wheelBad ? "BAD" : "ok ", rate, runCode);

    if (mqtt.connected()) {
      char msg[440];
      snprintf(msg, sizeof msg,
               "{\"t\":%.1f,\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
               "\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,\"still\":%d,"
               "\"froll\":%.2f,\"fpitch\":%.2f,\"fyaw\":%.2f,\"fx\":%.3f,\"fy\":%.3f,\"fz\":%.3f,"
               "\"bax\":%.4f,\"bay\":%.4f,\"baz\":%.4f,\"bgx\":%.3f,\"bgy\":%.3f,\"bgz\":%.3f,\"jam\":%d,\"fake\":%d}",
               t, roll * R2D, pitch * R2D, yaw * R2D, kf.p[0], kf.p[1], kf.p[2], kf.still ? 1 : 0,
               fr * R2D, fp * R2D, fy * R2D, freeIns.p[0], freeIns.p[1], freeIns.p[2],
               kf.ba[0], kf.ba[1], kf.ba[2], kf.bg[0] * R2D, kf.bg[1] * R2D, kf.bg[2] * R2D,
               gpsAi && guard.jammed, gpsAi && guard.faked);
      mqtt.publish(mqttTopic, msg);
    }
  }
  if (count % 10 == 5) {     // slower jobs, on a sample that does not print
    keepMqtt();
    readCommands();
    readGps();
    readBaro();
    // Simulation only: tell the simulated GPS and wheel what the board really does
    Serial2.printf("$SIM,%.3f,0,0,%.3f,0,%.3f\n", trueX + spoof, trueV, trueV);
    Serial2.printf("$ATK,%.0f,%.0f,%d\n", jam, block, spoof != 0);
  }
  if (count % 20 == 7) readWheel();
}
