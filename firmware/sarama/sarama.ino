// SPDX-License-Identifier: GPL-3.0-only
// sarama r0.1, control board B. Arduino ESP32 2.0.17, ESP32-S3 N16R8, camera unplugged.
// Wi-Fi and Bluetooth are never started here. Camera board A runs firmware/vision.
// Open JP1 and unplug J5 before connecting USB. Read the guide.
#include "gait.h"
#include "learner.h"
#include "link.h"
#include "pwm.h"
#include <Arduino.h>
#include <Preferences.h>
#include <VL53L0X.h>
#include <Wire.h>
constexpr bool CALIBRATED =
    false; // set only after checking every channel and joint sign
constexpr bool TINY_HOP = false; // short high-load experimental pulse
constexpr int BTN = 21, VSENSE = 1; // the PCA9685 output enable is in pwm.h
// PCA9685 output of each joint key, 0-9 then A and B
const int channel[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
uint16_t ticks[12] = {};
linkbus::Parser parser;
linkbus::Watchdog watchdog;
linkbus::Frame command = {};
bool remote = false; // camera board selects the gait until armedAt + 3 s
uint32_t armedAt = 0;
const int mid[] = {1500, 1500, 1500, 1500, 1500, 1500,
                   1500, 1500, 1500, 1500, 1500, 1500};
const int signum[] = {-1, -1, 1, 1, 1, -1, 1, -1, 1, -1, 1, -1};
const float scaleUS[] = {10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10};
float obs[5] = {}, bias[3] = {}, q[12] = {};
char mode = 'x';
int tick = 0, sel = -1, jog = 0;
uint32_t lastTick = 0, lastBtn = 0;
bool lastHigh = true;
bool validIMU = false, ready = false;
VL53L0X tof;
Preferences nv;
Learner learner;
bool ranging = false, learning = false, pressed = false, storeOK = false;
int arm = 0, rangeBuf[5] = {}, samples = 0, rangeMM = 0, startMM = 0;
uint32_t lastRange = 0, lastPress = 0;
float tiltSum = 0, yaw = 0;
// Poll the interrupt first so I2C does not block a 20 ms PWM update.
void sampleRange() {
  if (!ranging || !(tof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 7))
    return;
  int mm = tof.readRangeContinuousMillimeters();
  if (tof.timeoutOccurred() || tof.last_status || mm < 35 || mm > 1400) {
    samples = 0;
    return;
  }
  rangeMM = mm;
  rangeBuf[samples++ % 5] = mm;
  lastRange = millis();
}
// Reject stale or dispersed samples before discarding the two extremes.
int stableRange() {
  if (samples < 5 || millis() - lastRange > 130)
    return -1;
  int lo = 2000, hi = 0, total = 0;
  for (int v : rangeBuf) {
    lo = min(lo, v);
    hi = max(hi, v);
    total += v;
  }
  return hi - lo > 38 ? -1 : (total - hi - lo) / 3;
}
void savePolicy() {
  if (!storeOK ||
      nv.putBytes("scores", &learner, sizeof(learner)) != sizeof(learner))
    Serial.println("Save failed. RAM only.");
}
bool reg(uint8_t key, uint8_t val) {
  Wire.beginTransmission(0x68);
  Wire.write(key);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool getRegs(uint8_t addr, int len) {
  Wire.beginTransmission(0x68);
  Wire.write(addr);
  return Wire.endTransmission(false) == 0 &&
         Wire.requestFrom((uint8_t)0x68, (uint8_t)len) == len;
}
bool hopWindow() { return mode == 'h' && tick >= 50 && tick <= 58; }
bool readRaw(float *a) {
  if (!getRegs(0x3B, 14))
    return false;
  for (int i = 0; i < 7; i++) {
    int hi = Wire.read();
    int16_t v = (hi << 8) | Wire.read();
    a[i] = i < 3 ? v / 16384.f : v * RAD / 131.f;
  }
  float norm = hypotf(hypotf(a[0], a[1]), a[2]);
  return (norm > .12f || hopWindow()) && norm < 3.4f;
}
// The gyro bias is meaningful only after a level, stationary boot.
bool setupIMU() {
  if (!getRegs(0x75, 1) || Wire.read() != 0x68 || !reg(0x6B, 1))
    return false;
  delay(100);
  if (!reg(0x1A, 3) || !reg(0x1B, 0) || !reg(0x1C, 0))
    return false;
  float a[7];
  for (int k = 0; k < 160; k++) {
    if (!readRaw(a) || fabs(a[0]) > .13f || fabs(a[1]) > .13f ||
        fabs(a[2] - 1) > .13f)
      return false;
    for (int j = 0; j < 3; j++) {
      if (fabs(a[4 + j]) > .15f)
        return false;
      bias[j] += a[4 + j] / 160.f;
    }
    delay(6);
  }
  return true;
}
bool sense() {
  float a[7];
  if (!readRaw(a))
    return false;
  for (int j = 0; j < 3; j++)
    obs[j + 2] = a[j + 4] - bias[j];
  if (hopWindow()) { // acceleration no longer estimates gravity in flight
    obs[0] += obs[2] * .02f;
    obs[1] += obs[3] * .02f;
    return fabs(obs[0]) < .50f && fabs(obs[1]) < .50f;
  }
  obs[0] = .96f * (obs[0] + obs[2] * .02f) + .04f * atan2f(a[1], a[2]);
  obs[1] = .96f * (obs[1] + obs[3] * .02f) +
           .04f * atan2f(-a[0], hypotf(a[1], a[2]));
  return fabs(obs[0]) < .50f && fabs(obs[1]) < .50f && a[2] > .15f;
}
void off() {
  pwm::disable();
  memset(ticks, 0, sizeof(ticks));
  remote = false;
  learning = false;
  sel = -1;
  jog = 0;
  mode = 'x';
  tick = 0;
  Serial.println("PWM off. Support the body. Unplug for isolation.");
}
void neutral() {
  mode = 's';
  tick = 0;
  learning = false;
}
// Input is displacement from mechanical home in radians, not an absolute joint
// angle.
void pulse(int i, float angle) {
  float us = mid[i] + signum[i] * angle / RAD * scaleUS[i];
  ticks[channel[i]] = lroundf(bound(us, 1000, 2000) * 4096 / 20000);
}
void key(char c) {
  if (c == 'x' || c == '!') {
    off();
    return;
  }
  if (c == '~' && mode == 'x') {
    learner = Learner{};
    savePolicy();
    Serial.println("Trial history reset");
    return;
  }
  if (c == '?') {
    Serial.printf("IMU=%d roll=%.1f pitch=%.1f range=%d mode=%c best=%d\n",
                  validIMU, obs[0] / RAD, obs[1] / RAD, stableRange(), mode,
                  learner.best());
    for (int i = 0; i < 6; i++)
      Serial.printf("%d trials=%u reward=%.3f\n", i, learner.n[i],
                    learner.mean[i]);
    return;
  }
  if (remote)
    return;
  // Permit one unloaded channel during calibration. Whole-body motion stays
  // locked.
  if (!ready)
    return;
  if ((c >= '0' && c <= '9') || c == 'A' || c == 'B') {
    if (mode != 'x' && mode != 'z')
      return;
    off();
    sel = c >= 'A' ? c - 'A' + 10 : c - '0';
    mode = 'z';
    Serial.printf("Jog channel %d\n", sel);
    return;
  }
  if (sel >= 0 && (c == '+' || c == '-' || c == '=')) {
    jog = c == '=' ? 0
                   : int(bound(jog + (c == '+' ? 2 : -2),
                               sel % 3 == 0 ? -6 : -10, 10));
    tick = 0;
    Serial.printf("Offset %d deg\n", jog);
    return;
  }
  if (!validIMU || !CALIBRATED || sel >= 0)
    return;
  if (c == 's') {
    if (mode == 'x')
      for (int i = 0; i < 12; i++)
        q[i] = rest(i);
    neutral();
    return;
  }
  if (mode != 's' || tick < 40)
    return;
  // Hand the gait choice to the camera board for one bounded run.
  if (c == 'g') {
    if (!watchdog.fresh(millis())) {
      Serial.println("No camera link");
      return;
    }
    armedAt = millis();
    remote = true;
    arm = 0;
    return;
  }
  if (c == 'a') {
    startMM = stableRange();
    if (startMM < 750 || startMM > 1150) {
      Serial.println("Need a stable wall at 750..1150 mm");
      return;
    }
    arm = learner.next();
    learning = true;
    tiltSum = yaw = 0;
    Serial.printf("Trial %d at %d mm\n", arm, startMM);
    mode = 'w';
    tick = 0;
    return;
  }
  if (c == 'u' || strchr("wblrqejkfvp", c) || (TINY_HOP && c == 'h')) {
    arm = c == 'u' ? learner.best() : 0;
    mode = c == 'u' ? 'w' : c;
    tick = 0;
  }
}
void setup() {
  // Load the output latch before driving OE, also on a warm reboot.
  pwm::disable();
  pinMode(pwm::OE, OUTPUT);
  pwm::disable();
  Serial.begin(115200);
  Serial1.begin(460800, SERIAL_8N1, 18, 17);
  analogSetPinAttenuation(VSENSE, ADC_11db);
  pinMode(BTN, INPUT_PULLUP);
  storeOK = nv.begin("sarama_mg996", false);
  if (storeOK && nv.getBytesLength("scores") == sizeof(learner))
    nv.getBytes("scores", &learner, sizeof(learner));
  Wire.begin(8, 9, 400000);
  Wire.setTimeOut(3);
  ready = pwm::begin();
  validIMU = setupIMU();
  tof.setTimeout(80);
  Wire.beginTransmission(0x29);
  if (Wire.endTransmission() == 0 && tof.init()) {
    tof.setMeasurementTimingBudget(33000);
    tof.startContinuous(50);
    tof.setTimeout(5);
    ranging = true;
  }
  lastTick = millis();
  lastHigh = digitalRead(BTN);
  Serial.printf("PWM %d IMU %d ToF %d calibrated %d. x off. ? status.\n", ready,
                validIMU, ranging, CALIBRATED);
}
// Telemetry to the camera board every fifth control frame.
void report(uint32_t now) {
  static uint32_t last = 0;
  if (now - last < 100)
    return;
  last = now;
  linkbus::Frame f = {};
  f.type = 2;
  f.seq = watchdog.seq;
  f.vx = lroundf(obs[0] * 1000);
  f.vy = lroundf(obs[1] * 1000);
  // MPU6050 has no absolute heading reference. Send yaw rate.
  f.wz = lroundf(obs[4] * 1000);
  // 39k over 10k divider, pack millivolts
  f.x = analogReadMilliVolts(VSENSE) * 49 / 10;
  f.y = !validIMU | (!ready << 1) | (!watchdog.fresh(now) << 2);
  linkbus::send(Serial1, f);
}
// The strongest demand picks one tested gait. Low confidence asks for stance.
void follow() {
  char next = 's';
  if (command.confidence >= 600) {
    int x = command.vx, y = command.vy, z = command.wz;
    if (abs(z) > 150)
      next = z > 0 ? 'l' : 'r';
    else if (abs(y) > 150)
      next = y > 0 ? 'j' : 'k';
    else if (abs(x) > 150)
      next = x > 0 ? 'w' : 'b';
  }
  if (next == 'w' && ranging &&
      (samples == 0 || millis() - lastRange > 140 || rangeMM < 260))
    next = 's';
  if (mode != next) {
    mode = next;
    tick = 0;
  }
}
void loop() {
  uint32_t now = millis();
  if (Serial.available()) {
    char c = Serial.read();
    if (c > ' ')
      key(c);
  }
  bool high = digitalRead(BTN);
  if (high != lastHigh && now - lastBtn > 55) {
    lastBtn = now;
    lastHigh = high;
    if (!high) {
      if (mode != 's' && mode != 'x') {
        off();
        pressed = false;
      } else {
        pressed = true;
        lastPress = now;
      }
    } else if (pressed) {
      pressed = false;
      key(mode == 'x' ? 's' : now - lastPress >= 900 ? 'a' : 'u');
    }
  }
  // Expire first, so a repeated old frame cannot revive a stale link.
  if (remote && (!watchdog.fresh(now) || now - armedAt >= 3000))
    off();
  for (int n = 0; n < 64 && Serial1.available(); n++) {
    linkbus::Frame f;
    if (parser.feed(Serial1.read(), f, 1) && watchdog.accept(f, now))
      command = f;
  }
  uint32_t elapsed = now - lastTick;
  if (elapsed < 20) {
    delay(1);
    return;
  }
  lastTick = now;
  // Late control frames invalidate trajectory timing. Fail with pulses
  // disabled.
  if (elapsed > 55 && mode != 'x') {
    off();
    return;
  }
  if (validIMU && !sense()) {
    validIMU = false;
    off();
    Serial.println("Tilt or IMU fault. Level and reset.");
    return;
  }
  sampleRange();
  report(now);
  if (remote)
    follow();
  if (mode == 'x')
    return;
  if (mode == 'z') {
    if (tick++ >= 400) {
      off();
      return;
    }
    pulse(sel, jog * RAD);
    if (!(ready = pwm::flush(ticks)))
      off();
    return;
  }
  if (!validIMU || !CALIBRATED) {
    off();
    return;
  }
  if (learning &&
      (millis() - lastRange > 180 || rangeMM < 260 || fabsf(yaw) > .39f)) {
    Serial.println("Unreliable trial or near wall. No update.");
    neutral();
  }
  if ((mode == 'f' || mode == 'v') &&
      (fabsf(obs[0]) > .21f || fabsf(obs[1]) > .21f)) {
    neutral();
    Serial.println("Rapid mode tilt limit. Inspect footing.");
  }
  if ((mode == 'w' || mode == 'f' || mode == 'v') && ranging &&
      millis() - lastRange < 140 && rangeMM < (mode == 'w' ? 260 : 400)) {
    neutral();
  }
  if (learning && mode == 'w') {
    tiltSum += hypotf(obs[0], obs[1]);
    yaw += obs[4] * .02f;
  }
  static float heading = 0;
  if (!tick)
    heading = 0;
  if (mode == 'f')
    heading += obs[4] * .02f;
  float target[12];
  gait(tick, obs, target, mode == 'd' ? 's' : mode, arm, heading);
  for (int i = 0; i < 12; i++) {
    float step =
        mode == 'h' ? .85f : ((mode == 'f' || mode == 'v') ? .12f : .09f);
    q[i] += bound(target[i] - q[i], -step, step);
    pulse(i, q[i] - rest(i));
  }
  if ((remote && !watchdog.fresh(millis())) || !(ready = pwm::flush(ticks))) {
    off();
    return;
  }
  tick++;
  if (mode == 's') {
    if (tick >= 750)
      off();
    return;
  }
  // Discard moving samples. Score only the end of a quiet settling interval.
  if (mode == 'd') {
    if (tick == 20)
      samples = 0;
    if (tick >= 48) {
      int endMM = stableRange();
      if (endMM > 250 && abs(startMM - endMM) <= 500) {
        float reward = Learner::reward(startMM - endMM, tiltSum / 150, yaw);
        learner.update(arm, reward);
        savePolicy();
        Serial.printf(
            "arm=%d delta=%d mm tilt=%.4f yaw=%.3f reward=%.3f best=%d\n", arm,
            startMM - endMM, tiltSum / 150, yaw, reward, learner.best());
      } else
        Serial.println("Invalid final range. No update.");
      neutral();
    }
    return;
  }
  if (tick >= 150) {
    if (remote) {
      off();
      return;
    }
    if (learning) {
      mode = 'd';
      tick = 0;
    } else
      neutral();
  }
}
