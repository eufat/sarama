// SPDX-License-Identifier: GPL-3.0-only
// sarama, driven from an iPhone. The phone sends its thumbs 60 times a second; pilot.h turns them into
// the movements trained in rl/. NOT YET TRIED ON A REAL ROBOT.
//
// One program for two robots; board.h holds what differs:
//   ../s3/board.h   the MG996R robot: the legs board, an ESP32-S3. The head board (../head) has the
//                   Wi-Fi and the camera and passes the phone's words on over two wires.
//   ../r02/board.h  the MG90S robot of rl/hardware: one ESP32 WROOM does everything. USB may be plugged
//                   in at any time. On an r0.1 board set BOARD to 1 and take its jumper JP1 off before USB.
//
// Two processor cores, two jobs. Core 0 listens and answers. Core 1 reads the sensors, works out the
// next step and sets the servos.
//
// It keeps the locks of the release firmware: no walking until all twelve servos have been checked,
// servos off past 28.6 degrees of tilt, on a sensor fault and when steps come too late. The battery is
// watched. If the program itself ever hangs, the chip restarts after one second with the servos off.
#include "battery.h"
#include "link.h"
#include "pilot.h"
#include <Arduino.h>
#include <Preferences.h>
#include <VL53L0X.h>
#include <WiFi.h>  // the legs board leaves its radio off
#include <Wire.h>
#include <esp_task_wdt.h>

using namespace sarama;

constexpr int64_t FRAME = 20000; // us: one step, one servo pulse
constexpr int64_t EARLY = 5000;  // us before the pulse at which a step begins, where the chip makes the pulses itself

// ---- What you measured on your own robot. Kept in the chip, also when the program is replaced.
struct Tuning {
  int16_t mid[12];      // us at home
  int8_t sign[12];
  int16_t scale[12];    // us per degree x 100
  uint16_t approved;    // one bit per servo that was checked
} tuning;
Preferences store;

// ---- Shared between the two cores, always under the lock.
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Listener listener;
ToPhone status = {{'S', '<'}, VERSION};
void hear(const ToRobot &p, uint64_t who) {
  portENTER_CRITICAL(&lock);
  listener.take(p, who, millis());
  portEXIT_CRITICAL(&lock);
}
void tell(ToPhone &back, uint64_t who) {
  portENTER_CRITICAL(&lock);
  back = status;
  back.has |= listener.any && listener.driver == who ? IS_DRIVER : 0;
  portEXIT_CRITICAL(&lock);
}
#include "board.h"  // pins, pulses, power, battery and who brings the phone's words


Pilot pilot;
Sense sense;
Battery battery;
VL53L0X tof;
bool ranging = false, pulsesReady = false;
uint32_t lastRange = 0;
int jogServo = -1, lastSetup = 0;
float jogAngle = 0;
uint32_t jogUntil = 0;
uint8_t late = 0, stepTime = 0, answer = DONE;

// ---------------------------------------------------------------- servos
void allQuiet() { for (int i = 0; i < 12; i++) quiet(i); }
void turnTo(int i, float jointAngle) {
  pulse(i, clampf(tuning.mid[i] + tuning.sign[i] * (jointAngle - HOME[i]) / DEG * tuning.scale[i] * .01f, 1000, 2000));
}

// ---------------------------------------------------------------- battery
void measure() {
  if (!MEASURES) return;
  float pack, first;
  if (!readPack(pack, first)) return;
  battery.feed(pack, first, DT);
  if (battery.empty || battery.wrong()) pilot.tired();
  if (battery.sleep() && pilot.limp()) allQuiet(), sendPulses(), powerOff();
}
// Without a battery the servos would hang on USB: the board does not let that happen, but say so.
bool charged() { return !MEASURES || (battery.there() && !battery.empty && !battery.wrong()); }

// ---------------------------------------------------------------- motion sensor (GY-521)
bool writeReg(uint8_t key, uint8_t value) {
  Wire.beginTransmission(0x68);
  Wire.write(key);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool readRegs(uint8_t key, int n) {
  Wire.beginTransmission(0x68);
  Wire.write(key);
  return Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)0x68, (uint8_t)n) == n;
}
bool imuThere = false;
bool findIMU() {
  if (!readRegs(0x75, 1)) return false;
  // Boards sold as GY-521 carry an MPU-6050 (0x68) or one of its relatives, with the same registers.
  const uint8_t who = Wire.read();
  bool known = false;
  for (uint8_t k : {0x68, 0x70, 0x71, 0x72, 0x73, 0x74, 0x75, 0x98}) known |= who == k;
  // The relatives smooth the accelerations by a register of their own.
  return known && writeReg(0x6B, 1) && writeReg(0x1A, 3) && writeReg(0x1B, 0) && writeReg(0x1C, 0) &&
         (who == 0x68 || writeReg(0x1D, 3));
}
bool readIMU(float *a) { // 3 accelerations in g, temperature, 3 turn rates in rad/s
  if (!readRegs(0x3B, 14)) return false;
  for (int i = 0; i < 7; i++) {
    const int hi = Wire.read();
    const int16_t v = (hi << 8) | Wire.read();
    a[i] = i < 3 ? v / 16384.f : v * DEG / 131.f;
  }
  const float size = hypotf(hypotf(a[0], a[1]), a[2]);
  return size > .12f && size < 3.4f;
}
// Zeroing needs one second of lying flat and still. It repeats whenever the servos are off, so the
// sensor's drift never adds up, and a robot switched on in your hand works as soon as it is put down.
struct Zero {
  float sum[3], bias[3] = {0, 0, 0};
  int n = 0;
  bool done = false;
  void feed(const float *a) {
    bool still = fabsf(a[0]) < .2f && fabsf(a[1]) < .2f && fabsf(a[2] - 1) < .15f;
    for (int j = 0; j < 3; j++) still &= fabsf(a[4 + j] - (done ? bias[j] : 0)) < (done ? .04f : .15f);
    if (!still) n = 0;
    if (!n) sum[0] = sum[1] = sum[2] = 0;
    if (!still) return;
    for (int j = 0; j < 3; j++) sum[j] += a[4 + j];
    if (++n < 50) return;
    for (int j = 0; j < 3; j++) bias[j] = sum[j] / n;
    n = 0, done = true;
  }
} zero;
int misses = 0;
void feel() {
  float a[7];
  if (!imuThere) {
    sense.imu = false;
    if (pilot.limp() && millis() % 1000 < 20) imuThere = findIMU(); // a loose plug, put back in
    return;
  }
  if (!readIMU(a)) {
    // One bad reading is skipped; the last tilt still holds. Three in a row are a fault.
    if (++misses >= 3) sense.imu = false, imuThere = false, zero.done = false;
    return;
  }
  misses = 0;
  if (pilot.limp()) zero.feed(a);
  for (int j = 0; j < 3; j++) sense.gyro[j] = a[4 + j] - zero.bias[j];
  const float roll = atan2f(a[1], a[2]), pitch = atan2f(-a[0], hypotf(a[1], a[2]));
  if (!sense.imu) sense.roll = roll, sense.pitch = pitch;
  sense.roll = .96f * (sense.roll + sense.gyro[0] * DT) + .04f * roll;
  sense.pitch = .96f * (sense.pitch + sense.gyro[1] * DT) + .04f * pitch;
  sense.imu = zero.done;
}

// ---------------------------------------------------------------- distance sensor in the nose
int seen[3] = {-1, -1, -1};
void look() {
  // Ask first whether a reading is ready: waiting for one would hold up the servos.
  if (ranging && (tof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 7)) {
    const int mm = tof.readRangeContinuousMillimeters();
    seen[0] = seen[1], seen[1] = seen[2];
    seen[2] = tof.timeoutOccurred() || tof.last_status || mm < 35 || mm > 1400 ? -1 : mm;
    lastRange = millis();
  }
  // The middle one of three, so a single stray reading neither stops the robot nor lets it walk on.
  const int a = seen[0], b = seen[1], c = seen[2];
  sense.range = millis() - lastRange < 200 ? max(min(a, b), min(max(a, b), c)) : -1;
}

// ---------------------------------------------------------------- setting up, one servo at a time
void saveTuning() { store.putBytes("tuning", &tuning, sizeof tuning); }
void loadTuning() {
  if (store.getBytesLength("tuning") == sizeof tuning) store.getBytes("tuning", &tuning, sizeof tuning);
  else {
    for (int i = 0; i < 12; i++) tuning.mid[i] = 1500, tuning.sign[i] = SIGN[i], tuning.scale[i] = 1000;
    tuning.approved = 0;
  }
}
constexpr uint16_t ALL = 0x0FFF;

uint8_t obey(const ToRobot &p, uint32_t since) { // since: ms this order has been waiting
  const int i = p.arg;
  switch (p.order) {
  case CUT_POWER: pilot.cut(); jogServo = -1; return DONE;
  case HALT: pilot.leave(); return DONE;
  case GET_UP:
    if (tuning.approved != ALL) return LOCKED;
    if (!pulsesReady) { pilot.trouble = NO_SERVOS; return NOT_NOW; }
    if (!charged()) { pilot.trouble = FLAT; return NOT_NOW; }
    if (!wake()) return WAITING;
    jogServo = -1;
    if (pilot.rise(sense)) return DONE;
    // Just put down or just lain down, the body still moves a little: give it two seconds.
    return pilot.limp() && since < 2000 ? WAITING : NOT_NOW;
  case REST: return pilot.rest() ? DONE : NOT_NOW;
  case PLAY: return pilot.play(i) ? DONE : NOT_NOW;
  case JOG_END: jogServo = -1; return DONE;
  default: break;
  }
  if (p.order < JOG || p.order > APPROVE || i > 11) return BAD;
  lastSetup = i;
  if (!pilot.limp()) return NOT_NOW; // servos are only set up while the robot does not stand
  switch (p.order) {
  case JOG:
    if (!pulsesReady) { pilot.trouble = NO_SERVOS; return NOT_NOW; }
    if (!charged()) { pilot.trouble = FLAT; return NOT_NOW; }
    if (!wake()) return WAITING;
    jogServo = i, jogUntil = millis() + 8000; // lets go by itself after 8 s
    // The release firmware's limits: 6 degrees inward and 10 outward for the first joint, 10 for the others.
    jogAngle = clampf(p.value * .1f, i % 3 ? -10 : -6, 10) * DEG;
    return DONE;
  case SET_MID: if (p.value < 1300 || p.value > 1700) return BAD; tuning.mid[i] = p.value; break;
  case SET_SIGN: if (abs(p.value) != 1) return BAD; tuning.sign[i] = p.value; break;
  case SET_SCALE: if (p.value < 700 || p.value > 1300) return BAD; tuning.scale[i] = p.value; break;
  case APPROVE: tuning.approved = p.value ? tuning.approved | 1 << i : tuning.approved & ~(1 << i); break;
  }
  if (p.order != APPROVE) tuning.approved &= ~(1 << i); // changed, so check it again
  saveTuning();
  return DONE;
}

// Before the legs go on. Switched on with its button held down, the robot turns one servo after the other to
// the middle and holds it there, so every servo arm can be pressed on straight. Another press lets go. Once all
// twelve servos have been checked it no longer does this: legs that are fitted would jump.
int middled = -1; // so many servos stand in the middle; -1: none asked for
uint32_t middledAt = 0;
void toMiddle(uint32_t ms) {
  if (middled < 0) return;
  if (!pilot.limp() || jogServo >= 0 || battery.empty || tuning.approved == ALL) middled = -1;
  else if (wake() && middled < 12 && ms - middledAt >= 250) middled++, middledAt = ms;
}

// ---------------------------------------------------------------- core 1: a step every 20 ms
bool lastHigh = true;
uint32_t lastPress = 0, wantsUp = 0;
void button() { // on the robot itself: off when it moves, up when it lies down
  const bool high = digitalRead(BUTTON);
  if (high == lastHigh || millis() - lastPress < 60) return;
  lastHigh = high, lastPress = millis();
  if (high) return;
  if (middled >= 0) middled = -1;
  else if (!pilot.limp()) pilot.cut();
  else if (tuning.approved == ALL && pulsesReady && charged()) wantsUp = millis() + 400;
}

void controlTask(void *) {
  int asked = -1;
  uint32_t askedAt = 0, lastTry = 0;
  esp_task_wdt_init(1, true);  // hangs for a second: restart, servos off
  esp_task_wdt_add(nullptr);
  int64_t next = firstPulse - EARLY;
  while (next < esp_timer_get_time() + 2000) next += FRAME;
  for (;;) {
    int64_t wait = next - esp_timer_get_time();
    if (wait > 1500) vTaskDelay((wait - 500) / 1000);
    while (esp_timer_get_time() < next) delayMicroseconds(20);
    const int64_t begin = esp_timer_get_time(), behind = begin - next;
    next += FRAME;
    if (behind > 2000 && late < 255) late++;
    while (next < begin + 2000) next += FRAME;
    // A gap this long means the legs held still in the middle of a stride: stop, as the release does.
    if (behind > 35000 && !pilot.limp()) pilot.cut(LATE);

    feel();
    look();
    measure();
    button();
    if (wantsUp && wake()) wantsUp = 0, pilot.rise(sense);

    const uint32_t ms = millis();
    portENTER_CRITICAL(&lock);
    const ToRobot *o = listener.order();
    ToRobot p = o ? *o : listener.now;
    const bool isOrder = o != nullptr, here = listener.here(ms, 250), gone = !listener.here(ms, 10000);
    portEXIT_CRITICAL(&lock);
    if (isOrder) {
      if (p.orderNumber != asked) asked = p.orderNumber, askedAt = ms;
      const uint8_t a = obey(p, ms - askedAt);
      if (a != WAITING) {
        answer = a;
        portENTER_CRITICAL(&lock);
        listener.orderDone = p.orderNumber;
        portEXIT_CRITICAL(&lock);
      }
    }
    Want want;
    want.learned = p.flags & LEARNED;
    // No word from the phone for a quarter second: finish the stride and stand. Ten seconds: lie down.
    if (here) want.fwd = p.fwd / 127.f, want.left = p.left / 127.f, want.turn = p.turn / 127.f;
    if (gone) pilot.rest();
    pilot.step(want, sense);

    toMiddle(ms);
    if (!pilot.limp() || jogServo >= 0 || pilot.again || middled >= 0) wake();
    else sleepServos();
    uint16_t powered = 0;
    if (jogServo >= 0 && (!pilot.limp() || ms > jogUntil || !here)) jogServo = -1;
    for (int i = 0; i < 12; i++) {
      if (pilot.on(i)) turnTo(i, pilot.angle[i]), powered |= 1 << i;
      else if (i == jogServo) turnTo(i, HOME[i] + jogAngle), powered |= 1 << i;
      // While one servo of a leg is set up, those of the same leg that are checked stand still in their middle.
      else if (jogServo >= 0 && i / 3 == jogServo / 3 && tuning.approved >> i & 1) turnTo(i, HOME[i]), powered |= 1 << i;
      else if (i < middled) pulse(i, 1500), powered |= 1 << i;
      else quiet(i);
    }
    if (pulsesReady && !sendPulses()) {  // the servo board does not answer any more
      if (!pilot.limp()) pilot.cut(NO_SERVOS);
      pilot.trouble = NO_SERVOS, pulsesReady = false, jogServo = middled = -1, powered = 0;
    } else if (pilot.limp() && ms - lastTry > 1000) {  // at rest: say what does not answer, before anyone taps Get up
      lastTry = ms;
      pulsesReady = pulsesReady ? pulsesThere() : startPulses();
      if (!pulsesReady) pilot.trouble = NO_SERVOS;
      else if (pilot.trouble == NO_SERVOS) pilot.trouble = FINE;
      if (!imuThere && pilot.trouble == FINE) pilot.trouble = NO_IMU;
      else if (sense.imu && pilot.trouble == NO_IMU) pilot.trouble = FINE;
    }
    esp_task_wdt_reset();
    stepTime = min<int64_t>(255, (esp_timer_get_time() - begin) / 50);

    portENTER_CRITICAL(&lock);
    ToPhone &s = status;
    s.has = (sense.imu ? HAS_IMU : 0) | (sense.range >= 0 ? HAS_RANGE : 0) | (pilot.wall ? WALL : 0) |
            (tuning.approved == ALL ? UNLOCKED : 0) | (pilot.leaving ? LEAVING : 0);
    s.state = pilot.state, s.trouble = pilot.trouble;
    s.skill = pilot.state == DRIVING ? (pilot.two ? pilot.b.skill : pilot.a.skill) : pilot.move < 0 ? 255 : pilot.move;
    s.orderNumber = listener.orderDone, s.answer = answer;
    s.roll = lroundf(sense.roll / DEG * 10), s.pitch = lroundf(sense.pitch / DEG * 10);
    s.yawRate = lroundf(sense.gyro[2] / DEG * 10), s.range = sense.range;
    s.approved = tuning.approved, s.powered = powered, s.stepTime = stepTime, s.late = late;
    for (int i = 0; i < 12; i++) s.angle[i] = lroundf((i == jogServo ? HOME[i] + jogAngle : pilot.angle[i]) / DEG * 100);
    s.battery = lroundf(battery.pack * 1000), s.charge = battery.percent(!pilot.limp());
    s.cells = MEASURES ? battery.notes() : 0;
    s.servo = lastSetup, s.sign = tuning.sign[lastSetup], s.mid = tuning.mid[lastSetup], s.scale = tuning.scale[lastSetup];
    portEXIT_CRITICAL(&lock);
    AFTER_STEP;
  }
}

void setup() {
  Serial.begin(115200);
  startBoard();
  pinMode(BUTTON, INPUT_PULLUP);
  store.begin("sarama_app", false);
  loadTuning();
  delay(5);
  lastHigh = digitalRead(BUTTON);
  if (!lastHigh && tuning.approved != ALL) middled = 0;
  battery.cells = CELLS, battery.tap = CELL_TAP, battery.kind = KIND;
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  Wire.setTimeOut(7);
  pulsesReady = startPulses();
  imuThere = findIMU();
  tof.setTimeout(80);
  Wire.beginTransmission(0x29);
  if (Wire.endTransmission() == 0 && tof.init()) {
    tof.setMeasurementTimingBudget(33000);
    tof.startContinuous(50);
    tof.setTimeout(5);
    ranging = true;
  }
  const bool radio = startTalking();
  xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, 20, nullptr, 1);
  Serial.printf("pulses %d, motion sensor %d, distance sensor %d, line to the phone %d, servos checked %d of 12\n", pulsesReady,
                imuThere, ranging, radio, __builtin_popcount(tuning.approved));
}

void loop() { // the slow things
  minuteWork();
  static uint8_t before = 255;
  if (pilot.trouble != before) {
    before = pilot.trouble;
    const char *why[] = {"fine", "tipped over", "motion sensor not ready", "a step came too late", "not level or not still",
                         "battery empty or not connected", "the servo board does not answer"};
    Serial.printf("%s\n", why[before]);
  }
  delay(250);
}
