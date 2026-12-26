// SPDX-License-Identifier: GPL-3.0-only
// The legs board of the MG996R robot: board B in the release's drawings. An ESP32-S3 N16R8 with its
// camera UNPLUGGED (the camera socket is wired to the pins used here), a PCA9685 that makes the pulses
// of the twelve servos, a GY-521 motion sensor and a VL53L0X distance sensor on the same two wires.
// Its radio stays off. The other board, firmware/head, has the Wi-Fi and passes on what the phone says.
//
//   IO8  SDA    IO9  SCL    PCA9685 0x40, GY-521 0x68, VL53L0X 0x29. All on 3.3 V, never 5 V.
//   IO14 OE     high: no pulses at all. The board has a pull-up on it.
//   IO17 TX     to the head's IO42          IO18 RX  from the head's IO1
//   IO21 button to ground                   IO1  battery through 39k over 10k
#pragma once
#include "bus.h"
#include "config.h"
#include <Wire.h>

constexpr int BUTTON = 21, OE = 14, SENSE = 1, SDA_PIN = 8, SCL_PIN = 9, RX_PIN = 18, TX_PIN = 17;
constexpr int CELLS = BATTERY_LIFE ? 2 : 3;
constexpr Cell KIND = BATTERY_LIFE ? LIFE : LIPO;
constexpr bool CELL_TAP = false, MEASURES = MEASURE_BATTERY;
constexpr uint8_t PCA = 0x40;
int64_t firstPulse = 0;
uint16_t counts[12];  // 4096 a frame; 0: no pulse
bool silent = true;

bool pcaWrite(uint8_t key, uint8_t value) {
  Wire.beginTransmission(PCA);
  Wire.write(key);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}
void quiet(int i) { counts[i] = 0; }
void pulse(int i, float us) { counts[i] = lroundf(us * 4096 / FRAME); }
// All twelve in one message. The PCA9685 takes them over together, each at the end of its pulse, so a
// pulse is never cut or stretched. It works through its own 20 ms, which nobody can line up with ours:
// a new angle arrives up to 20 ms later. The training had that delay.
bool sendPulses() {
  bool any = false;
  for (int i = 0; i < 12; i++) any |= counts[i] != 0;
  if (!any && silent) return true;
  for (int tries = 0; tries < 2; tries++) {
    Wire.beginTransmission(PCA);
    Wire.write(6);
    for (int i = 0; i < 12; i++) {
      const uint8_t f[4] = {0, 0, uint8_t(counts[i]), uint8_t(counts[i] ? counts[i] >> 8 : 0x10)};  // 0x10: off for good
      Wire.write(f, 4);
    }
    if (Wire.endTransmission() == 0) {
      silent = !any;
      digitalWrite(OE, any ? LOW : HIGH);
      return true;
    }
  }
  digitalWrite(OE, HIGH);  // the PCA9685 would repeat its last pulses for ever
  silent = true;
  return false;
}
void startBoard() {
  digitalWrite(OE, HIGH);
  pinMode(OE, OUTPUT);
  digitalWrite(OE, HIGH);
  // Two LiFe cells give at most 1.5 V behind the divider. In this range the chip measures more exactly.
  analogSetPinAttenuation(SENSE, BATTERY_LIFE ? ADC_6db : ADC_11db);
}
bool pulsesThere() {
  Wire.beginTransmission(PCA);
  return Wire.endTransmission() == 0;
}
bool startPulses() {
  // Sleep, set the clock, wake. 25 MHz / (4096 x 122) = 50.03 a second; the chip's own clock is a few
  // percent off, which the setup of each servo takes into account.
  if (!pcaWrite(0x00, 0x30) || !pcaWrite(0xFE, 121) || !pcaWrite(0x01, 0x04) || !pcaWrite(0x00, 0x20)) return false;
  delay(1);
  for (int k = 0; k < 4; k++) if (!pcaWrite(0xFA + k, k == 3 ? 0x10 : 0)) return false;  // every output off
  firstPulse = esp_timer_get_time();
  return true;
}
// The servos hang on the battery all the time. Without pulses they only idle.
bool wake() { return true; }
void sleepServos() {}
void powerOff() { digitalWrite(OE, HIGH), esp_deep_sleep_start(); }

bool readPack(float &pack, float &first) {
  pack = analogReadMilliVolts(SENSE) * .0049f * BATTERY_SCALE, first = 0;  // 39k over 10k
  return true;
}

// ---- The phone's words come in from the head, the robot's state goes back.
volatile bool stateIsNew = false;
void busTask(void *) {
  BusReader in;
  uint8_t out[BUS_MOST + 5];
  for (;;) {
    while (Serial1.available()) {
      if (in.feed(uint8_t(Serial1.read())) != FROM_PHONE) continue;
      PhoneOnBus m;
      memcpy(&m, in.b + 3, sizeof m);
      hear(m.say, m.who);
    }
    if (stateIsNew) {
      stateIsNew = false;
      ToPhone s;
      tell(s, 0);
      Serial1.write(out, busPack(out, FROM_LEGS, &s, sizeof s));
    }
    vTaskDelay(1);
  }
}
bool startTalking() {
  Serial1.setTxBufferSize(256);  // so that writing never waits
  Serial1.begin(BUS_BAUD, SERIAL_8N1, RX_PIN, TX_PIN);
  xTaskCreatePinnedToCore(busTask, "bus", 4096, nullptr, 19, nullptr, 0);
  return true;
}
void minuteWork() {}
#define AFTER_STEP stateIsNew = true
