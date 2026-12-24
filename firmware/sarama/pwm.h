// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <Arduino.h>
#include <Wire.h>

namespace pwm {
constexpr int OE = 14, address = 0x40;
inline void disable() { digitalWrite(OE, HIGH); }
inline bool writeReg(uint8_t addressReg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(addressReg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}
inline bool begin() {
  // 25 MHz / (4096 * (121+1)) = 50.03 Hz nominal. Measure the oscillator.
  if (!writeReg(0, 0x30) || !writeReg(0xfe, 121) ||
      !writeReg(1, 4) || !writeReg(0, 0x20)) return false;
  delay(1);
  return writeReg(0xfa,0) && writeReg(0xfb,0) &&
         writeReg(0xfc,0) && writeReg(0xfd,0x10);
}
inline bool flush(const uint16_t *ticks) {
  // One STOP latches the full frame. A zero channel uses FULL_OFF.
  Wire.beginTransmission(address);
  Wire.write(6);
  for (int i=0;i<12;i++) {
    Wire.write(0);
    Wire.write(0);
    Wire.write(uint8_t(ticks[i]));
    Wire.write(ticks[i] ? ticks[i] >> 8 : 0x10);
  }
  if (Wire.endTransmission()) {
    disable();
    return false;
  }
  digitalWrite(OE, LOW);
  return true;
}
}
