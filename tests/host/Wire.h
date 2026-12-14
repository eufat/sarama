// SPDX-License-Identifier: GPL-3.0-only
#pragma once
// A level IMU returns +1 g on Z. No I2C timing or electrical behavior is
// modeled.
struct {
  int count = 0, idx = 0;
  bool failed = false;
  void begin(int, int, int) {}
  void setTimeOut(int) {}
  void beginTransmission(int) {}
  void write(int) {}
  int endTransmission(bool = true) { return failed; }
  int requestFrom(int, int n) {
    idx = 0;
    return count = n;
  }
  int read() {
    if (count == 1)
      return 0x68;
    return idx++ == 4 ? 0x40 : 0;
  }
} Wire;
