// SPDX-License-Identifier: GPL-3.0-only
#pragma once
// A level IMU returns +1 g on Z. No I2C timing or electrical behavior is
// modeled.
struct {
  int count = 0, idx = 0;
  bool failed = false;
  void begin(int, int, int) {}
  void setTimeOut(int) {}
  int addr, n, buf[49];
  void beginTransmission(int a) { addr=a; n=0; }
  void write(int v) {
    buf[n++]=v;
    if (addr==0x40 && n==49) {
      assert(buf[0]==6);
      for (int i=0;i<12;i++)
        outputs[i]=buf[4*i+4]==16 ? 0 : buf[4*i+3]+256*buf[4*i+4];
    }
  }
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
