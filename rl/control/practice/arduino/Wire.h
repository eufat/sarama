// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "Arduino.h"
struct TwoWire {  // the motion sensor answers at 0x68, the distance sensor at 0x29, the servo board at 0x40
  uint8_t pca[256] = {}, said[80];
  uint8_t reg = 0, who = 0, out[16]; int at = 0;
  void begin(int, int, int) {}
  void setTimeOut(int) {}
  void beginTransmission(uint8_t a) { who = a, at = 0; }
  void write(uint8_t v) { if (at < int(sizeof said)) said[at] = v; if (!at++) reg = v; }
  void write(const uint8_t *d, size_t n) { while (n--) write(*d++); }
  int servoBoard() {
    if (!board.servoBoard) return 2;
    if (!at) return 0;  // only asked whether it is there
    for (int i = 1; i < at; i++) pca[uint8_t(said[0] + (i - 1))] = said[i];
    if (said[0] == 0xFD && pca[0xFD] & 0x10) for (auto &d : board.duty) d = 0;
    if (said[0] == 6 && at == 49)
      for (int i = 0; i < 12; i++) {
        const uint8_t *l = pca + 6 + 4 * i;
        board.duty[i] = l[3] & 0x10 ? 0 : (l[2] | (l[3] & 15) << 8) * 16;  // 4096 a frame, kept as 65536
      }
    return 0;
  }
  int endTransmission(bool = true) { if (who == 0x40) return servoBoard(); return who == 0x68 && board.imuThere ? 0 : who == 0x29 ? 0 : 2; }
  int requestFrom(uint8_t, uint8_t n) {
    if (!board.imuThere) return 0;
    if (reg == 0x75) out[0] = 0x68;
    else for (int i = 0; i < 7; i++) { const int16_t v = board.imu[i]; out[2 * i] = uint16_t(v) >> 8, out[2 * i + 1] = v & 255; }
    at = 0;
    return n;
  }
  int read() { return out[at++]; }
};
inline TwoWire Wire;
