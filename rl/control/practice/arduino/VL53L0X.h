// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "Arduino.h"
struct VL53L0X {
  enum { RESULT_INTERRUPT_STATUS };
  int last_status = 0; uint32_t next = 0;
  void setTimeout(int) {}
  bool init() { return true; }
  void setMeasurementTimingBudget(int) {}
  void startContinuous(int) {}
  int readReg(int) { return millis() >= next ? 7 : 0; }
  int readRangeContinuousMillimeters() { next = millis() + 50; return board.range < 0 ? 8190 : int(board.range); }
  bool timeoutOccurred() { return false; }
};
