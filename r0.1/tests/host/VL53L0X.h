// SPDX-License-Identifier: GPL-3.0-only
#pragma once
struct VL53L0X {
  enum { RESULT_INTERRUPT_STATUS = 0x13 };
  int mm = 950, last_status = 0;
  bool init() { return true; }
  bool timeoutOccurred() { return false; }
  int readReg(int) { return 7; }
  int readRangeContinuousMillimeters() { return mm; }
  void setTimeout(int) {}
  void setMeasurementTimingBudget(int) {}
  void startContinuous(int) {}
};
