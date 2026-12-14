// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
using std::max;
using std::min;
constexpr int INPUT_PULLUP = 1;
uint32_t now_ms = 0;
int pwm[12] = {};
uint32_t millis() { return now_ms; }
void delay(int ms) { now_ms += ms; }
bool digitalRead(int) { return true; }
void pinMode(int, int) {}
double ledcSetup(int, int hz, int) { return hz; }
void ledcAttachPin(int, int) {}
void ledcWrite(int i, int duty) {
  assert(i >= 0 && i < 12);
  pwm[i] = duty;
}
struct {
  void begin(int) {}
  int available() { return 0; }
  char read() { return 0; }
  void println(const char *) {}
  void printf(const char *, ...) {}
} Serial;
