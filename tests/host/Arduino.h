// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <algorithm>
#include <cassert>
#include <deque>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
using std::max;
using std::min;
constexpr int INPUT_PULLUP = 1;
uint32_t now_ms = 0;
int outputs[12] = {};
uint32_t millis() { return now_ms; }
void delay(int ms) { now_ms += ms; }
bool digitalRead(int) { return true; }
void pinMode(int, int) {}
constexpr int HIGH=1, LOW=0, OUTPUT=2, SERIAL_8N1=0, ADC_11db=3;
bool inhibited=true;
void digitalWrite(int pin,int value) { assert(pin==14); inhibited=value; }
void analogSetPinAttenuation(int,int) {}
int analogReadMilliVolts(int) { return 2000; }
struct {
  void begin(int, int=0,int=0,int=0) {}
  void write(const uint8_t *,size_t) {}
  std::deque<uint8_t> rx;
  int available() { return rx.size(); }
  int read() {
    int value = rx.front();
    rx.pop_front();
    return value;
  }
  void println(const char *) {}
  void printf(const char *, ...) {}
} Serial, Serial1;
