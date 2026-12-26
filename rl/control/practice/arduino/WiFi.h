// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "Arduino.h"
enum { WIFI_STA, WIFI_AP };
struct WiFiClass {
  void mode(int) {}
  int scanNetworks() { return 0; }
  int channel(int) { return 1; }
  int RSSI(int) { return -90; }
  void scanDelete() {}
  bool softAP(const char *, const char *, int, int, int) { return true; }
};
inline WiFiClass WiFi;
