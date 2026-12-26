// SPDX-License-Identifier: GPL-3.0-only
// The robot's own Wi-Fi and the packets from the phone. Used by the board that has the radio: the one
// board of r0.2, or the head of the MG996R robot.
#pragma once
#include "link.h"
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>

using namespace sarama;
volatile int8_t loudness = 0;  // how loud the phone is heard, dBm

// Answers every packet at once. heard(packet, who): news from a phone. answer(reply, who): fill in the state.
template <class Heard, class Reply> [[noreturn]] void listenToPhones(Heard heard, Reply answer) {
  const int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  sockaddr_in here = {};
  here.sin_family = AF_INET, here.sin_port = htons(PORT), here.sin_addr.s_addr = INADDR_ANY;
  bind(sock, (sockaddr *)&here, sizeof here);
  const int urgent = 0xB8; // answers go out in the Wi-Fi queue meant for voice calls
  setsockopt(sock, IPPROTO_IP, IP_TOS, &urgent, sizeof urgent);
  uint8_t data[64];
  for (;;) {
    sockaddr_in from;
    socklen_t size = sizeof from;
    const int n = recvfrom(sock, data, sizeof data, 0, (sockaddr *)&from, &size); // sleeps until a packet comes
    if (!isFor(data, n, "S>", sizeof(ToRobot))) continue;
    ToRobot p;
    memcpy(&p, data, sizeof p);
    const uint64_t who = uint64_t(from.sin_addr.s_addr) << 16 | from.sin_port;
    heard(p, who);
    ToPhone back;
    answer(back, who);
#ifdef SIMULATED // practice/board.cpp: the app then says so
    back.has |= PRACTICE;
#endif
    back.number = p.number, back.clock = p.clock, back.signal = loudness;
    sendto(sock, &back, sizeof back, 0, (sockaddr *)&from, size);
  }
}

// The channel with the least going on around the robot.
inline int quietChannel() {
  WiFi.mode(WIFI_STA);
  const int n = WiFi.scanNetworks();
  float busy[3] = {0, 0, 0};
  for (int i = 0; i < n; i++)
    for (int k = 0; k < 3; k++)
      if (abs(WiFi.channel(i) - (1 + 5 * k)) < 4) busy[k] += powf(10, (WiFi.RSSI(i) + 90) / 20.f);
  WiFi.scanDelete();
  int best = 0;
  for (int k = 1; k < 3; k++) if (busy[k] < busy[best]) best = k;
  return 1 + 5 * best;
}
inline bool openWiFi() {
  const int channel = quietChannel();
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(ROBOT_NAME, ROBOT_PASSWORD, channel, 0, 4)) return false;
  esp_wifi_set_ps(WIFI_PS_NONE);                     // the radio never naps
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);  // a narrow channel is heard further and hit by fewer neighbours
  esp_wifi_set_max_tx_power(52);                     // 13 dBm: plenty for a room, and gentler on the 3.3 V supply
  Serial.printf("Wi-Fi " ROBOT_NAME " on channel %d\n", channel);
  return true;
}
inline int loudestPhone() {
  wifi_sta_list_t list;
  int best = 0;
  if (esp_wifi_ap_get_sta_list(&list) == ESP_OK)
    for (int i = 0; i < list.num; i++) best = best ? max<int>(best, list.sta[i].rssi) : list.sta[i].rssi;
  return best;
}
