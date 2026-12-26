// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "Arduino.h"
#define ESP_OK 0
enum { WIFI_PS_NONE, WIFI_IF_AP, WIFI_BW_HT20 };
struct wifi_sta_list_t { struct { int rssi; } sta[10]; int num; };
inline int esp_wifi_ap_get_sta_list(wifi_sta_list_t *l) { l->num = 1, l->sta[0].rssi = board.signal; return 0; }
inline void esp_wifi_set_ps(int) {}
inline void esp_wifi_set_bandwidth(int, int) {}
inline void esp_wifi_set_max_tx_power(int) {}
