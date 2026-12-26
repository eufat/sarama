// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "Arduino.h"
// A camera whose pictures come from the simulation (picture() in head.cpp).
enum { LEDC_TIMER_0, LEDC_CHANNEL_0, PIXFORMAT_JPEG, FRAMESIZE_VGA, CAMERA_FB_IN_PSRAM, CAMERA_GRAB_LATEST };
enum { OV2640_PID = 0x26, OV3660_PID = 0x3660, OV5640_PID = 0x5640 };
struct camera_config_t { int pin_pwdn, pin_reset, pin_xclk, pin_sccb_sda, pin_sccb_scl, pin_d0, pin_d1, pin_d2, pin_d3, pin_d4, pin_d5, pin_d6, pin_d7,
  pin_vsync, pin_href, pin_pclk, xclk_freq_hz, ledc_timer, ledc_channel, pixel_format, frame_size, jpeg_quality, fb_count, fb_location, grab_mode; };
struct sensor_t { struct { int PID; } id; int (*set_vflip)(sensor_t *, int), (*set_hmirror)(sensor_t *, int); };
struct camera_fb_t { uint8_t *buf; size_t len; };
struct Pictures { std::mutex m; std::vector<uint8_t> now; int sensor = OV5640_PID; };
inline Pictures pics;
inline int esp_camera_init(const camera_config_t *) { return pics.sensor ? 0 : 1; }
inline sensor_t *esp_camera_sensor_get() { static sensor_t s; s.id.PID = pics.sensor; return &s; }
inline camera_fb_t *esp_camera_fb_get() {
  std::lock_guard<std::mutex> g(pics.m);
  if (pics.now.empty()) return nullptr;
  auto *f = new camera_fb_t{new uint8_t[pics.now.size()], pics.now.size()};
  memcpy(f->buf, pics.now.data(), f->len);
  return f;
}
inline void esp_camera_fb_return(camera_fb_t *f) { delete[] f->buf; delete f; }
