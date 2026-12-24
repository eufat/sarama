// SPDX-License-Identifier: GPL-3.0-only
#include "link.h"
#include "driver/uart.h"
#include "esp_camera.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "pedestrian_detect.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <algorithm>
#include "network.h"

namespace {
constexpr auto port = UART_NUM_1;
struct Sender {
  void write(const uint8_t *data, size_t size) { uart_write_bytes(port, data, size); }
} sender;

void setupCamera() {
  camera_config_t c = {};
  c.pin_pwdn = c.pin_reset = -1;
  c.pin_xclk = 15;
  c.pin_sccb_sda = 4;
  c.pin_sccb_scl = 5;
  c.pin_d0 = 11;
  c.pin_d1 = 9;
  c.pin_d2 = 8;
  c.pin_d3 = 10;
  c.pin_d4 = 12;
  c.pin_d5 = 18;
  c.pin_d6 = 17;
  c.pin_d7 = 16;
  c.pin_vsync = 6;
  c.pin_href = 7;
  c.pin_pclk = 13;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_RGB565;
  c.frame_size = FRAMESIZE_QVGA;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.fb_count = 1;
  ESP_ERROR_CHECK(esp_camera_init(&c));
  if (esp_camera_sensor_get()->id.PID != OV2640_PID) abort();
}

void telemetry() {
  static linkbus::Parser parser;
  uint8_t bytes[128];
  int n = uart_read_bytes(port, bytes, sizeof(bytes), 0);
  linkbus::Frame f;
  for (int i=0; i<n; i++) {
    if (parser.feed(bytes[i], f, 2)) {
      xQueueOverwrite(network::reports,&f);
      ESP_LOGI("control", "seq=%u roll=%d pitch=%d yaw_rate=%d mV=%d faults=%d",
               f.seq, f.vx, f.vy, f.wz, f.x, f.y);
    }
  }
}
}

extern "C" void app_main() {
  if (esp_psram_get_size() < 8*1024*1024) abort();
  uart_config_t config = {};
  config.baud_rate = 460800;
  config.data_bits = UART_DATA_8_BITS;
  config.parity = UART_PARITY_DISABLE;
  config.stop_bits = UART_STOP_BITS_1;
  config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  config.source_clk = UART_SCLK_DEFAULT;
  ESP_ERROR_CHECK(uart_driver_install(port, 1024, 0, 0, nullptr, 0));
  ESP_ERROR_CHECK(uart_param_config(port, &config));
  ESP_ERROR_CHECK(uart_set_pin(port, 1, 42, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
  if (network::start()) return;
  setupCamera();
  PedestrianDetect detector(PedestrianDetect::PICO_S8_V1, false);
  uint16_t seq = 0;
  while (true) {
    telemetry();
    auto *fb = esp_camera_fb_get();
    if (!fb || fb->width != 320 || fb->height != 240 || fb->len != 320*240*2) {
      if (fb) esp_camera_fb_return(fb);
      vTaskDelay(pdMS_TO_TICKS(20));
      continue; // no heartbeat on capture failure
    }
    const int64_t captured = int64_t(fb->timestamp.tv_sec)*1000000 + fb->timestamp.tv_usec;
    dl::image::img_t img = {fb->buf, 320, 240, dl::image::DL_IMAGE_PIX_TYPE_RGB565BE};
    linkbus::Frame cmd = {};
    cmd.type = 1;
    cmd.seq = ++seq;
    for (const auto &person : detector.run(img)) {
      const auto &b = person.box;
      if (b.size()!=4 || person.score < 0.70f || person.score*1000 <= cmd.confidence)
        continue;
      cmd.confidence = int(person.score*1000);
      cmd.x = (b[0]+b[2]-320)*1000/320;
      cmd.y = (b[1]+b[3]-240)*1000/240;
      // Face the strongest detection. A bounding box cannot establish
      // safe following distance, so no translation is requested.
      cmd.wz = -cmd.x;
    }
    if (network::requested && !uxQueueMessagesWaiting(network::pixels)) {
      memcpy(network::rgb,fb->buf,fb->len);
      uint8_t done=1;
      xQueueOverwrite(network::pixels,&done);
    }
    esp_camera_fb_return(fb);
    if (esp_timer_get_time()-captured < 300000) linkbus::send(sender,cmd);
    vTaskDelay(1);
  }
}
