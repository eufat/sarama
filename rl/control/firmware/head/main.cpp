// SPDX-License-Identifier: GPL-3.0-only
// The head board of the MG996R robot: board A in the release's drawings. An ESP32-S3 N16R8 with its
// camera plugged in (OV2640, OV3660 or OV5640). It opens the robot's own Wi-Fi, passes the phone's
// words on to the legs board, answers the phone with the robot's state and shows what the camera sees.
//
//   IO1  TX  to the legs' IO18      IO42 RX  from the legs' IO17      ground to ground
//
// NOT YET TRIED ON A REAL ROBOT. The release's own program for this board (firmware/vision) looks for
// people instead. A board runs one or the other.
//
// Steering comes first: it runs on core 0 above everything but the Wi-Fi itself, its packets use the
// queue meant for voice calls, and the camera only gets the time that is left. No camera, or a camera
// that fails: the robot still drives.
#include "bus.h"
#include "config.h"
#include "pilot.h"
#include "wifi_link.h"
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <esp_task_wdt.h>

constexpr int TX_PIN = 1, RX_PIN = 42;
constexpr int PICTURE_PORT = 81, FASTEST = 66;  // ms between two pictures at least: 15 a second

portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Listener listener;
ToPhone legs = {{'S', '<'}, VERSION};  // the last state the legs sent
uint32_t legsHeard = 0;
bool legsKnown = false;
volatile bool camera = false;
volatile uint32_t pictures = 0;

// ---------------------------------------------------------------- the legs
void busTask(void *) {
  BusReader in;
  for (;;) {
    while (Serial1.available())
      if (in.feed(uint8_t(Serial1.read())) == FROM_LEGS) {
        portENTER_CRITICAL(&lock);
        memcpy(&legs, in.b + 3, sizeof legs);
        legsHeard = millis(), legsKnown = true;
        portEXIT_CRITICAL(&lock);
      }
    vTaskDelay(1);
  }
}

// ---------------------------------------------------------------- the phone
void hear(const ToRobot &p, uint64_t who) {
  // Only the phone that steers reaches the legs. They keep the same list, in case this board restarts.
  portENTER_CRITICAL(&lock);
  const bool news = listener.take(p, who, millis());
  portEXIT_CRITICAL(&lock);
  if (!news) return;
  uint8_t out[BUS_MOST + 5];
  const PhoneOnBus m = {who, p};
  Serial1.write(out, busPack(out, FROM_PHONE, &m, sizeof m));
}
void tell(ToPhone &back, uint64_t who) {
  portENTER_CRITICAL(&lock);
  back = legs;
  const bool there = legsKnown && millis() - legsHeard < 300;
  back.has = (back.has & ~IS_DRIVER) | (listener.any && listener.driver == who ? IS_DRIVER : 0) | (camera ? CAMERA : 0);
  portEXIT_CRITICAL(&lock);
  back.mark[0] = 'S', back.mark[1] = '<', back.version = VERSION;
  if (there) return;
  // Nothing from the other board: the robot does not move, and nothing else is known about it.
  back.state = LIMP, back.trouble = NO_LEGS, back.powered = 0, back.has &= IS_DRIVER | CAMERA | UNLOCKED;
  back.range = -1, back.battery = 0, back.charge = 255, back.cells = 0;
}
void radioTask(void *) { listenToPhones(hear, tell); }

// ---------------------------------------------------------------- the camera
bool startCamera() {
  camera_config_t c = {};
  c.pin_pwdn = c.pin_reset = -1, c.pin_xclk = 15, c.pin_sccb_sda = 4, c.pin_sccb_scl = 5;
  c.pin_d0 = 11, c.pin_d1 = 9, c.pin_d2 = 8, c.pin_d3 = 10, c.pin_d4 = 12, c.pin_d5 = 18, c.pin_d6 = 17, c.pin_d7 = 16;
  c.pin_vsync = 6, c.pin_href = 7, c.pin_pclk = 13;
  c.xclk_freq_hz = 20000000, c.ledc_timer = LEDC_TIMER_0, c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_JPEG, c.frame_size = FRAMESIZE_VGA, c.jpeg_quality = 14;
  c.fb_count = 2, c.fb_location = CAMERA_FB_IN_PSRAM, c.grab_mode = CAMERA_GRAB_LATEST;
  if (!psramFound() || esp_camera_init(&c) != ESP_OK) return false;
  sensor_t *s = esp_camera_sensor_get();
  const int id = s->id.PID;
  if (id != OV2640_PID && id != OV3660_PID && id != OV5640_PID) return false;
  Serial.printf("camera OV%x\n", id == OV2640_PID ? 0x2640 : id == OV3660_PID ? 0x3660 : 0x5640);
  return true;
}
// http://192.168.4.1:81/stream: one JPEG after the other, as browsers and the app understand it. The
// server handles one watcher at a time; a second one waits.
esp_err_t stream(httpd_req_t *req) {
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=sarama");
  uint32_t last = 0;
  for (;;) {
    const uint32_t gap = millis() - last;
    if (gap < FASTEST) delay(FASTEST - gap);
    last = millis();
    camera_fb_t *f = esp_camera_fb_get();
    if (!f) { delay(50); continue; }
    char head[80];
    const int n = snprintf(head, sizeof head, "--sarama\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", unsigned(f->len));
    esp_err_t e = httpd_resp_send_chunk(req, head, n);
    if (e == ESP_OK) e = httpd_resp_send_chunk(req, (const char *)f->buf, f->len);
    if (e == ESP_OK) e = httpd_resp_send_chunk(req, "\r\n", 2);
    esp_camera_fb_return(f);
    if (e != ESP_OK) return e;  // the watcher has gone
    pictures = pictures + 1;
  }
}
bool startPictures() {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.server_port = PICTURE_PORT, c.ctrl_port = PICTURE_PORT + 32000;
  c.core_id = 1, c.task_priority = 2, c.max_open_sockets = 3, c.lru_purge_enable = true, c.send_wait_timeout = 2;
  httpd_handle_t server = nullptr;
  if (httpd_start(&server, &c) != ESP_OK) return false;
  const httpd_uri_t u = {"/stream", HTTP_GET, stream, nullptr};
  return httpd_register_uri_handler(server, &u) == ESP_OK;
}

void setup() {
  Serial.begin(115200);
  Serial1.setTxBufferSize(256);  // so that writing never waits
  Serial1.begin(BUS_BAUD, SERIAL_8N1, RX_PIN, TX_PIN);
  xTaskCreatePinnedToCore(busTask, "bus", 3072, nullptr, 18, nullptr, 0);
  const bool radio = openWiFi();
  if (radio) xTaskCreatePinnedToCore(radioTask, "radio", 4096, nullptr, 19, nullptr, 0);
  camera = startCamera() && radio && startPictures();
  Serial.printf("Wi-Fi %d, camera %d\n", radio, camera);
}
void loop() {  // the slow things
  loudness = loudestPhone();
  static int before = -1;
  const int now = legsKnown && millis() - legsHeard < 300;
  if (now != before) Serial.println(now ? "the legs board answers" : "nothing from the legs board: check IO1 to IO18, IO42 to IO17 and the ground"), before = now;
  delay(250);
}
