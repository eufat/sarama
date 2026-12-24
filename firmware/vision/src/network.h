// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "img_converters.h"
#include "driver/gpio.h"
#include <atomic>

// Optional, single-station maintenance AP. No network motion commands.
namespace network {
static QueueHandle_t reports, pixels;
static std::atomic<bool> requested{false};
static uint8_t *rgb;
static char token[33];

static esp_err_t status(httpd_req_t *req) {
  linkbus::Frame f;
  if (xQueuePeek(reports, &f, 0) != pdTRUE)
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No report");
  char body[180];
  snprintf(body,sizeof(body),
           "{\"seq\":%u,\"roll_mrad\":%d,\"pitch_mrad\":%d,\"yaw_mrad_s\":%d,"
           "\"battery_mV\":%d,\"faults\":%d}",f.seq,f.vx,f.vy,f.wz,f.x,f.y);
  httpd_resp_set_type(req,"application/json");
  return httpd_resp_sendstr(req,body);
}

static esp_err_t snapshot(httpd_req_t *req) {
  // Copy on demand. JPEG encoding and network I/O never hold the camera.
  uint8_t done;
  requested = true;
  if (!xQueuePeek(pixels,&done,pdMS_TO_TICKS(1500)))
    return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Camera timeout");
  requested=false;
  uint8_t *jpg = nullptr;
  size_t length = 0;
  bool ok=fmt2jpg(rgb,320*240*2,320,240,PIXFORMAT_RGB565,65,&jpg,&length);
  xQueueReceive(pixels,&done,0);
  if (!ok)
    return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"JPEG failed");
  httpd_resp_set_type(req,"image/jpeg");
  httpd_resp_set_hdr(req,"Cache-Control","no-store");
  auto result = httpd_resp_send(req,reinterpret_cast<char *>(jpg),length);
  free(jpg);
  return result;
}

static esp_err_t update(httpd_req_t *req) {
  char supplied[sizeof(token)] = {};
  if (httpd_req_get_hdr_value_str(req,"X-Update-Key",supplied,sizeof(supplied)) != ESP_OK ||
      strcmp(supplied,token))
    return httpd_resp_send_err(req,HTTPD_403_FORBIDDEN,"Access denied");
  auto *part = esp_ota_get_next_update_partition(nullptr);
  esp_ota_handle_t handle;
  if (!part || !req->content_len || req->content_len > part->size ||
      esp_ota_begin(part,req->content_len,&handle) != ESP_OK)
    return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Check image size");
  char block[1024];
  for (size_t left=req->content_len;left;) {
    int n = httpd_req_recv(req,block,std::min(left,sizeof(block)));
    if (n<=0 || esp_ota_write(handle,block,n) != ESP_OK) {
      esp_ota_abort(handle);
      return ESP_FAIL;
    }
    left -= n;
  }
  if (esp_ota_end(handle) != ESP_OK || esp_ota_set_boot_partition(part) != ESP_OK)
    return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid image");
  return httpd_resp_sendstr(req,"Remove maintenance jumper and reset A");
}

static void route(httpd_handle_t server,const char *path,httpd_method_t method,
                  esp_err_t (*handler)(httpd_req_t *)) {
  httpd_uri_t uri = {};
  uri.uri=path;
  uri.method=method;
  uri.handler=handler;
  ESP_ERROR_CHECK(httpd_register_uri_handler(server,&uri));
}

static bool start() {
  // Boot jumper A GPIO14 to ground selects maintenance, never inference.
  gpio_set_direction(GPIO_NUM_14,GPIO_MODE_INPUT);
  gpio_pullup_en(GPIO_NUM_14);
  vTaskDelay(pdMS_TO_TICKS(20));
  bool maintenance = !gpio_get_level(GPIO_NUM_14);
  ESP_ERROR_CHECK(nvs_flash_init());
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_ap();
  wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&init));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
  wifi_config_t ap = {};
  strcpy(reinterpret_cast<char*>(ap.ap.ssid),"sarama");
  auto password = reinterpret_cast<char*>(ap.ap.password);
  snprintf(password,64,"%08lx%08lx%08lx",(unsigned long)esp_random(),
           (unsigned long)esp_random(),(unsigned long)esp_random());
  ap.ap.authmode=WIFI_AUTH_WPA2_PSK;
  ap.ap.max_connection=1;
  ap.ap.channel=6;
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP,&ap));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_LOGI("sarama","AP password %s",password);
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.stack_size = 8192;
  httpd_handle_t server;
  ESP_ERROR_CHECK(httpd_start(&server,&config));
  if (maintenance) {
    for (int i=0;i<4;i++) snprintf(token+i*8,9,"%08lx",(unsigned long)esp_random());
    ESP_LOGI("sarama","Maintenance only. X-Update-Key %s",token);
    route(server,"/update",HTTP_POST,update);
  } else {
    reports=xQueueCreate(1,sizeof(linkbus::Frame));
    pixels=xQueueCreate(1,1);
    rgb=static_cast<uint8_t*>(heap_caps_malloc(320*240*2,MALLOC_CAP_SPIRAM));
    if (!reports || !pixels || !rgb) abort();
    route(server,"/status",HTTP_GET,status);
    route(server,"/frame.jpg",HTTP_GET,snapshot);
    route(server,"/",HTTP_GET,[](httpd_req_t *req) {
      return httpd_resp_sendstr(req,"<title>sarama</title><img id='cam'><pre id='data'></pre>"
        "<script>async function refresh(){try{cam.src='/frame.jpg?'+Date.now();"
        "data.textContent=await(await fetch('/status')).text()}finally{setTimeout(refresh,600)}}refresh()</script>");
    });
  }
  return maintenance;
}
}
