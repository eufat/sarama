// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "Arduino.h"
#include <arpa/inet.h>
#include <csignal>
#include <sys/socket.h>
// One page, one watcher at a time, as the real one is set up in firmware/head.
typedef int esp_err_t;
typedef void *httpd_handle_t;
enum { HTTP_GET };
struct httpd_req_t { int fd; bool started = false; const char *type = "text/plain"; };
struct httpd_uri_t { const char *uri; int method; esp_err_t (*handler)(httpd_req_t *); void *ctx; };
struct httpd_config_t { int server_port, ctrl_port, core_id, task_priority, max_open_sockets, send_wait_timeout; bool lru_purge_enable; };
#define HTTPD_DEFAULT_CONFIG() httpd_config_t{}
inline httpd_uri_t page;
inline int httpd_start(httpd_handle_t *, const httpd_config_t *c) {
  signal(SIGPIPE, SIG_IGN);
  const int s = socket(AF_INET, SOCK_STREAM, 0), yes = 1;
  setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
  sockaddr_in a = {};
  a.sin_family = AF_INET, a.sin_port = htons(c->server_port), a.sin_addr.s_addr = INADDR_ANY;
  if (bind(s, (sockaddr *)&a, sizeof a) || listen(s, 3)) { perror("pictures"); return 1; }
  std::thread([s] {
    for (;;) {
      httpd_req_t r;
      r.fd = accept(s, nullptr, nullptr);
      if (r.fd < 0) continue;
      char ask[512];
      if (::read(r.fd, ask, sizeof ask) > 0 && page.handler) page.handler(&r);
      close(r.fd);
    }
  }).detach();
  return 0;
}
inline int httpd_register_uri_handler(httpd_handle_t, const httpd_uri_t *u) { page = *u; return 0; }
inline void httpd_resp_set_type(httpd_req_t *r, const char *t) { r->type = t; }
inline int httpd_resp_send_chunk(httpd_req_t *r, const char *d, size_t n) {
  if (!r->started) {
    const std::string h = std::string("HTTP/1.1 200 OK\r\nContent-Type: ") + r->type + "\r\nTransfer-Encoding: chunked\r\n\r\n";
    r->started = true;
    if (send(r->fd, h.data(), h.size(), 0) < 0) return 1;
  }
  char size[16];
  const int k = snprintf(size, sizeof size, "%zx\r\n", n);
  return send(r->fd, size, k, 0) < 0 || send(r->fd, d, n, 0) < 0 || send(r->fd, "\r\n", 2, 0) < 0;
}
