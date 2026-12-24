// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <initializer_list>
#include <stdint.h>
#include <string.h>

namespace linkbus {
// Little-endian S3 wire layout. Signed commands and target coordinates in
// thousandths, confidence 0..1000. Positive x forward, y left, yaw CCW.
struct Frame {
  uint8_t sync, type;
  uint16_t seq;
  int16_t vx, vy, wz, x, y;
  uint16_t confidence, crc;
};
static_assert(sizeof(Frame) == 18, "wire layout");
inline uint16_t checksum(const void *data, unsigned len) {
  uint16_t crc = 0xffff;
  auto bytes = static_cast<const uint8_t *>(data);
  while (len--) {
    crc ^= *bytes++ << 8;
    for (int bit = 0; bit < 8; ++bit)
      crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
  }
  return crc;
}
template<class Port> void send(Port &port, Frame f) {
  f.sync = 0xa5;
  f.crc = checksum(&f, sizeof(f)-2);
  port.write(reinterpret_cast<const uint8_t *>(&f), sizeof(f));
}
struct Parser {
  uint8_t buf[sizeof(Frame)] = {};
  unsigned n = 0;
  bool feed(uint8_t c, Frame &f, uint8_t type) {
    if (!n && c != 0xa5) return false;
    buf[n++] = c;
    if (n < sizeof(f)) return false;
    memcpy(&f, buf, n);
    if (f.type == type && f.crc == checksum(buf, n-2)) {
      n = 0;
      return true;
    }
    // A truncated frame can contain the start of the next one.
    unsigned i = 1;
    while (i < n && buf[i] != 0xa5) ++i;
    n -= i;
    memmove(buf, buf+i, n);
    return false;
  }
};
struct Watchdog {
  uint32_t last = 0;
  uint16_t seq = 0;
  bool seen = false;
  bool fresh(uint32_t now) const { return seen && now-last < 300; }
  bool accept(const Frame &f, uint32_t now) {
    uint16_t delta = f.seq - seq;
    if (fresh(now) && (!delta || delta >= 0x8000)) return false;
    for (int v : {int(f.vx), int(f.vy), int(f.wz), int(f.x), int(f.y)})
      if (v < -1000 || v > 1000) return false;
    if (f.confidence > 1000) return false;
    seq = f.seq;
    last = now;
    seen = true;
    return true;
  }
};
}
