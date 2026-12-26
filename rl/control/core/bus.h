// SPDX-License-Identifier: GPL-3.0-only
// What the two ESP32-S3 boards of the MG996R robot say to each other over one pair of wires (460800
// baud, 3.3 V, both grounds joined). The head has the Wi-Fi and the camera; the legs have the sensors
// and the servos. The head passes on what the phone sends, and the legs send back the state of the
// robot after every step, 50 times a second.
//
// A frame: 0xA6, kind, length, the bytes themselves, CRC-16. A damaged frame is thrown away; the next
// one holds everything again.
#pragma once
#include "link.h"

namespace sarama {
constexpr uint32_t BUS_BAUD = 460800;
enum BusKind : uint8_t { FROM_PHONE = 1, FROM_LEGS = 2 };

struct __attribute__((packed)) PhoneOnBus {  // FROM_PHONE
  uint64_t who;  // address and port of the phone
  ToRobot say;
};
constexpr int BUS_MOST = 80;  // bytes in one frame at most
static_assert(sizeof(PhoneOnBus) == 26 && sizeof(ToPhone) <= BUS_MOST, "both boards must agree on every byte");

inline uint16_t busSum(const uint8_t *b, int n) {  // CRC-16/CCITT-FALSE
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= uint16_t(*b++) << 8;
    for (int k = 0; k < 8; k++) c = c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1;
  }
  return c;
}

// Packs one message; returns how many bytes to send. out must hold BUS_MOST + 5.
inline int busPack(uint8_t *out, BusKind kind, const void *what, int size) {
  out[0] = 0xA6, out[1] = kind, out[2] = uint8_t(size);
  memcpy(out + 3, what, size);
  const uint16_t c = busSum(out + 1, size + 2);
  out[size + 3] = c & 255, out[size + 4] = c >> 8;
  return size + 5;
}

struct BusReader {
  uint8_t b[BUS_MOST + 5];
  int n = 0;
  uint32_t good = 0, bad = 0;
  // Feed every byte that arrives. Returns the kind of a complete frame, its content at b + 3, or 0.
  uint8_t feed(uint8_t c) {
    if (n == int(sizeof b)) n = 0;
    b[n++] = c;
    for (;;) {
      int skip = 0;
      while (skip < n && b[skip] != 0xA6) skip++;
      if (skip) n -= skip, memmove(b, b + skip, n);
      if (n < 3) return 0;
      const int size = b[2];
      const bool sane = size <= BUS_MOST && ((b[1] == FROM_PHONE && size == sizeof(PhoneOnBus)) || (b[1] == FROM_LEGS && size == sizeof(ToPhone)));
      if (sane && n < size + 5) return 0;
      if (sane) {
        const uint16_t sum = b[size + 3] | b[size + 4] << 8;
        if (sum == busSum(b + 1, size + 2)) { n = 0, good++; return b[1]; }
      }
      // Not a frame after all: a byte that looked like a beginning. Look for the next one.
      bad++;
      n--, memmove(b, b + 1, n);
    }
  }
};
}  // namespace sarama
