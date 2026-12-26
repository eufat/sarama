// SPDX-License-Identifier: GPL-3.0-only
// What the phone and the robot say to each other. One small UDP packet each way, 60 times a
// second, over the robot's own Wi-Fi. No connection, no resending: every packet holds the whole
// wish, so a lost one is replaced by the next, 17 ms later, and an old one never holds up a new one.
//
// The robot answers every packet at once and sends the phone's clock back in it, so the phone
// always knows the true delay. Used as is by the ESP32, the iPhone app and the practice robot.
#pragma once
#include <stdint.h>
#include <string.h>

namespace sarama {
constexpr uint16_t PORT = 7272;
constexpr uint8_t VERSION = 2;

// One-off orders ride along in every packet with a number, until the robot reports that number done.
enum Order : uint8_t {
  NO_ORDER, GET_UP, REST, HALT, CUT_POWER, PLAY,  // PLAY: arg = the move
  // Setting up. Only with the power to all other servos off; every one moves a single servo.
  JOG,       // arg = servo 0..11, value = degrees from home x 10
  JOG_END,
  SET_MID,   // arg = servo, value = pulse at home, microseconds
  SET_SIGN,  // arg = servo, value = +1 or -1
  SET_SCALE, // arg = servo, value = microseconds per degree x 100
  APPROVE,   // arg = servo, value = 1 checked, 0 not. The robot walks only with all twelve checked.
};

enum Answer : uint8_t { DONE, NOT_NOW, LOCKED, BAD, WAITING };  // WAITING is never sent: the robot tries again

enum Flag : uint8_t { LEARNED = 2, DRIVER = 4 };  // DRIVER: this phone wants to steer, not only watch

struct __attribute__((packed)) ToRobot {
  char mark[2];         // "S>"
  uint8_t version, flags;
  uint16_t number;      // counts packets, so that a late one is thrown away
  uint32_t clock;       // the phone's milliseconds x 10, sent back unread
  int8_t fwd, left, turn;  // -127..127
  uint8_t order, orderNumber, arg;
  int16_t value;
};

// Bits of Status::has
// CAMERA: the robot sends pictures too, see firmware/head.
enum Has : uint8_t { HAS_IMU = 1, HAS_RANGE = 2, IS_DRIVER = 4, WALL = 8, UNLOCKED = 16, PRACTICE = 32, LEAVING = 64, CAMERA = 128 };

struct __attribute__((packed)) ToPhone {
  char mark[2];         // "S<"
  uint8_t version, has;
  uint16_t number;      // of the packet being answered
  uint32_t clock;
  uint8_t state, trouble, skill, orderNumber, answer;
  int8_t signal;        // how loud the robot hears the phone, dBm (0: unknown)
  int16_t roll, pitch;  // degrees x 10
  int16_t yawRate;      // degrees a second x 10
  int16_t range;        // mm, -1: nothing
  uint16_t approved;    // one bit per servo
  uint16_t powered;     // one bit per servo getting pulses
  uint8_t stepTime;     // time to work out one step, x 0.05 ms
  uint8_t late;         // steps that came more than 2 ms late, since start (stops at 255)
  int16_t angle[12];    // joint angles, 0.01 degrees
  uint8_t servo;        // the servo last named by a setup order, and its settings:
  int8_t sign;
  uint16_t mid, scale;
  uint16_t battery;     // mV, both cells together
  uint8_t charge;       // percent, roughly; 255: not known
  uint8_t cells;        // battery.h: BatteryNote
};
static_assert(sizeof(ToRobot) == 18 && sizeof(ToPhone) == 64, "both ends must agree on every byte");

inline bool isFor(const void *data, int len, const char *mark, int want) {
  const char *d = (const char *)data;
  return len == want && d[0] == mark[0] && d[1] == mark[1] && d[2] == char(VERSION);
}
inline bool newer(uint16_t a, uint16_t b) { return int16_t(a - b) > 0; }

// What an ESP32 or a practice robot does with packets: who steers, and what they last wanted.
// ms: any clock in milliseconds.
struct Listener {
  uint64_t driver = 0;  // address and port of the phone that steers
  uint32_t heard = 0;
  uint16_t last = 0;
  bool any = false;
  ToRobot now = {};
  uint8_t orderDone = 0;

  // True if this is news from the phone that steers.
  bool take(const ToRobot &p, uint64_t from, uint32_t ms) {
    if (!(p.flags & DRIVER)) return false;
    if (any && from != driver && ms - heard < 1500) return false;  // one driver at a time
    if (!any || from != driver) driver = from, orderDone = p.orderNumber - (p.order != NO_ORDER), any = true;
    else if (!newer(p.number, last)) return false;
    last = p.number, heard = ms, now = p;
    return true;
  }
  bool here(uint32_t ms, uint32_t within) const { return any && ms - heard < within; }
  // The next order not carried out yet, or null. Mark it with orderDone = its number.
  const ToRobot *order() const { return any && now.order != NO_ORDER && now.orderNumber != orderDone ? &now : nullptr; }
};
}  // namespace sarama
