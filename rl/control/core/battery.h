// SPDX-License-Identifier: GPL-3.0-only
// Lithium cells in a row. Running such a cell flat ruins it and can make it dangerous, so the robot
// warns, lies down and switches off in that order.
//   r0.2: two cells, watched one by one: the weaker one decides. The pack is at IO34 and the first
//         cell, through the balance plug, at IO35.
//   MG996R robot: two lithium iron phosphate cells (LiFe, 6.6 V) that feed the servos directly. Its board
//         measures only both together. A pack whose cells have drifted apart then goes unnoticed: check
//         them with the charger, and use a buzzer. The older build with a converter has three LiPo cells.
// A LiFe cell keeps nearly the same voltage from 90 down to 20 percent, so its limits and what is left
// are worked out from other numbers, and what is left is only good to a quarter.
#pragma once
#include <math.h>
#include <stdint.h>

namespace sarama {
enum BatteryNote : uint8_t { LOW_CELL = 1, EMPTY_CELL = 2, NO_BALANCE = 4, NO_BATTERY = 8, TOO_STRONG = 16 };
struct Cell { float warn, stop, sleep, again, most; };  // V
constexpr Cell LIPO = {3.50f, 3.30f, 3.20f, 3.65f, 4.35f}, LIFE = {3.05f, 2.90f, 2.70f, 3.36f, 3.80f};

struct Battery {
  float pack = 0, first = 0;                // V, smoothed
  float under = 0, flat = 0, warned = 0;    // s below each limit
  bool started = false, empty = false, low = false;
  int cells = 2;
  bool tap = true;                          // the voltage of the first cell is measured too
  Cell kind = LIPO;

  void feed(float packNow, float firstNow, float dt) {
    if (!started) pack = packNow, first = firstNow, started = true;
    const float k = dt / (dt + .8f);  // a step's current peak must not count
    pack += k * (packNow - pack), first += k * (firstNow - first);
    if (!there()) { under = flat = warned = 0, empty = low = false; return; }
    const float c = cell();
    under = c < kind.stop ? under + dt : 0;
    flat = c < kind.sleep ? flat + dt : 0;
    warned = c < kind.warn ? warned + dt : 0;
    if (under > 2) empty = true;
    if (warned > 3) low = true;
    if (c > kind.again) empty = low = false;     // it comes back a little by itself: that does not count
  }
  bool there() const { return pack > 2.5f * cells; }           // on USB alone there is none
  bool wrong() const { return pack > kind.most * cells; }      // a LiPo pack where a LiFe one belongs would burn the servos
  bool balance() const { return !tap || first > 1.5f; }        // the white plug
  float cell() const { return tap && balance() ? fminf(first, pack - first) : pack / cells - (kind.stop < 3 ? 0 : .05f); }
  bool sleep() const { return flat > 15; }
  uint8_t notes() const {
    return !there() ? NO_BATTERY : (low ? LOW_CELL : 0) | (empty ? EMPTY_CELL : 0) | (balance() ? 0 : NO_BALANCE) | (wrong() ? TOO_STRONG : 0);
  }
  // What is left, roughly: from the voltage at rest of a common lithium polymer cell. A working
  // robot pulls the voltage down by about 0.08 V a cell.
  int percent(bool working) const {
    if (!there()) return 255;
    static const float V[] = {3.30f, 3.50f, 3.61f, 3.69f, 3.73f, 3.77f, 3.82f, 3.87f, 3.95f, 4.05f, 4.18f};
    const float v = cell() + (working ? .08f : 0);
    if (kind.stop < 3) return v > 3.31f ? 100 : v > 3.28f ? 75 : v > 3.24f ? 50 : v > 3.14f ? 25 : v > 3.00f ? 10 : 0;
    for (int i = 0; i < 10; i++)
      if (v < V[i + 1]) return v < V[0] ? 0 : int(10 * (i + (v - V[i]) / (V[i + 1] - V[i])));
    return 100;
  }
};
}  // namespace sarama
