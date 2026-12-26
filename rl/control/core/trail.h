// SPDX-License-Identifier: GPL-3.0-only
// Where the robot has gone, worked out from its joint angles alone: a foot on the floor stays where
// it is, so the body must have moved the other way. For the picture in the app; it drifts with every
// slip, so nothing on the robot relies on it.
#pragma once
#include "sarama_motion.h"

namespace sarama {
constexpr float KNEE_MORE = THIGH > .07f ? .005f : .008f;  // m: so much thicker is a knee than a toe
struct Trail {
  float x = 0, y = 0, yaw = 0, height = .115f;  // metres and radians, from where it started
  float foot[4][3];                             // toe centres around the body, level with the floor
  bool down[4] = {false, false, false, false}, stepped[4] = {false, false, false, false}, any = false;

  // Toe and knee of leg i in the body's frame: x forward, y left, z up.
  static void leg(int i, const float *q, float *toe, float *knee) {
    const float sx = i < 2 ? 1 : -1, sy = i % 2 ? -1 : 1, a = q[0], h = q[1], k = q[2];
    const float fwd = SHIN * sinf(k), up = THIGH + SHIN * cosf(k);
    const float r = hypotf(fwd, up), th = atan2f(fwd, up) - h;
    auto put = [&](float px, float drop, float *o) {
      const float m = hypotf(drop, ROLL_ARM), an = a + atan2f(ROLL_ARM, drop);
      o[0] = sx * HIP_X + px, o[1] = sy * (HIP_Y + m * sinf(an)), o[2] = -m * cosf(an);
    };
    put(r * sinf(th), r * cosf(th), toe);
    put(-THIGH * sinf(h), THIGH * cosf(h), knee);
  }

  void step(const float *q, float roll, float pitch) {
    const float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch);
    float now[4][3], low = 0, dx = 0, dy = 0, turn = 0, floor = 0;
    for (int i = 0; i < 4; i++) {
      float t[3], k[3];
      leg(i, q + 3 * i, t, k);
      for (int j = 0; j < 2; j++) {
        float *p = j ? k : t;
        const float Y = cr * p[1] - sr * p[2], Z = sr * p[1] + cr * p[2], X = cp * p[0] + sp * Z;
        p[2] = -sp * p[0] + cp * Z, p[0] = X, p[1] = Y;
      }
      for (int j = 0; j < 3; j++) now[i][j] = t[j];
      low = fminf(low, t[2]);
      floor = fminf(floor, fminf(t[2], k[2] - KNEE_MORE));
    }
    height += .5f * (-floor - height);
    // The turn and shift of the feet that stay on the floor, seen from the body.
    float n = 0, mx = 0, my = 0, ox = 0, oy = 0;
    bool on[4];
    for (int i = 0; i < 4; i++) {
      on[i] = now[i][2] < low + (down[i] ? .005f : .003f);
      if (any && on[i] && down[i]) n++, mx += now[i][0], my += now[i][1], ox += foot[i][0], oy += foot[i][1];
    }
    if (n > 0) {
      mx /= n, my /= n, ox /= n, oy /= n;
      float cross = 0, size = 0;
      for (int i = 0; i < 4; i++) if (on[i] && down[i]) {
        const float ax = foot[i][0] - ox, ay = foot[i][1] - oy, bx = now[i][0] - mx, by = now[i][1] - my;
        cross += ax * by - ay * bx, size += ax * ax + ay * ay;
      }
      turn = n > 1 && size > 1e-5f ? -cross / size : 0;
      dx = ox - mx, dy = oy - my;
      dx += -turn * -my, dy += -turn * mx;
    }
    x += cosf(yaw) * dx - sinf(yaw) * dy, y += sinf(yaw) * dx + cosf(yaw) * dy;
    yaw += turn;
    for (int i = 0; i < 4; i++) {
      stepped[i] = any && on[i] && !down[i];
      down[i] = on[i];
      for (int j = 0; j < 3; j++) foot[i][j] = now[i][j];
    }
    any = true;
  }
};
}  // namespace sarama
