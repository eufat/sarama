// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "weights.h"
#include <math.h>
constexpr float RAD = .017453292519943295f;
inline float bound(float x, float a, float b) { return fminf(b, fmaxf(x, a)); }
const float home3[] = {-5.02838327f, 29.35722205f, 57.23753270f};
inline float rest(int i) { return home3[i % 3] * RAD; }
struct Action {
  float stride, lift, trim;
  int period;
};
const Action options[] = {{23, 14, 0, 26}, {19, 13, 0, 28},  {24, 15, 0, 26},
                          {23, 14, 2, 26}, {23, 14, -2, 26}, {22, 12, 0, 30}};
inline void gait(int frame, const float *obs, float *q, char mode = 'w',
                 int arm = 0, float heading = 0) {
  const bool rapid = mode == 'f' || mode == 'v';
  const Action other = {17, 11, 0, rapid ? 14 : 32};
  const Action g = mode == 'w' ? options[arm] : other;
  float phase = (frame % g.period) / float(g.period),
        ramp = fminf(1, frame * .05f);
  // Feature order must match sim/dog.py and the 8 by 8 row-major weight matrix.
  float feat[] = {1,
                  sinf(6.2831853f * phase),
                  cosf(6.2831853f * phase),
                  6 * obs[0],
                  6 * obs[1],
                  obs[2] / 2,
                  obs[3] / 2,
                  obs[4] / 2},
        u[8] = {};
  if (mode == 'w')
    for (int i = 0; i < 8; i++) {
      float v = 0;
      for (int j = 0; j < 8; j++)
        v += W[i][j] * bound(feat[j], -1, 1);
      u[i] = tanhf(v);
    }
  // Millimetres. O is the roll axis to foot plane, HX and HY locate the hips.
  const float Y = 59, D = 139.5f, O = 71, L = 74.4f, B = 78, HX = 106, HY = 30;
  for (int i = 0; i < 4; i++) {
    // Mirror lateral coordinates and pair opposite corners half a cycle apart.
    int s = i % 2 ? -1 : 1, f = i < 2 ? 1 : -1;
    float a = fmodf(phase + ((i == 0 || i == 3) ? 0 : .5f), 1.f), r, up = 0;
    if (a < .6f)
      r = 1 - 2 * a / .6f;
    else {
      float b = (a - .6f) / .4f;
      r = -cosf(3.14159265f * b);
      float v = sinf(3.14159265f * b);
      up = g.lift * v * v;
    }
    float x = (g.stride + g.trim * s) * r + 5 * u[2 * i], y = Y,
          z = D - up + 3.6f * u[2 * i + 1];
    if (rapid) {
      float b = (a - .59f) / .41f, lift = b < 0 ? 0 : sinf(3.14159265f * b);
      float turn = mode == 'v' ? 9.5f * sinf(6.2831853f * frame / 75)
                               : bound(-78 * heading - 1.2f * obs[4], -8.5f, 8.5f);
      r = cosf(6.2831853f * a);
      x = ((mode == 'v' ? 23 : 32) - s * .84f * turn) * r;
      y += s * f * turn * r;
      z = 141 - 23 * lift * lift;
    }
    if (mode == 'p') {
      float t = 6.2831853f * frame / 150, v = .057f * sinf(t),
            p = .048f * cosf(t), j = .085f * sinf(2 * t);
      float X = f * HX - 6 * sinf(t), Y0 = s * (HY + Y) - 5 * cosf(t),
            Z = -D + 4 + 3 * cosf(2 * t);
      float dx = cosf(j) * X + sinf(j) * Y0;
      Y0 = -sinf(j) * X + cosf(j) * Y0;
      x = cosf(p) * dx - sinf(p) * Z - f * HX;
      Z = sinf(p) * dx + cosf(p) * Z;
      y = s * (cosf(v) * Y0 + sinf(v) * Z) - HY;
      z = sinf(v) * Y0 - cosf(v) * Z;
    }
    if (mode == 'l' || mode == 'r') {
      int j = mode == 'l' ? 1 : -1;
      x = -s * j * 10 * r;
      y += s * f * j * 12 * r;
    }
    if (mode == 'q' || mode == 'e') {
      float v = (mode == 'q' ? -6 : 6) * RAD;
      x = 0;
      y = (HY + Y) * cosf(v) - s * D * sinf(v) - HY;
      z = D * cosf(v) + s * (HY + Y) * sinf(v);
    }
    if (mode == 'j' || mode == 'k') {
      x = 0;
      y += s * (mode == 'j' ? 1 : -1) * 12 * r;
    }
    if (mode == 'b')
      x = -x;
    if (mode == 'h') {
      float t = frame * .02f;
      x = 0;
      z = frame < 50
              ? D - 19 * bound((t - .4f) / .45f, 0, 1)
              : (frame < 52 ? 149
                            : 123 + (D - 123) * bound((t - 1.3f) / .3f, 0, 1));
    }
    if (mode == 's') {
      x = 0;
      z = D;
    }
    // Remove lateral shoulder offset, then solve the planar 74.4/78 mm linkage.
    float d = sqrtf(fmaxf(1, z * z + y * y - O * O));
    float angle = atan2f(y, z) - atan2f(O, d);
    float knee = acosf(bound(
        (x * x + d * d - L * L - B * B) / (2 * L * B), -.999f, .999f));
    float hip = atan2f(B * sinf(knee), L + B * cosf(knee)) - atan2f(x, d);
    float target[] = {angle, hip, knee}, lo[] = {-13, 6, 20},
          hi[] = {7, 46, 88};
    for (int j = 0; j < 3; j++)
      q[3 * i + j] = bound(rest(j) + ramp * (target[j] - rest(j)), lo[j] * RAD,
                           hi[j] * RAD);
  }
}
