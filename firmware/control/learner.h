// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <math.h>
// Episodic upper confidence bound on a finite set of six gait policies.
struct Learner {
  unsigned n[6] = {};
  float mean[6] = {};
  int best() const {
    int j = -1;
    for (int i = 0; i < 6; i++)
      if (n[i] && (j < 0 || mean[i] > mean[j]))
        j = i;
    return j < 0 ? 0 : j;
  }
  // Visit every arm before dividing by its trial count. An invalid trial keeps
  // its slot.
  int next() const {
    unsigned total = 0;
    for (int i = 0; i < 6; i++) {
      if (!n[i])
        return i;
      total += n[i];
    }
    int j = 0;
    float high = -1e9;
    for (int i = 0; i < 6; i++) {
      float u = mean[i] + .27f * sqrtf(logf(total + 1.f) / n[i]);
      if (u > high) {
        j = i;
        high = u;
      }
    }
    return j;
  }
  void update(int i, float value) { mean[i] += (value - mean[i]) / ++n[i]; }
  static float reward(float delta_mm, float tilt_rad, float yaw_rad) {
    return fminf(1.f, fmaxf(-1.f, delta_mm / 350.f)) - 1.6f * tilt_rad -
           .6f * fabsf(yaw_rad);
  }
};
