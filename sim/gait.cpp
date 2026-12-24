// SPDX-License-Identifier: GPL-3.0-only
#include "../firmware/control/gait.h"
extern "C" void targets(int frame, float *obs, float *out, char mode) {
  gait(frame, obs, out, mode);
}
