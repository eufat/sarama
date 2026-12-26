// SPDX-License-Identifier: GPL-3.0-only
// The driving core as a library for Python, for many simulated robots at once.
#include "pilot.h"
#include "link.h"
#include "trail.h"
#include <vector>
using namespace sarama;
extern "C" {
void *make(int n) { return new std::vector<Pilot>(n); }
void drop(void *p) { delete (std::vector<Pilot> *)p; }
void tune(void *p, float ramp, float fade, float restAfter) { for (auto &q : *(std::vector<Pilot> *)p) q.ramp = ramp, q.fade = fade, q.restAfter = restAfter; }
bool again(void *p, int i) { return (*(std::vector<Pilot> *)p)[i].again; }
void place(void *p, int i, int state) { Pilot &q = (*(std::vector<Pilot> *)p)[i]; q = [&] { Pilot r; r.ramp = q.ramp, r.fade = q.fade, r.restAfter = q.restAfter; return r; }(); q.state = State(state); }
// want: fwd left turn fast learned; sense: roll pitch gyro3 imu range; act: 0 none, 1 rise, 2 rest, 3 cut, 4 leave, 100+k play k
void step(void *p, const float *want, const float *sense, const int *act, float *angle, int *info) {
  auto &v = *(std::vector<Pilot> *)p;
  for (size_t i = 0; i < v.size(); i++, want += 5, sense += 7, angle += 12, info += 4) {
    Want w; w.fwd = want[0], w.left = want[1], w.turn = want[2], w.learned = want[4] > .5f;
    Sense s; s.roll = sense[0], s.pitch = sense[1]; for (int k = 0; k < 3; k++) s.gyro[k] = sense[2 + k]; s.imu = sense[5] > .5f, s.range = int(sense[6]);
    Pilot &q = v[i];
    if (act[i] == 1) q.rise(s); else if (act[i] == 2) q.rest(); else if (act[i] == 3) q.cut(); else if (act[i] == 4) q.leave(); else if (act[i] >= 100) q.play(act[i] - 100);
    q.step(w, s);
    int off = 0; for (int k = 0; k < 12; k++) angle[k] = q.angle[k], off |= !q.on(k) << k;
    info[0] = q.state, info[1] = q.trouble, info[2] = off, info[3] = q.state == DRIVING ? (q.two ? q.b.skill : q.a.skill) : q.move;
  }
}
void follow(const float *angles, int steps, float roll, float pitch, float *out) {
  Trail t;
  for (int k = 0; k < steps; k++, angles += 12, out += 4) t.step(angles, roll, pitch), out[0] = t.x, out[1] = t.y, out[2] = t.yaw, out[3] = t.height;
}
}
