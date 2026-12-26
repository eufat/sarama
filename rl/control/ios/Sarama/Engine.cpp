// SPDX-License-Identifier: GPL-3.0-only
#include "Engine.h"
#include "battery.h"
#include "link.h"
#include "pilot.h"
#include "trail.h"
using namespace sarama;

static constexpr bool BIG = THIGH > .07f;  // the MG996R robot
static constexpr float BELLY = BIG ? .0205f : .0160f;  // from the hips down to the lowest part of the body, metres (robot-*.bin)
static constexpr float TOE = BIG ? .010f : .007f, KNEE = .015f;  // half as thick as the foot, half as thick as the knee
extern "C" const char *const sarama_body = SARAMA_BODY;
extern "C" const SaramaSize sarama_size = {HIP_X * 1000, HIP_Y * 1000, THIGH * 1000, TOE * 1000, BIG ? 89.f : 70.f, BIG ? 105.5f : 130.f};

extern "C" const float sarama_dead = DEAD, sarama_gear = GEAR;

static int8_t axis(float v) { return int8_t(lroundf(clampf(v, -1, 1) * 127)); }

int sarama_pack(const SaramaWish *w, uint16_t number, uint32_t clock, uint8_t *out) {
  ToRobot p = {{'S', '>'}, VERSION, uint8_t((w->learned ? LEARNED : 0) | (w->driver ? DRIVER : 0)), number, clock,
               axis(w->fwd), axis(w->left), axis(w->turn), w->order, w->orderNumber, w->arg, w->value};
  memcpy(out, &p, sizeof p);
  return sizeof p;
}

bool sarama_unpack(const uint8_t *data, int n, SaramaStatus *o) {
  if (!isFor(data, n, "S<", sizeof(ToPhone))) return false;
  ToPhone p;
  memcpy(&p, data, sizeof p);
  o->clock = p.clock, o->state = p.state, o->trouble = p.trouble, o->skill = p.skill;
  o->orderNumber = p.orderNumber, o->answer = p.answer, o->signal = p.signal;
  o->imu = p.has & HAS_IMU, o->isDriver = p.has & IS_DRIVER, o->wall = p.has & WALL, o->unlocked = p.has & UNLOCKED, o->leaving = p.has & LEAVING, o->simulated = p.has & PRACTICE, o->camera = p.has & CAMERA;
  o->roll = p.roll * .1f * DEG, o->pitch = p.pitch * .1f * DEG, o->yawRate = p.yawRate * .1f * DEG;
  o->range = p.range, o->approved = p.approved, o->powered = p.powered, o->stepTime = p.stepTime * .05f, o->late = p.late;
  for (int i = 0; i < 12; i++) o->angle[i] = p.angle[i] * .01f * DEG;
  o->servo = p.servo, o->sign = p.sign, o->mid = p.mid, o->scale = p.scale;
  o->volts = p.battery * .001f, o->charge = p.charge > 100 ? -1 : p.charge;
  o->low = p.cells & LOW_CELL, o->empty = p.cells & EMPTY_CELL, o->noBalance = p.cells & NO_BALANCE, o->noBattery = p.cells & NO_BATTERY, o->tooStrong = p.cells & TOO_STRONG;
  return true;
}
uint16_t sarama_port(void) { return PORT; }

struct SaramaPractice {
  Pilot pilot;
  int done = 0, jog = -1;
  uint8_t answer = DONE;
  float jogAngle = 0, roll = 0, pitch = 0;
  int servo = 0, mid[12], scale[12], sign[12];
  uint16_t approved = 0x0FFF;
  SaramaPractice() { for (int i = 0; i < 12; i++) mid[i] = 1500, scale[i] = 1000, sign[i] = 1; }
};
SaramaPractice *sarama_practice_new(void) { return new SaramaPractice; }

void sarama_practice_step(SaramaPractice *r, const SaramaWish *w, SaramaStatus *o) {
  Pilot &p = r->pilot;
  Sense s;
  s.imu = true;
  if (w->order && w->orderNumber != r->done) {
    bool good = true, wait = false;
    switch (w->order) {
    case GET_UP: r->jog = -1; good = p.rise(s); wait = !good && p.limp(); break;
    case REST: good = p.rest(); break;
    case HALT: p.leave(); break;
    case CUT_POWER: p.cut(); r->jog = -1; break;
    case PLAY: good = p.play(w->arg); break;
    case JOG: good = p.limp(); if (good) r->jog = w->arg, r->jogAngle = clampf(w->value * .1f, w->arg % 3 ? -10 : -6, 10) * DEG; break;
    case JOG_END: r->jog = -1; break;
    case SET_MID: r->mid[w->arg] = w->value; break;
    case SET_SIGN: r->sign[w->arg] = w->value; break;
    case SET_SCALE: r->scale[w->arg] = w->value; break;
    case APPROVE: r->approved = w->value ? r->approved | 1 << w->arg : r->approved & ~(1 << w->arg); break;
    default: break;
    }
    if (w->order >= JOG && w->order != JOG_END) r->servo = w->arg;
    if (!wait) r->done = w->orderNumber, r->answer = good ? DONE : NOT_NOW;
  }
  Want want;
  want.fwd = w->fwd, want.left = w->left, want.turn = w->turn, want.learned = false;  // nothing to correct: the floor is level
  p.step(want, s);

  *o = SaramaStatus();
  o->state = p.state, o->trouble = p.trouble;
  o->skill = p.state == DRIVING ? (p.two ? p.b.skill : p.a.skill) : p.move < 0 ? 255 : p.move;
  o->orderNumber = r->done, o->answer = r->answer;
  o->charge = -1;
  o->imu = o->isDriver = o->unlocked = true, o->leaving = p.leaving, o->range = -1, o->approved = r->approved;
  o->servo = r->servo, o->sign = r->sign[r->servo], o->mid = r->mid[r->servo], o->scale = r->scale[r->servo];
  for (int i = 0; i < 12; i++) {
    o->angle[i] = i == r->jog ? HOME[i] + r->jogAngle : p.angle[i];
    o->powered |= (p.on(i) || i == r->jog || (r->jog >= 0 && i / 3 == r->jog / 3 && r->approved >> i & 1)) << i;
  }
  float roll, pitch;
  sarama_lean(o->angle, &roll, &pitch);
  o->roll = r->roll += .2f * (roll - r->roll), o->pitch = r->pitch += .2f * (pitch - r->pitch);
}

// The body rests on three points of its feet, knees and belly with its middle between them, and
// nothing below them: try all threes.
void sarama_lean(const float *q, float *roll, float *pitch) {
  float p[12][3] = {{.07f, .02f, -BELLY}, {.07f, -.02f, -BELLY}, {-.07f, .02f, -BELLY}, {-.07f, -.02f, -BELLY}};
  for (int i = 0; i < 4; i++) {
    Trail::leg(i, q + 3 * i, p[4 + i], p[8 + i]);
    p[4 + i][2] -= TOE, p[8 + i][2] -= KNEE;
  }
  *roll = *pitch = 0;
  float best = -1;
  for (int a = 0; a < 12; a++) for (int b = a + 1; b < 12; b++) for (int c = b + 1; c < 12; c++) {
    float u[3], v[3], n[3];
    for (int j = 0; j < 3; j++) u[j] = p[b][j] - p[a][j], v[j] = p[c][j] - p[a][j];
    n[0] = u[1] * v[2] - u[2] * v[1], n[1] = u[2] * v[0] - u[0] * v[2], n[2] = u[0] * v[1] - u[1] * v[0];
    const float size = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (size < 1e-6f || fabsf(n[2]) < .5f * size) continue;
    const float turn = n[2] < 0 ? -1 : 1;
    for (float &x : n) x *= turn / size;
    auto over = [&](const float *x) { return n[0] * (x[0] - p[a][0]) + n[1] * (x[1] - p[a][1]) + n[2] * (x[2] - p[a][2]); };
    bool clear = true;
    for (auto &x : p) clear &= over(x) > -5e-4f;
    if (!clear) continue;
    // The middle of the body, straight down onto that plane, must lie between the three points.
    const float zero[3] = {0, 0, 0}, h = over(zero), m[2] = {-n[0] * h, -n[1] * h};
    float least = 1;
    const int t[4] = {a, b, c, a};
    for (int k = 0; k < 3; k++) {
      const float *s = p[t[k]], *e = p[t[k + 1]];
      least = fminf(least, turn * ((e[0] - s[0]) * (m[1] - s[1]) - (e[1] - s[1]) * (m[0] - s[0])) / hypotf(e[0] - s[0], e[1] - s[1]));
    }
    // The floor's straight-up in the body's axes gives the lean.
    if (least > -.004f && size > best) best = size, *roll = atan2f(n[1], n[2]), *pitch = atan2f(-n[0], hypotf(n[1], n[2]));
  }
}

struct SaramaTrail { Trail t; };
SaramaTrail *sarama_trail_new(void) { return new SaramaTrail; }
void sarama_trail_step(SaramaTrail *r, const float *angle, float roll, float pitch, float turned, SaramaPlace *o) {
  Trail &t = r->t;
  const float before = t.yaw;
  t.step(angle, roll, pitch);
  if (!isnan(turned)) t.yaw = before + turned;
  o->x = t.x, o->y = t.y, o->yaw = t.yaw, o->height = t.height;
  for (int i = 0; i < 4; i++) {
    o->stepped[i] = t.stepped[i];
    o->foot[i][0] = t.x + cosf(t.yaw) * t.foot[i][0] - sinf(t.yaw) * t.foot[i][1];
    o->foot[i][1] = t.y + sinf(t.yaw) * t.foot[i][0] + cosf(t.yaw) * t.foot[i][1];
  }
}

// Where the legs end up in the simulator when the servos let go. A servo without power cannot tell.
void sarama_folded(float *a) {
  static constexpr float SMALL[6] = {-12, 8, 100, -12, 8, 100}, LARGE[6] = {-5, 5, 100, -4, 0, 92};  // front leg, rear leg
  for (int i = 0; i < 12; i++) a[i] = (BIG ? LARGE : SMALL)[i / 6 * 3 + i % 3] * DEG;
}
void sarama_home(float *a) { for (int i = 0; i < 12; i++) a[i] = HOME[i]; }
int sarama_frames(int k) { return k >= 0 && k < SKILL_COUNT ? SKILLS[k].frames : 0; }
void sarama_pose(int k, int f, float *a) { for (int i = 0; i < 12; i++) a[i] = SKILLS[k].table[f][i] * PLAN_UNIT; }
