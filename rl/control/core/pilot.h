// SPDX-License-Identifier: GPL-3.0-only
// The driver between a thumb and the trained movements. It takes what the phone asks for
// (forward, sideways, turn, a move) and what the robot feels (tilt, turn rate, distance), and gives
// twelve joint angles every 20 ms, using the plans and networks trained in rl/.
//
// Plain C++ with no Arduino calls: the same file runs on the ESP32, in the iPhone app (practice
// mode) and against the simulation (control/test/drive.py).
//
//   sarama::Pilot p;
//   every 20 ms:  p.step(want, sense);
//                 for (i < 12) if (p.on(i)) send p.angle[i]; else no pulses
#pragma once
#include "sarama_motion.h"

namespace sarama {
constexpr float DEG = PI_F / 180;

struct Sense {
  float roll = 0, pitch = 0, gyro[3] = {0, 0, 0};  // rad, rad/s; pitch is positive nose down
  bool imu = false;                                // the sensor works and has been zeroed
  int range = -1;                                  // mm to what is ahead, -1: no good reading
};

// What the thumbs ask for, -1..1: forward, to the left, turning left. Forward has two gears on one
// stick: up to GEAR it walks, further it trots, and the speed runs on without a step.
constexpr float DEAD = .12f, GEAR = .66f;
#ifndef SARAMA_SPEEDS  // sarama_data.h of another body brings its own
#define SARAMA_SPEEDS
// m/s and rad/s at the smallest and the largest push, as far as each gait was trained.
constexpr float WALK_V[2] = {.04f, .08f}, TROT_V[2] = {.08f, .135f}, BACK_V[2] = {.04f, .09f}, SIDE_V[2] = {.02f, .06f}, TURN_V[2] = {.5f, 1.f}, STEER_MORE = 0;
#endif
struct Want {
  float fwd = 0, left = 0, turn = 0;
  bool learned = true;  // the trained balance correction
};

// A trained gait whose speed, direction and size may change at any moment. sarama_motion.h plays
// one speed from start to stop; for one speed this gives the same angles (test/drive.py checks).
struct Drive {
  int skill = WALK;
  float phase = 0, u = 0, b = 0, cmd = 0, steer = 0, heading = 0;
  float target[12], corr[12], ref[12], seen[3][3], out[12];

  void begin(int which, const float *from) {
    skill = which, phase = u = b = cmd = steer = heading = 0;
    for (int i = 0; i < 12; i++) target[i] = from[i], corr[i] = 0;
    for (auto &g : seen) g[0] = 0, g[1] = 0, g[2] = -1;
  }
  // Take over from another gait in the middle of its stride: same clock, same feet down.
  void follow(int which, const Drive &d) {
    *this = d;
    skill = which, cmd = 0, steer = d.skill == TURN ? 0 : d.steer, heading = 0;
  }
  bool still() const { return u <= 0 && b <= 0; }

  // ramp: seconds from standing to full strides and back. go: false lets the strides shrink.
  void step(const Sense &s, float speed, float turn, bool go, float ramp, bool learned) {
    const Skill &k = SKILLS[skill];
    u = clampf(u + (go ? DT : -DT) / ramp, 0, 1);
    b = clampf(b + (go || u > .5f ? DT : -DT) / .4f, 0, 1);
    const float amp = ease(u), limit = k.moves == TURNING ? 2.f * DT : .20f * DT;
    // A gait that is just starting takes the asked speed at once: the strides grow from nothing.
    if (go) cmd = u < .1f ? speed : cmd + clampf(speed - cmd, -limit, limit);
    steer += clampf((go ? turn : 0) - steer, -2.5f * DT, 2.5f * DT);
    // While steering, the course to hold turns along; otherwise the gait keeps it straight.
    heading = clampf(heading + (s.gyro[2] - steer) * DT, -.35f, .35f);

    const float most = k.gait.yaw_max + STEER_MORE * fabsf(steer);  // feet slide in a curve
    const float hold = clampf(steer - k.gait.yaw_p * heading, -most, most);
    gait(k.gait, phase / TAU_F, k.moves == FORWARD ? cmd : 0, k.moves == SIDEWAYS ? cmd : 0,
         k.moves == TURNING ? cmd : hold, amp, ref);
    const float in = ease(b);
    for (int i = 0; i < 12; i++) ref[i] = clampf(HOME[i] + in * (ref[i] - HOME[i]), k.lo[i % 3], k.hi[i % 3]);

    float o[52];
    const float g[3] = {sinf(s.pitch), -cosf(s.pitch) * sinf(s.roll), -cosf(s.pitch) * cosf(s.roll)};
    for (int i = 0; i < 3; i++) o[i] = g[i], o[3 + i] = s.gyro[i] * .25f, o[6 + i] = seen[2][i];
    if (k.moves != TURNING) o[5] = (s.gyro[2] - steer) * .25f;  // a turn that was asked for is no error
    o[9] = 0;
    for (int i = 0; i < 12; i++) {
      o[10 + i] = target[i] - HOME[i];
      o[22 + i] = ref[i] - HOME[i];
      o[34 + i] = corr[i] / k.corr[i % 3];
    }
    o[46] = sinf(phase), o[47] = cosf(phase);
    o[48] = k.moves == TURNING ? 0 : cmd * 5 * amp;
    o[49] = k.moves == TURNING ? cmd * amp : 0;
    o[50] = k.moves == TURNING ? 0 : heading;
    o[51] = amp;
    memmove(seen[1], seen[0], sizeof seen[0] * 2);
    memcpy(seen[0], g, sizeof g);

    if (learned && k.net) k.net->run(o, out);
    else memset(out, 0, sizeof out);
    for (int i = 0; i < 12; i++) {
      corr[i] += k.alpha * (clampf(out[i], -1.5f, 1.5f) * k.corr[i % 3] - corr[i]);
      const float want = clampf(ref[i] + in * corr[i], k.lo[i % 3], k.hi[i % 3]);
      target[i] += clampf(want - target[i], -k.slew * DT, k.slew * DT);
    }
    phase = fmodf(phase + TAU_F * k.gait.hz * DT, TAU_F);
  }
};

// LIMP: no pulses. The robot can only leave it by getting up from its belly.
enum State : uint8_t { LIMP, GETTING_UP, STANDING, DRIVING, MOVING, LYING_DOWN, RESTING };
// NO_LEGS is only ever said by the head board of the MG996R robot: the other board does not answer.
enum Trouble : uint8_t { FINE, FELL, NO_IMU, LATE, NOT_LEVEL, FLAT, NO_SERVOS, NO_LEGS };

struct Pilot {
  State state = LIMP;
  Trouble trouble = FINE;
  float angle[12];
  int move = -1;            // the move being played
  bool wall = false;        // something ahead stops walking forward
  bool leaving = false;     // the move was cut short and is on its way back to standing
  float idle = 0;           // seconds of standing with nothing to do

  Drive a, b;               // the gait, and the one it hands over to
  bool two = false, fresh = false;
  float mix = 0;
  Motion m;
  int t = 0;
  float gap[12], gapLeft = 0, gapTime = .35f;
  float calm = 0;           // seconds the robot has been level and still
  float rocking = 0;        // seconds it has leaned back with its front feet off the floor
  bool again = false;       // it rocked back: lying down, to get up once more

  // Tuned in simulation, see test/drive.py.
  float ramp = .35f, fade = .25f, restAfter = 60, rockBack = 11 * DEG, rockTime = .1f;

  Pilot() { for (int i = 0; i < 12; i++) angle[i] = HOME[i], gap[i] = 0; }

  bool on(int i) const {
    if (state == LIMP || state == RESTING) return false;
    return !((state == MOVING || state == LYING_DOWN) && m.skill >= 0 && m.resting(i));
  }
  bool limp() const { return state == LIMP || state == RESTING; }
  bool moving() const { return state == DRIVING || state == MOVING || state == GETTING_UP || state == LYING_DOWN; }

  void cut(Trouble why = FINE) { state = LIMP, trouble = why, move = -1, two = false, idle = 0, again = false; }

  // Up from the belly. Only level and still: on its side or back it cannot get up.
  bool rise(const Sense &s) {
    if (!limp() || !s.imu || calm < .4f) { if (limp()) trouble = !s.imu ? NO_IMU : NOT_LEVEL; return false; }
    trouble = FINE, state = GETTING_UP, move = -1, t = 0, again = false;
    m.start(RECOVER);
    for (int i = 0; i < 12; i++) angle[i] = m.target[i];
    return true;
  }
  bool play(int skill) {
    if (state != STANDING || skill < 0 || skill >= SKILL_COUNT || !SKILLS[skill].frames) return false;
    m.start(skill);
    state = MOVING, move = skill, leaving = false, gapLeft = 0, idle = 0, rocking = 0;
    return true;
  }
  // The battery is empty: finish what it does, lie down, stay down.
  void tired() {
    if (limp()) return;
    trouble = FLAT;
    leave();
    if (state == STANDING) rest();
  }
  bool rest() {
    if (state != STANDING) return false;
    m.start(LIE);
    state = LYING_DOWN, move = LIE, gapLeft = 0;
    return true;
  }
  // Cut a move short: jump to the point on its way back to standing that looks like now.
  void leave() {
    if (state != MOVING || leaving) return;
    const Skill &k = SKILLS[m.skill];
    int best = m.t;
    float least = 1e9f, gapNow = 0;
    for (int j = m.t; j < k.frames; j++) {
      // One leg may be anywhere (a raised paw just comes down); the other three carry the robot.
      float leg[4] = {0, 0, 0, 0};
      for (int i = 0; i < 12; i++) leg[i / 3] = fmaxf(leg[i / 3], fabsf(k.table[j][i] * PLAN_UNIT - m.ref[i]));
      int odd = 0;
      for (int i = 1; i < 4; i++) if (leg[i] > leg[odd]) odd = i;
      float far = 0;
      for (int i = 0; i < 4; i++) if (i != odd) far = fmaxf(far, leg[i]);
      far = far < 4 * DEG ? -.0002f * j : far;  // among equals, the one nearest to standing
      if (far < least) least = far, best = j, gapNow = leg[odd];
    }
    leaving = true;
    if (best <= m.t + 5) return;  // already on its way
    gapTime = fmaxf(.35f, gapNow / (60 * DEG));  // a raised paw comes down no faster than this
    for (int i = 0; i < 12; i++) {
      gap[i] = m.ref[i] - k.table[best][i] * PLAN_UNIT;
      m.target[i] -= gap[i];  // so that the sum stays where it is
    }
    m.t = best, gapLeft = 1;
  }

  // Which gait the thumbs mean, and how fast. -1: stand.
  int pick(const Want &w, float &speed, float &turn) const {
    const float f = fabsf(w.fwd), l = fabsf(w.left), r = fabsf(w.turn), dead = DEAD;
    const int now = state == DRIVING ? (two ? b.skill : a.skill) : -1;
    const float keep = now == SIDE ? .8f : now == WALK || now == TROT || now == BACK ? 1.3f : 1;
    turn = 0, speed = 0;
    auto lerp = [&](float v, float lo, float hi, float from = DEAD, float to = 1.f) { return lo + (hi - lo) * clampf((v - from) / (to - from), 0, 1); };
    if (f < dead && l < dead) {
      if (r < dead) return -1;
      speed = copysignf(lerp(r, TURN_V[0], TURN_V[1]), w.turn);
      return TURN;
    }
    turn = r < dead ? 0 : copysignf(lerp(r, .1f, .5f), w.turn);
    if (l > f * keep) { speed = copysignf(lerp(l, SIDE_V[0], SIDE_V[1]), w.left); return SIDE; }
    if (w.fwd < 0) { speed = -lerp(f, BACK_V[0], BACK_V[1]); return BACK; }
    if (wall) return -1;
    // A little to and fro at the gear does not make it change its mind.
    const bool trot = f > GEAR + (now == TROT ? -.05f : now == WALK ? .05f : 0);
    speed = trot ? lerp(f, TROT_V[0], TROT_V[1], GEAR) : lerp(f, WALK_V[0], WALK_V[1], DEAD, GEAR);
    return trot ? TROT : WALK;
  }

  void step(const Want &w, const Sense &s) {
    const bool level = fabsf(s.roll) < 25 * DEG && fabsf(s.pitch) < 25 * DEG;
    const bool quiet = fabsf(s.gyro[0]) + fabsf(s.gyro[1]) + fabsf(s.gyro[2]) < .5f;
    calm = s.imu && level && quiet ? calm + DT : 0;
    if (again && state == RESTING) {  // but never by surprise, in somebody's hands
      if (calm > .6f) rise(s);
      else if ((idle += DT) > 4) again = false;
    }
    if (limp()) return;
    if (!s.imu) return cut(NO_IMU);
    if (fabsf(s.roll) > .5f || fabsf(s.pitch) > .5f) return cut(FELL);  // 28.6 degrees, as in sarama.ino
    const int stop = fabsf(w.fwd) > GEAR ? 400 : 260;  // mm, as in sarama.ino; clear again 60 mm further on
    wall = s.range >= 0 && s.range < stop + (wall ? 60 : 0);

    float speed, turn;
    const int want = trouble == FLAT ? -1 : pick(w, speed, turn);
    switch (state) {
    case GETTING_UP:
      m.learned = w.learned;
      m.step(s.roll, s.pitch, s.gyro);
      for (int i = 0; i < 12; i++) angle[i] = m.target[i];
      if (++t >= 135) stand();  // up after 2.7 s
      break;
    case STANDING:
      idle += DT;
      for (int i = 0; i < 12; i++) angle[i] += clampf(HOME[i] - angle[i], -1.2f * DT, 1.2f * DT);
      if (want >= 0) state = DRIVING, two = false, idle = 0, fresh = true, a.begin(want, angle);
      else if (idle > restAfter) rest();
      break;
    case DRIVING: drive(want, speed, turn, w.learned, s); break;
    case MOVING:
      rocking = tip(s) > rockBack ? rocking + DT : 0;
      if (rocking > rockTime) { lieDown(); break; }
      if (want >= 0) leave();
      follow(s, w.learned && !leaving);
      if (m.done) stand();
      break;
    case LYING_DOWN:
      follow(s, w.learned);
      if (m.t > SKILLS[LIE].off_from + 25) state = RESTING, move = -1;
      break;
    default: break;
    }
  }

private:
  // How much further back the robot leans than its legs say with all feet on the floor.
  float tip(const Sense &s) const {
    float x[2] = {0, 0}, z[2] = {0, 0};  // the lower of the front feet, and of the hind feet
    for (int i = 0; i < 4; i++) {
      const float h = angle[3 * i + 1], k = angle[3 * i + 2], f = SHIN * sinf(k), u = THIGH + SHIN * cosf(k);
      const float r = hypotf(f, u), th = atan2f(f, u) - h;
      if (-r * cosf(th) < z[i / 2]) z[i / 2] = -r * cosf(th), x[i / 2] = (i < 2 ? HIP_X : -HIP_X) + r * sinf(th);
    }
    return atan2f(z[0] - z[1], x[0] - x[1]) - s.pitch;
  }
  // Out of a sit, weak servos (a low battery) cannot push the hind thighs back, and the robot would
  // tip over backwards. It lies down instead, which takes the weight off them, and gets up from there.
  void lieDown() {
    const Skill &k = SKILLS[LIE];
    m.start(LIE);
    m.t = k.off_from > 60 ? k.off_from - 60 : 0;
    gapTime = 1, gapLeft = 1;
    for (int i = 0; i < 12; i++) m.target[i] = k.table[m.t][i] * PLAN_UNIT, gap[i] = angle[i] - m.target[i];
    state = LYING_DOWN, move = LIE, again = true, rocking = 0, idle = 0;
  }
  void stand() { state = STANDING, move = -1, idle = 0; }
  static bool family(int k) { return k == TROT || k == BACK || k == SIDE || k == TURN; }  // diagonal pairs
  void follow(const Sense &s, bool learned) {
    m.learned = learned;
    m.step(s.roll, s.pitch, s.gyro);
    gapLeft = fmaxf(0, gapLeft - DT / gapTime);
    const float g = ease(gapLeft);
    for (int i = 0; i < 12; i++) go(i, m.target[i] + g * gap[i]);
  }
  // No servo is ever asked to move faster than in training (6 rad/s), hand-overs included.
  void go(int i, float to) { angle[i] += clampf(to - angle[i], -6 * DT, 6 * DT); }
  void drive(int want, float speed, float turn, bool learned, const Sense &s) {
    if (two) {  // handing over: both gaits walk, one fades into the other
      const bool same = want == b.skill;
      a.step(s, a.cmd, a.steer, true, ramp, learned);
      b.step(s, same ? speed : b.cmd, same ? turn : b.steer, true, ramp, learned);
      mix = fminf(1, mix + DT / fade);
      const float g = ease(mix);
      for (int i = 0; i < 12; i++) go(i, a.target[i] + g * (b.target[i] - a.target[i]));
      if (mix >= 1) a = b, two = false;
      return;
    }
    // A thumb on its way to a full push passes the walk; before the first step is taken, just switch.
    if (want >= 0 && want != a.skill && a.u < .3f && fresh) a.begin(want, angle);
    fresh = fresh && a.u < .3f;
    const bool same = want == a.skill;
    if (want >= 0 && !same && family(want) && family(a.skill) && a.u > .3f) {
      b.follow(want, a);
      b.cmd = speed * .3f;
      two = true, mix = 0;
    }
    a.step(s, same ? speed : a.cmd, same ? turn : 0, same, ramp, learned);
    for (int i = 0; i < 12; i++) go(i, a.target[i]);
    if (a.still()) {
      if (want >= 0) a.begin(want, angle), fresh = true;
      else stand();
    }
  }
};
}  // namespace sarama
