# SPDX-License-Identifier: GPL-3.0-only
"""Environment version 8: a planned motion plus a small learned correction, on sensors the
real robot has.

Up to version 7 each policy chose all twelve joint angles itself and saw things sarama
cannot measure (body height and speed, true joint angles). The wave it found rocked the
whole body to lift the paw. Version 8 changes four things:

1. motions.py plans the movement (feet, body, paw). The policy adds a correction of a few
   degrees, low-pass filtered, so the motion stays smooth whatever it learns.
2. The policy sees only what the ESP32 has: gravity direction and turn rate from the
   GY-521, the heading summed from its gyro, its own clock and the angles it commanded.
   MG90S servos report nothing back, so true joint angles are not in there. The critic,
   which exists only during training, still sees everything.
3. The simulated servos and sensors are worse, like the real ones: up to 0.5 degrees of
   dead band, up to 20 ms of delay, zero errors, a badly levelled and noisy IMU.
4. Every skill stays inside the firmware's soft joint limits.

RefEnv is returned by envs.BatchEnv for version 8 and up, so every other script works unchanged.
"""
import hashlib
from dataclasses import replace
from pathlib import Path

import numpy as np

import motions as M
from robots import MG996, WEIGHTS, R as BOT
from envs import (CONTACT_EPS, DT, HOME, KD, KP, SKILLS, SOFT_HI, SOFT_LO, STAND_Z, SUBSTEPS, BatchEnv, Skill,
                  quat_to_mat)

ACTOR_DIM = 52  # what the policy sees (and what the robot must provide)
CRITIC_DIM = 90  # the policy's inputs plus the simulator's truth

# Reward weights per 20 ms step. att: roll and pitch as planned; wob: turning that was not
# planned (rad/s)^2; slip: planted toes sliding (m/s)^2; corr: size of the correction.
_EMOTE = dict(att=1.0, att_fine=1.0, yaw=0.5, pos=1.0, hgt=1.0, contact=1.0, paw=1.0, wob=-3.0, lin=-30.0,
              slip=-10.0, corr=-0.01, jitter=-20.0, rate=-1.0, alive=0.2, fall=-10.0, body_contact=-0.5)
_GAIT = dict(track_vx=1.0, track_avg=1.5, track_vy=0.5, heading=1.0, heading_fine=1.0, hold_yaw=0.3, att=0.7, att_fine=0.8,
             hgt=0.7, contact=2.0, wob=-0.6, vz=-30.0, slip=-4.0, corr=-0.01, jitter=-15.0, rate=-0.5,
             torque=-0.004, alive=0.2, fall=-8.0, body_contact=-0.5)


def _g(**kw):
    w = dict(_GAIT)
    w.update(kw)
    return {k: v for k, v in w.items() if v}


def _s(name, **kw):
    """The skill as before, with version 8's settings."""
    old = SKILLS[name]
    base = dict(name=name, title=old.title, episode_s=old.episode_s, reset="stand", cmd=old.cmd,
                cmd_sign=old.cmd_sign, min_speed=old.min_speed, fixed_roll=old.fixed_roll, slew=6.0,
                firmware_limits=True, heading_obs=name in ("walk", "trot", "back", "side"))
    base.update(kw)
    return Skill(**base)


# corr: how far the policy may move each joint from the plan (rad for A, H, K at action 1);
# alpha: share of a new correction that takes effect each step (1 = no filter).
CORR = dict(gait=((0.06, 0.09, 0.12), 0.35), emote=((0.04, 0.05, 0.06), 0.15),
            balance=((0.16, 0.30, 0.45), 0.45), recover=((0.10, 0.17, 0.26), 0.25))
CORR_8 = dict(CORR, recover=((0.30, 0.50, 0.80), 0.40))  # version 8 just said "stand" and learned the rest
SKILLS8 = {s.name: s for s in [
    _s("walk", cmd=(0.04, 0.08), w=_g()),
    _s("trot", cmd=(0.08, 0.135), w=_g()),
    _s("back", cmd=(-0.09, -0.04), w=_g()),
    _s("side", cmd=(0.02, 0.06), w=_g(track_vx=0, track_vy=0, track_side=1.5, hold_vx=0.7, on_line=0.7)),
    _s("turn", cmd=(0.5, 1.0), w=_g(track_vx=0, track_vy=0, heading=0, heading_fine=0, hold_yaw=0,
                                    track_wz=2.0, on_spot=1.0)),
    _s("balance", push=(1.4, 2.4, 0.6, 1.1),
       # No reward for standing tall: v20 learned to straighten the legs that sag under the
       # weight, stood 4 mm higher than the plan and fell more often than the plan alone.
       w=dict(alive=1.0, att=0.7, tilt=-2.0, wob=-0.05, settle=-1.0, corr=-0.05, jitter=-4.0,
              rate=-2.0, torque=-0.004, fall=-10.0, body_contact=-0.5)),
    # Paid for following the plan, not for being tall: paid for height, it learned to skip the
    # folding and snap upright in half a second, which scored well and looked frantic.
    _s("recover", reset="drop", terminate_on_fall=False, episode_s=5.0, slew=2.0,
       w=dict(upright=2.0, att=1.0, hgt=1.0, plan_pose=1.0, plan_fine=1.0, spin=-0.02,
              corr=-0.03, jitter=-10.0, rate=-2.0, torque=-0.004)),
    # Sitting and lying down rest on the folded knees, so that contact costs nothing there.
    *[_s(k, pose=SKILLS[k].pose, paw=SKILLS[k].paw, episode_s=e.total, slew=4.5,
         w={t: v for t, v in _EMOTE.items() if t != "body_contact" or k not in ("sit", "wave", "shake", "lie")})
      for k, e in M.EMOTES.items()],
]}


if MG996:  # longer legs and stronger servos: the speeds this robot can plan without hitting its servo speed limit
    for _k, _v in dict(walk=(0.05, 0.11), trot=(0.10, 0.20), back=(-0.13, -0.05), side=(0.03, 0.08), turn=(0.5, 1.2)).items():
        SKILLS8[_k].cmd = _v

STEER = (0.1, 0.5)  # rad/s, as control/core/pilot.h asks for
STEER_MORE = BOT.steer_more  # how much more than the gait's yaw_max a curve may ask the feet for
LEVEL = np.radians(25)

CACHE = Path(__file__).resolve().parent / "cache"


def nominal(skill, plan):
    """What the body really does when an average robot plays the plan with no correction.

    Servos are springs: under load every joint gives a little, so the body sits a few mm
    lower and leans a few degrees more than the geometry says. The policy is asked to keep
    each randomised robot on this motion, not on the ideal one no robot follows.
    Emotes: body pose (T+1, 6), short wobbles smoothed out. Gaits: the mean height offset.
    """
    key = hashlib.sha1(repr((skill, plan, "2") + (("mg996",) if MG996 else ()) + ((WEIGHTS.read_text(),) if BOT.clip else ())).encode()).hexdigest()[:16]
    path = CACHE / f"plan-{skill}-{key}.npy"
    if path.exists():
        return np.load(path)
    RefEnv.ideal = True  # this robot is the one that finds out how much the plan sags
    env = RefEnv([skill], seed=1, randomize=False, curriculum=False, version=8)
    RefEnv.ideal = False
    env.yaw0[:] = 0
    env.qpos[:, 3:7], env.qpos[:, 7:], env.target[:] = [1, 0, 0, 0], HOME, HOME
    env.phase[:] = 0
    if skill in M.GAITS:
        env.g = M.gait_arrays([plan])
        env.cmd[:] = np.mean(SKILLS8[skill].cmd)
    else:
        env.set_emote([0], plan, ideal=True)
    env._plan()
    rows, ideal = [np.zeros(6)], [np.zeros(6)]
    for _ in range(env.episode_steps[0] - 1):
        env.step(np.zeros((1, 12)))
        s = env._state()
        rows.append(np.array([env.qpos[0, 0] - env.origin[0, 0], env.qpos[0, 1] - env.origin[0, 1], s["z"][0] - STAND_Z,
                              np.arctan2(s["R"][0, 2, 1], s["R"][0, 2, 2]), s["nose_up"][0], s["yaw_rel"][0]]))
        ideal.append(env.ref_b[0].copy())
    rows, ideal = np.array(rows), np.array(ideal)
    if skill in M.GAITS:
        out = np.array(rows[100:300, 2].mean())
    else:
        dev = rows - ideal
        w = np.hanning(17)
        pad = np.pad(dev, ((8, 8), (0, 0)), mode="edge")
        out = ideal + np.stack([np.convolve(pad[:, k], w / w.sum(), "valid") for k in range(6)], 1)
        out = np.concatenate([out, out[-1:]])
    CACHE.mkdir(exist_ok=True)
    tmp = path.with_suffix(f".{id(env)}.tmp.npy")
    np.save(tmp, out)
    tmp.replace(path)
    return out


class RefEnv(BatchEnv):
    play = None  # (n, 12) joint targets to use instead of plan + correction (robot_export.py)
    ideal = False  # True: targets are the geometry's, for tuning a plan (motion_search.py)

    def _configs(self, skills, version):
        return [replace(SKILLS8[s], slew=6.0) if s == "recover" and version < 9 else SKILLS8[s] for s in skills]

    def _setup(self):
        """Called once by BatchEnv.__init__, before the first reset."""
        n, r = self.n, self.rng
        names = np.array([c.name for c in self.cfg])
        self.is_emote = np.array([c.pose != "" for c in self.cfg])
        self.is_gait = np.array([c.name in M.GAITS for c in self.cfg])
        self.fixed_roll = np.array([c.fixed_roll for c in self.cfg])
        self.turn = names == "turn"
        self.side = names == "side"
        self.free = ~self.is_emote & ~self.is_gait  # balance, recover: the plan is to stand
        kind = [("emote" if c.pose else "gait" if c.name in M.GAITS else c.name) for c in self.cfg]
        corr = CORR if self.version >= 9 else CORR_8
        self.corr_scale = np.array([np.tile(corr[k][0], 4) for k in kind])
        self.alpha = np.array([corr[k][1] for k in kind])[:, None]
        g = [M.GAITS.get(c.name, M.GAITS["walk"]) for c in self.cfg]
        self.g = M.gait_arrays(g)
        self.clock_hz = np.where(self.is_gait, self.g["hz"], 0.0)
        self.gait_z = np.zeros(n)
        for s in set(names[self.is_gait]):
            self.gait_z[names == s] = -M.GAITS[s].drop if self.ideal else nominal(s, M.GAITS[s])
        T = self.episode_steps.max() + 2
        self.tab_q = np.tile(HOME, (n, T, 1))
        self.tab_b = np.zeros((n, T, 6))
        self.tab_down = np.ones((n, T, 4), bool)
        self.tab_off = np.zeros((n, T, 12), bool)  # servos the plan switches off
        # Balancing is done from a braced stance, reached within 0.6 s (the first push comes
        # after 1.4 s).
        self.stance_q = np.tile(HOME, (n, 1))
        self.stance_q[names == "balance"] = np.clip(M.brace(), SOFT_LO, SOFT_HI)
        u = M.ease(np.arange(T) * DT / M.BRACE_S)
        for i in np.where(names == "balance")[0]:
            self.tab_q[i] = HOME + u[:, None] * (self.stance_q[i] - HOME)
            self.tab_b[i, :, 2] = M.BRACE_Z * u
        self.folds = (names == "recover") & (self.version >= 9)
        self.tab_q[self.folds], self.tab_b[self.folds] = M.get_up(np.arange(T) * DT, HOME)
        self.hold = np.zeros((n, 2), int)
        self.has_paw = np.array([c.paw >= 0 for c in self.cfg])
        for s in set(names[self.is_emote]):
            self.set_emote(np.where(names == s)[0], M.EMOTES[s], ideal=self.ideal)
        self.corr = np.zeros((n, 12))
        self.corr1 = np.zeros((n, 12))  # one and two steps back
        self.corr2 = np.zeros((n, 12))
        self.toe_xy = np.zeros((n, 4, 2))
        self.g_old = np.zeros((n, 3, 3))  # gravity direction seen 20, 40 and 60 ms ago
        self.fr = np.full(n, 0.88)
        self.dead = np.zeros((n, 12))
        self.delay = np.zeros((n, 1))
        self.imu_tilt = np.zeros((n, 2))
        self.gyro_bias = np.zeros((n, 3))
        self.head_err = np.zeros(n)
        # A curve: the turn rate asked for now and soon, and the heading it has led to so far.
        self.steer, self.steer_to, self.course = np.zeros(n), np.zeros(n), np.zeros(n)
        self.bends = self.is_gait & ~self.turn & (self.version >= 10) & self.curriculum
        if self.drop.any() and self.version >= 10:  # the firmware refuses to get up from more tilt than this
            up = quat_to_mat(self.lying[:, 3:7])[:, 2]
            level = (np.abs(np.arctan2(up[:, 1], up[:, 2])) < LEVEL) & (np.abs(np.arcsin(np.clip(up[:, 0], -1, 1))) < LEVEL)
            self.lying = self.lying[level]
        # Seated, the hind legs rest on their knees and the toes may hover a few mm.
        self.toe_eps = np.full((n, 4), CONTACT_EPS)
        self.toe_eps[np.ix_(np.isin(names, ["sit", "wave", "shake"]), [2, 3])] = 0.008
        if BOT.name == "mg996":  # lying, its hind servos are off and the legs roll onto the knees: the toes hover up to 14 mm
            self.toe_eps[np.ix_(np.isin(names, ["lie"]), [2, 3])] = 0.016
        self.first_reset = True
        self.midway = np.zeros(n, bool)
        self.ep_wob = np.zeros(n)
        self.ep_dev = np.zeros(n)
        self.v_err = np.zeros(n)  # speed minus asked speed, averaged over about half a second
        self.ep_track = np.zeros(n)
        if self.randomize:  # where the weight sits, fixed per robot (dog.py: +-4 mm)
            base = np.where(self.is_base)[0]
            ids = np.unique(self.m.geom_bodyid[base])
            self.m.body_ipos[ids, 0] += r.uniform(-0.004, 0.004, n)
            self.m.body_ipos[ids, 1] += r.uniform(-0.003, 0.003, n)

    def set_emote(self, idx, emote, ideal=False):
        """Give robots idx this emote. ideal: aim for the geometry's body pose, not the
        sagging one (nominal() itself needs that, and so does motion_search.py)."""
        q, b, down = M.emote_table(emote)
        if not ideal:
            b = nominal(self.cfg[np.atleast_1d(idx)[0]].name, emote)
        L = min(len(q), self.tab_q.shape[1])
        for i in np.atleast_1d(idx):
            self.tab_q[i, :L], self.tab_b[i, :L], self.tab_down[i, :L] = q[:L], b[:L], down[:L]
            self.tab_q[i, L:], self.tab_b[i, L:], self.tab_down[i, L:] = q[L - 1], b[L - 1], down[L - 1]
            self.hold[i] = [round(v / DT) for v in emote.hold]
            self.tab_off[i] = False
            if emote.relax:
                t0, t1, joints = emote.relax
                self.tab_off[i, round(t0 / DT):round(t1 / DT), list(joints)] = True

    # ---------------------------------------------------------------- resets
    def reset(self, idx):
        super().reset(idx)
        if len(idx) == 0:
            return
        r, k = self.rng, len(idx)
        self.phase[idx] = r.uniform(0, 2 * np.pi, k)
        for a in (self.corr, self.corr1, self.corr2):
            a[idx] = 0
        for a in (self.v_err, self.ep_wob, self.ep_dev, self.ep_track, self.head_err, self.steer, self.course):
            a[idx] = 0
        # Lying robots start with their servos holding the pose they lie in; the correction
        # then carries them toward standing.
        drop = idx[self.drop[idx]]
        self.corr[drop] = self.qpos[drop, 7:] - HOME
        self.corr1[drop] = self.corr2[drop] = self.corr[drop]
        # From version 9 the first command is the folded pose, wherever the legs are.
        fold = idx[self.folds[idx]]
        for a in (self.corr, self.corr1, self.corr2):
            a[fold] = 0
        for a in (self.target, self.tg_prev, self.tg_prev2):
            a[fold] = M.FOLD
        if self.randomize:
            # The ranges of sim/dog.py rollout(), plus what cheap servos and IMUs add.
            self.tau[idx] = r.uniform(*BOT.tau_rng, (k, 12))
            self.speed[idx] = r.uniform(*BOT.speed_rng, (k, 12))
            self.bias[idx] = r.uniform(-BOT.bias, BOT.bias, (k, 12))
            self.dead[idx] = r.uniform(0, BOT.dead, (k, 12))
            self.delay[idx, 0] = r.uniform(0, SUBSTEPS, k).round()
            self.imu_tilt[idx] = r.uniform(-0.015, 0.015, (k, 2))
            self.gyro_bias[idx] = r.uniform(-0.004, 0.004, (k, 3))
            self.fr[idx] = r.uniform(0.48, 1.1, k)
            if self.curriculum:
                # Training only: four robots in ten are worse than the scored ones, like a
                # robot on a tired battery with badly fitted horns on a slick floor (faults.py).
                bad = idx[r.random(k) < 0.4]
                j = len(bad)
                # A tired battery weakens all twelve servos together, not one here and there.
                self.tau[bad] = r.uniform(*BOT.tau_bad, (j, 1)) * r.uniform(0.92, 1.08, (j, 12))
                self.bias[bad] = r.uniform(-BOT.bias_bad, BOT.bias_bad, (j, 12))
                self.dead[bad] = r.uniform(0, BOT.dead_bad, (j, 12))
                self.fr[bad] = r.uniform(0.35, 1.1, j)
            gi = self.robot_geoms[np.isin(self.geom_robot[self.robot_geoms], idx)]
            self.m.geom_friction[gi, 0] = self.fr[self.geom_robot[gi]]
        self.midway[idx] = False
        self._bend(idx)
        if self.curriculum:
            self._start_anywhere(idx)
        self.first_reset = False
        R = quat_to_mat(self.qpos[idx, 3:7])
        self.g_old[idx] = -R[:, None, 2, :]
        self._plan(idx)
        self.toe_xy[idx] = np.nan

    def _bend(self, idx):
        """Training only: half of the gait episodes are curves, like a thumb on the right stick."""
        r, k = self.rng, len(idx)
        want = r.uniform(*STEER, k) * r.choice([-1.0, 1.0], k) * (r.random(k) < 0.5)
        self.steer_to[idx] = np.where(self.bends[idx], want, 0)

    def _start_anywhere(self, idx):
        """Training only: 40% of emote episodes start part-way through the plan, in its pose,
        so getting up is practised as often as sitting down. The very first episodes of the
        other skills start with a random clock, so the robots do not all finish together."""
        r = self.rng
        if self.first_reset:
            rest = idx[~self.is_emote[idx]]
            self.t[rest] = (r.random(len(rest)) * 0.9 * self.episode_steps[rest]).astype(int)
            self.midway[rest] = True
        share = 1.0 if self.first_reset else 0.4
        e = idx[self.is_emote[idx] & (r.random(len(idx)) < share)]
        if len(e) == 0:
            return
        t = (r.random(len(e)) * 0.85 * self.episode_steps[e]).astype(int)
        q, b, y = self.tab_q[e, t], self.tab_b[e, t], self.yaw0[e]
        self.t[e] = t
        self.midway[e] = True
        self.qpos[e, 0] = self.origin[e, 0] + np.cos(y) * b[:, 0] - np.sin(y) * b[:, 1]
        self.qpos[e, 1] = self.origin[e, 1] + np.sin(y) * b[:, 0] + np.cos(y) * b[:, 1]
        self.qpos[e, 2] = STAND_Z + b[:, 2] + 0.001
        cr, sr = np.cos(b[:, 3] / 2), np.sin(b[:, 3] / 2)
        cp, sp = np.cos(-b[:, 4] / 2), np.sin(-b[:, 4] / 2)
        cy, sy = np.cos((y + b[:, 5]) / 2), np.sin((y + b[:, 5]) / 2)
        self.qpos[e, 3:7] = np.stack([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                                      cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy], 1)
        self.qpos[e, 7:] = q
        for a in (self.target, self.tg_prev, self.tg_prev2):
            a[e] = q

    def _state(self):
        s = super()._state()
        s["contact"] = s["toe_z"] < self.toe_eps
        s["yaw_rel"] = s["yaw_rel"] - self.course  # against the heading it should have by now
        return s

    # ------------------------------------------------------------------ plan
    def _amp(self):
        """Stride size: grows from standing at the start and shrinks to a stop at the end."""
        t, end = self.t * DT, self.episode_steps * DT
        ramp = self.g["ramp"]
        return M.ease(t / ramp) * M.ease((end - 0.3 - t) / ramp)

    def _plan(self, idx=None):
        """Joint angles, body pose and planted feet planned for the coming 20 ms."""
        n = self.n
        k = np.minimum(self.t + 1, self.tab_q.shape[1] - 1)
        row = np.arange(n)
        q, body, down = self.tab_q[row, k].copy(), self.tab_b[row, k].copy(), self.tab_down[row, k].copy()
        self.amp = np.where(self.is_gait, self._amp(), 0.0)
        if self.is_gait.any():
            g = np.where(self.is_gait)[0]
            yaw = self._yaw() + self.head_err
            most = self.g["yaw_max"] + STEER_MORE * np.abs(self.steer)  # feet slide in a curve
            wz = np.where(self.turn, self.cmd, np.clip(self.steer - self.g["yaw_p"] * yaw, -most, most))
            vx = np.where(self.turn | self.side, 0, self.cmd)
            vy = np.where(self.side, self.cmd, 0)
            sub = {a: v[g] for a, v in self.g.items()}
            q[g], down[g] = M.gait_ref(sub, self.phase[g] / (2 * np.pi), vx[g], vy[g], wz[g], self.amp[g],
                                       self.fixed_roll[g])
            still = self.amp[g] < 0.02
            down[g[still]] = True
            body[g, 2] = self.gait_z[g]  # and level: nose is a trim, not a wanted lean
            # Stand at the gait's own height, reached from HOME as the stride grows.
            b = M.ease(self.t[g] * DT / 0.4)[:, None]
            q[g] = HOME + b * (q[g] - HOME)
            body[g, 2] *= b[:, 0]
        lo, hi = (self.lo, self.hi)
        self.ref_q, self.ref_b, self.ref_down = np.clip(q, lo, hi), body, down
        k2 = np.minimum(k + 1, self.tab_q.shape[1] - 1)
        self.ref_db = np.where(self.is_emote[:, None], (self.tab_b[row, k2] - self.tab_b[row, np.maximum(k - 1, 0)]) / (2 * DT), 0.0)
        self.ref_paw = M.leg_fk(self.ref_q)[row, self.paw_idx]

    def _yaw(self):
        w, x, y, z = self.qpos[:, 3:7].T
        yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) - self.yaw0 - self.course
        return (yaw + np.pi) % (2 * np.pi) - np.pi

    # ----------------------------------------------------------- observation
    def obs(self, s=None):
        s = s or self._state()
        n, r = self.n, self.rng
        noise = 1.0 if self.randomize else 0.0
        g = s["g"].copy()
        g[:, 0] += self.imu_tilt[:, 0] + noise * r.normal(0, 0.006, n)
        g[:, 1] += self.imu_tilt[:, 1] + noise * r.normal(0, 0.006, n)
        gyro = s["wb"] + self.gyro_bias + noise * r.normal(0, 0.03, (n, 3))
        gyro[:, 2] -= self.steer  # a turn that was asked for is no error
        # How far through its emote the robot is. Gaits and balancing go on for as long as
        # the robot is told to, so they do not see where the simulated episode ends.
        prog = np.where(self.is_emote, self.t / self.episode_steps, 0.0)
        clock = np.where(self.is_gait, self.phase, 2 * np.pi * prog)
        aux = np.zeros((n, 6))
        aux[:, 0], aux[:, 1] = np.sin(clock), np.cos(clock)
        aux[:, 2] = np.where(self.turn, 0, self.cmd * 5) * self.amp
        aux[:, 3] = np.where(self.turn, self.cmd, 0) * self.amp
        aux[:, 4] = np.where(self.turn | self.free, 0, s["yaw_rel"] + self.head_err)
        aux[:, 5] = self.amp
        seen = np.concatenate(
            [g, gyro * 0.25, self.g_old[:, 2], prog[:, None], self.target - HOME, self.ref_q - HOME,
             self.corr / self.corr_scale, aux], 1)
        truth = np.concatenate(
            [s["vb"] * 2, (s["z"] - STAND_Z - self.ref_b[:, 2])[:, None] * 10, s["j"] - self.ref_q, s["jd"] * 0.05,
             s["contact"], s["g"], (self.fr - 0.8)[:, None], (self.qpos[:, 0:2] - self.origin[:, :2] - self.ref_b[:, :2]) * 10], 1)
        self.g_old = np.concatenate([g[:, None], self.g_old[:, :2]], 1)
        return np.concatenate([seen, truth], 1).astype(np.float32)

    # --------------------------------------------------------------- rewards
    def _terms(self, s, a, fell, ev):
        g, vb, wb, z = s["g"], s["vb"], s["wb"], s["z"]
        up, b = s["up"], self.ref_b
        roll = np.arctan2(s["R"][:, 2, 1], s["R"][:, 2, 2])
        att = (roll - b[:, 3]) ** 2 + (s["nose_up"] - b[:, 4]) ** 2
        yaw_goal = np.where(self.is_emote, b[:, 5], 0.0)
        cy, sy = np.cos(self.yaw0), np.sin(self.yaw0)
        dx, dy = (self.qpos[:, 0:2] - self.origin[:, :2]).T
        fwd, left = cy * dx + sy * dy, -sy * dx + cy * dy  # along and across the start heading
        off = (fwd - b[:, 0]) ** 2 + (left - b[:, 1]) ** 2
        # Planned turning: roll, pitch and yaw rates of the planned body pose (small angles).
        wref = np.stack([self.ref_db[:, 3], -self.ref_db[:, 4], self.ref_db[:, 5]], 1)
        dw = (wb - wref) ** 2
        wob = dw[:, 0] + dw[:, 1] + np.where(self.is_emote, dw[:, 2], 0)
        vw = self.qvel[:, 0:3]
        cy, sy = np.cos(self.yaw0 + self.course), np.sin(self.yaw0 + self.course)
        vf, vl = cy * vw[:, 0] + sy * vw[:, 1], -sy * vw[:, 0] + cy * vw[:, 1]
        lin = (vf - self.ref_db[:, 0]) ** 2 + (vl - self.ref_db[:, 1]) ** 2 + (vw[:, 2] - self.ref_db[:, 2]) ** 2
        toe_xy = self.d.geom_xpos[self.toe][:, :, :2].copy()
        v_toe = np.nan_to_num((toe_xy - self.toe_xy) / DT)
        self.toe_xy = toe_xy
        planted = self.ref_down & s["contact"]
        slip = np.sum(np.minimum(np.sum(v_toe ** 2, 2), 0.25) * planted, 1)
        paw = M.leg_fk(s["j"])[np.arange(self.n), self.paw_idx]
        paw_err = np.sum((paw - self.ref_paw) ** 2, 1)
        dpose = np.sum((s["j"] - self.stance_q) ** 2, 1)
        cmd = self.cmd * self.amp
        v = np.where(self.turn, wb[:, 2], np.where(self.side, vl, vf))
        self.v_err += 0.04 * (v - cmd - self.v_err)
        dplan = np.sum((s["j"] - self.ref_q) ** 2, 1)
        d1, d0 = self.corr - self.corr1, self.corr1 - self.corr2
        T = dict(
            att=np.exp(-att / 0.05 ** 2), att_fine=np.exp(-att / 0.015 ** 2),
            yaw=np.exp(-((s["yaw_rel"] - yaw_goal) / 0.05) ** 2),
            pos=np.exp(-off / 0.008 ** 2), hgt=np.exp(-((z - STAND_Z - b[:, 2]) / 0.005) ** 2),
            contact=np.mean(s["contact"] == self.ref_down, 1),
            paw=np.where(self.has_paw, np.exp(-paw_err / 0.008 ** 2), 1.0),
            wob=wob, lin=lin, slip=slip, vz=vb[:, 2] ** 2,
            corr=np.sum((self.corr / self.corr_scale) ** 2, 1),
            jitter=np.sum((d1 - d0) ** 2, 1), rate=np.sum(d1 ** 2, 1),
            torque=np.sum((self.ctrl / self.tau) ** 2, 1),
            alive=np.ones(self.n), fall=fell.astype(float), body_contact=np.minimum(s["nontoe"], 4),
            track_vx=np.exp(-((vb[:, 0] - cmd) ** 2) / 0.0015), track_vy=np.exp(-(vb[:, 1] ** 2) / 0.0015),
            track_side=np.exp(-((vb[:, 1] - cmd) ** 2) / 0.0005), hold_vx=np.exp(-(vb[:, 0] ** 2) / 0.0005),
            # The instant speed swings within a stride, so its reward has to be loose, and the
            # v18 walk used that to go 46% too fast. This one holds the average.
            track_avg=np.exp(-((self.v_err / np.where(self.turn, 0.10, 0.012)) ** 2)),
            track_wz=np.exp(-((wb[:, 2] - cmd) ** 2) / 0.12), hold_yaw=np.exp(-((wb[:, 2] - self.steer) ** 2) / 0.2),
            heading=np.exp(-((s["yaw_rel"] / 0.25) ** 2)), heading_fine=np.exp(-((s["yaw_rel"] / 0.08) ** 2)),
            on_spot=np.exp(-(fwd ** 2 + left ** 2) / 0.03 ** 2), on_line=np.where(self.course == 0, np.exp(-((fwd / 0.03) ** 2)), 0.5),
            tilt=g[:, 0] ** 2 + g[:, 1] ** 2, settle=vb[:, 0] ** 2 + vb[:, 1] ** 2,
            stance=np.exp(-dpose / 0.5), upright=(up + 1) / 2,
            plan_pose=np.exp(-dplan / 0.3) * (up > 0.75), plan_fine=np.exp(-dplan / 0.03) * (up > 0.95),
            spin=np.sum(wb ** 2, 1),
        )
        # How closely the emote follows its plan, over the judged part.
        win = self.is_emote & (self.t >= self.hold[:, 0]) & (self.t < self.hold[:, 1])
        self.ep_wob += win * (dw.sum(1))
        self.ep_dev = np.maximum(self.ep_dev, win * np.sqrt(att))
        ok = (np.sqrt(att) < np.radians(3)) & (s["contact"] | ~self.ref_down).all(1) & (~self.has_paw | (paw_err < 0.012 ** 2))
        self.ep_track += win * ok
        M_ = np.stack([T[t] for t in self.terms], 1)
        return np.sum(M_ * self.W, 1)

    # ------------------------------------------------------------------ step
    def step(self, a):
        a = np.clip(a, -1.5, 1.5)
        self.corr2, self.corr1 = self.corr1, self.corr
        self.corr = self.corr + self.alpha * (a * self.corr_scale - self.corr)
        cmd = np.clip(self.ref_q + self.corr, self.lo, self.hi) if self.play is None else self.play
        target = self.target + np.clip(cmd - self.target, -self.slew_step, self.slew_step)
        old = self.target
        self.tg_prev2, self.tg_prev, self.target = self.tg_prev, old, target
        if self.has_push.any():
            tsec = self.t * DT
            idx = np.where(self.has_push & (tsec >= self.next_push))[0]
            if len(idx):
                ang = self.rng.uniform(0, 2 * np.pi, len(idx))
                p = np.array([self.push_cfg[i] for i in idx])
                sp = self.rng.uniform(p[:, 2], p[:, 3])
                if self.curriculum:  # training only: half the shoves up to 1.5 times as hard as the scored ones
                    sp *= np.where(self.rng.random(len(sp)) < 0.5, self.rng.uniform(1, 1.5, len(sp)), 1)
                self.qvel[idx, 0] += sp * np.cos(ang)
                self.qvel[idx, 1] += sp * np.sin(ang)
                self.next_push[idx] = tsec[idx] + self.rng.uniform(p[:, 0], p[:, 1])
        off = self.tab_off[np.arange(self.n), self.t]
        strength = np.where(off, 1e-4, self.tau)
        if BOT.tick:  # what the pulse generator can say, not what was asked of it
            old, target = (HOME + np.round((q - HOME) / BOT.tick) * BOT.tick for q in (old, target))
        for k in range(SUBSTEPS):
            vv = self.qvel[:, 6:]
            err = np.where(k < self.delay, old, target) + self.bias - self.qpos[:, 7:]
            err = np.sign(err) * np.maximum(np.abs(err) - self.dead, 0)
            self.ctrl[:] = np.clip(np.clip(KP * err - KD * vv, strength * (-1 - vv / self.speed),
                                           strength * (1 - vv / self.speed)), -strength, strength)
            self._mj_step()
        self.t += 1
        self.phase = (self.phase + 2 * np.pi * self.clock_hz * DT) % (2 * np.pi)
        self.head_err += self.gyro_bias[:, 2] * DT
        if self.bends.any():
            self.steer += np.clip(self.steer_to * (self._amp() > 0.02) - self.steer, -2.5 * DT, 2.5 * DT)
            self.course += self.steer * DT
            self.midway |= self.steer != 0  # a curve is not scored as a straight line
            i = np.where(self.bends & (self.course != 0) & (self.rng.random(self.n) < DT / 3))[0]
            if len(i):
                self._bend(i)
        s = self._state()
        fell = (s["up"] < 0.6) | (s["z"] < BOT.low) | s["base_hit"]
        fell_term = fell & self.term_on_fall
        r = self._terms(s, a, fell_term, None)
        self.last_a = self.corr / self.corr_scale
        win = self.is_emote & (self.t >= self.hold[:, 0]) & (self.t < self.hold[:, 1])
        if win.any():
            _, val = self._pose_check(s)
            self.ep_metric += win * val
            pz = self._swing_value(s)
            self.ep_pmin = np.where(win, np.minimum(self.ep_pmin, pz), self.ep_pmin)
            self.ep_pmax = np.where(win, np.maximum(self.ep_pmax, pz), self.ep_pmax)
        self.ep_ret += r
        self.ep_x = self.qpos[:, 0] - self.origin[:, 0]
        self.ep_y = self.qpos[:, 1] - self.origin[:, 1]
        self.ep_yaw += s["wb"][:, 2] * DT
        self.ep_fell |= fell
        timeout = self.t >= self.episode_steps
        done = fell_term | timeout
        info = []
        if done.any():
            idx = np.where(done)[0]
            for i in idx:
                if not self.midway[i]:  # practice starts are not counted
                    info.append(self._episode_summary(i, s, fell_term[i]))
            self.reset(idx)
            s = self._state()
        self._plan()
        # A tenth of the reward keeps the critic's targets near 50 rather than 500.
        return self.obs(s), (0.1 * r).astype(np.float32), done, timeout & ~fell_term, info

    def _episode_summary(self, i, s, fell):
        c = self.cfg[i]
        self.hold_steps[i] = max(self.hold[i, 1] - self.hold[i, 0], 1) if c.pose else 0
        name, ret, dur, metric, ok, extra = super()._episode_summary(i, s, fell)
        if c.pose:
            # An emote counts when it follows its plan (body within 3 degrees, the right feet
            # down, the paw within 12 mm) for 90% of the judged part, without wobbling, and
            # the robot is back standing at the end.
            n = self.hold_steps[i]
            extra["hold"] = float(self.ep_track[i] / n)
            extra["wobble_dps"] = float(np.degrees(np.sqrt(self.ep_wob[i] / n)))
            extra["lean_err_deg"] = float(np.degrees(self.ep_dev[i]))
            stood = s["up"][i] > 0.995 and abs(s["z"][i] - STAND_Z) < 0.008
            ok = bool(not fell and extra["hold"] >= 0.9 and extra["wobble_dps"] < 12 and stood)
        elif self.is_gait[i]:
            # Speed error over the whole episode, against the command with its ramps.
            T = self.episode_steps[i]
            t = np.arange(T) * DT
            amp = M.ease(t / self.g["ramp"][i]) * M.ease((T * DT - 0.3 - t) / self.g["ramp"][i])
            extra["speed_err"] = float(abs(metric - abs(self.cmd[i]) * amp.mean()) / abs(self.cmd[i]))
            # Within a quarter of the asked speed, or within 1.5 cm/s when that is less.
            slack = max(0.25, 0 if self.turn[i] else 0.015 / abs(self.cmd[i]))
            ok = bool(not fell and extra["speed_err"] < slack)
        else:
            extra["stance_deg"] = float(np.degrees(np.abs(s["j"][i] - self.stance_q[i]).mean()))
        return name, ret, dur, metric, ok, extra
