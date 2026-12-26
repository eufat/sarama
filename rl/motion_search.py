# SPDX-License-Identifier: GPL-3.0-only
"""Tune the planned motions (motions.py) on many randomised robots at once.

    rl/.venv/bin/python rl/motion_search.py walk        # prints the best parameters found

A cross-entropy search: each generation tries a few hundred parameter sets, each on
several robots with different servos, friction, weight and delay, and moves toward the
best ones. No learning: the plan is played as it is, with a zero correction. The cost
prefers a still, level body, feet that lift clear and do not slide, servos far from
their torque limit, and the right speed or pose.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import motions as M  # noqa: E402
from envs import DT, ENV_VERSION, HOME, STAND_Z, BatchEnv, quat_to_mat  # noqa: E402
from env8 import SKILLS8  # noqa: E402
from robots import R  # noqa: E402

GAIT_KEYS = {  # name: (low, high)
    "hz": (0.9, 2.6), "duty": (0.5, 0.8), "lift": (0.007, 0.024), "drop": (0.0, 0.014), "gain": (0.9, 1.5), "x0": (-0.010, 0.012),
    "nose": (-0.04, 0.04), "push": (0.0, 0.009), "sway": (0.0, 0.006), "sway_ph": (-3.2, 3.2), "yaw_p": (0.5, 5.0)}


# The plan may not ask any joint for more than this. The firmware caps targets at 6 rad/s and
# an unloaded MG90S reaches 10.5; a plan that runs into the cap is clipped into a jerky
# triangle wave (the first tuned gaits did, in a third of every swing).
MAX_PLAN_SPEED = dict(trot=5.2)  # rad/s; the others 4.5
CLEAR = 0.010  # --clear: m, how high a foot should lift
HZ = dict(walk=(0.7, 1.6), trot=(1.2, 2.6), back=(1.2, 2.2), side=(1.2, 2.2), turn=(1.2, 2.2))


if R.name == "mg996":  # distances grow with the legs (1.2), and stronger servos may step higher
    for _k in ("lift", "drop", "push", "sway", "x0"):
        GAIT_KEYS[_k] = tuple(v * R.k for v in GAIT_KEYS[_k])
    HZ = dict(walk=(0.7, 1.8), trot=(1.4, 3.4), back=(1.2, 2.8), side=(1.2, 2.8), turn=(1.2, 2.8))
    MAX_PLAN_SPEED = dict(trot=5.6)
DUTY = dict(walk=(0.60, 0.74)) if R.name == "mg996" else {}  # below 0.6 a walk is no longer a walk


def rollout(env, on_step):
    a = np.zeros((env.n, 12))
    for t in range(env.episode_steps[0] - 1):
        _, _, done, _, _ = env.step(a)
        on_step(t, env, done)


def gait_cost(skill, X, keys, reps, seed):
    n = len(X) * reps
    env = BatchEnv([skill] * n, seed=seed, curriculum=False, version=ENV_VERSION)
    for j, k in enumerate(keys):
        env.g[k][:] = np.repeat(X[:, j], reps)
    env.clock_hz[:] = env.g["hz"]
    lo, hi = env.cmd_range
    u = np.tile(np.linspace(0.15, 0.95, reps), len(X))  # the same commands for every candidate
    sign = np.tile(np.where(np.arange(reps) % 2 == 0, 1.0, -1.0), len(X)) if env.cmd_sign[0] else 1.0
    env.cmd[:] = (lo + u * (hi - lo)) * sign
    env.episode_steps[:] = 260
    env.reset_cmd = env.cmd.copy()
    env._plan()
    # How far the stride would reach past the joint limits (deg), before soften() bends it.
    over = np.zeros(n)
    zero, full = np.zeros(n), np.ones(n)
    for ph in np.linspace(0, 1, 40, endpoint=False):
        q, _ = M.gait_ref(env.g, np.full(n, ph), zero if skill in ("side", "turn") else env.cmd,
                          env.cmd if skill == "side" else zero, env.cmd if skill == "turn" else zero,
                          full, env.fixed_roll, soft=False)
        over = np.maximum(over, np.degrees(np.maximum(q - M.LIM_HI, M.LIM_LO - q)).max(1))
    over = np.maximum(over + 1.0, 0)  # want a degree to spare
    acc = dict(tilt=0, wob=0, vz=0, slip=0, tq=0, jit=0, head=0)
    lift, fell, start = np.zeros((n, 4)), np.zeros(n, bool), None
    prev = [None, None]
    plan = [env.ref_q.copy(), np.zeros(n)]  # last planned angles, fastest planned joint speed
    end = {}
    count = 0

    def on(t, e, done):
        nonlocal count, start, lift
        fell[:] |= done
        s = e._state()
        yaw = s["yaw_rel"]
        if 40 <= t < 210:
            plan[1] = np.maximum(plan[1], np.abs(e.ref_q - plan[0]).max(1) / DT)
        plan[0] = e.ref_q.copy()
        if t == 40:
            start = (e.qpos[:, :2].copy(), e.ep_yaw.copy())
        if 40 <= t < 210:
            count += 1
            acc["tilt"] += s["g"][:, 0] ** 2 + s["g"][:, 1] ** 2
            acc["wob"] += s["wb"][:, 0] ** 2 + s["wb"][:, 1] ** 2
            acc["vz"] += s["vb"][:, 2] ** 2
            xy = e.d.geom_xpos[e.toe][:, :, :2]
            if prev[0] is not None:
                acc["slip"] += (np.linalg.norm((xy - prev[0]) / DT, axis=2) * s["contact"]).mean(1)
            prev[0] = xy.copy()
            acc["tq"] += np.max(np.abs(e.ctrl), 1)
            acc["head"] += yaw ** 2 if skill != "turn" else np.zeros(n)
            lift = np.maximum(lift * 0.995, s["toe_z"])
        if t == 209:
            end["xy"], end["yaw"] = e.qpos[:, :2].copy(), e.ep_yaw.copy()

    rollout(env, on)
    T = 170 * DT
    c, sn = np.cos(env.yaw0), np.sin(env.yaw0)
    d = end["xy"] - start[0]
    fwd, left = c * d[:, 0] + sn * d[:, 1], -sn * d[:, 0] + c * d[:, 1]
    cmd = env.reset_cmd
    if skill == "turn":
        err = np.abs((end["yaw"] - start[1]) / T - cmd) / 0.3
        off = np.hypot(fwd, left) / 0.05
    elif skill == "side":
        err, off = np.abs(left / T - cmd) / 0.012, np.abs(fwd) / 0.03
    else:
        err, off = np.abs(fwd / T - cmd) / (0.1 * np.abs(cmd) + 0.008), np.abs(left) / 0.05
    A = {k: v / count for k, v in acc.items()}
    clear = np.minimum(lift, CLEAR).mean(1) / CLEAR  # share of the wanted lift reached
    cost = (1.2 * err + 0.5 * off + 0.8 * np.degrees(np.sqrt(A["tilt"])) + 0.05 * np.degrees(np.sqrt(A["wob"]))
            + 12 * np.sqrt(A["vz"]) + 20 * A["slip"] + 14 * (1 - clear) + 3 * np.maximum(A["tq"] / R.tau - 0.7, 0)
            + 3 * np.maximum(plan[1] - MAX_PLAN_SPEED.get(skill, 4.5), 0) + 0.15 * np.degrees(np.sqrt(A["head"])) + 1.0 * over + 30 * fell)
    parts = dict(err=err, off=off, tilt=np.degrees(np.sqrt(A["tilt"])), rate=np.degrees(np.sqrt(A["wob"])),
                 slip_mm_s=1000 * A["slip"], lift_mm=1000 * lift.mean(1), torque=A["tq"] / R.tau,
                 yaw=np.degrees(np.sqrt(A["head"])), speed=plan[1], over=over, fell=fell)
    shape = lambda v: v.reshape(len(X), reps)
    return shape(cost).mean(1) + 0.3 * shape(cost).max(1), {k: shape(v).mean(1) for k, v in parts.items()}


# Emote parameters: what the search may change, the plan it makes, the wanted lean (deg)
# and paw height (mm).
SEAT_KEYS = ("lean", "step", "dx", "dy", "dz", "nose", "up_dx", "up_dz", "up_nose", "out", "lift", "t_up")
SEAT_LO = [12, 4, -68, -1, -34, 13, -10, -30, 0, 8, 10, 0.8]
SEAT_HI = [36, 30, -44, 3, -22, 20, 34, -8, 18, 36, 18, 1.8]


def _seat(make):
    return lambda x: make(dict(zip(SEAT_KEYS, x)))


if R.name == "mg996":
    SEAT_LO, SEAT_HI = ([v * (1 if k in ("nose", "up_nose", "t_up") else R.k) for k, v in zip(SEAT_KEYS, w)] for w in (SEAT_LO, SEAT_HI))
if R.clip:  # its thighs reach 9 mm further down than the servo boxes the release's model sits on
    SEAT_LO[4], SEAT_HI[4] = -38, -14
_mm = lambda v, idx: [x * R.k if i in idx else x for i, x in enumerate(v)]  # the entries that are lengths
EMOTE_SPACE = {
    "sit": (SEAT_LO, SEAT_HI, _seat(M.seat), 17, None),
    "wave": (SEAT_LO, SEAT_HI, _seat(M.wave), 17, 75),
    "shake": (SEAT_LO, SEAT_HI, _seat(M.shake), 18, 55),
    "bow": (_mm([-20, -20, -15], (0, 1)), _mm([30, 4, -6], (0, 1)), M.bow, -13, None),
    "pee": (_mm([10, -16, -12, 34, 74, -4, -4], (0, 1, 2)), _mm([40, 0, 6, 46, 88, 4, 4], (0, 1, 2)), M.pee, 0, 34),
    "lie": (_mm([-62, -42, 2, -40, -30, -4, 0.5], (0, 1, 3, 4)), _mm([-52, -32, 8, 30, -5, 10, 1.3], (0, 1, 3, 4)), M.lie, None, None),
}


WEAK = False  # --weak: servos of 0.085-0.13 N m and 10% more weight, to find plans with something in hand


def emote_cost(skill, X, reps, seed):
    lo, hi, build, nose_goal, paw_goal = EMOTE_SPACE[skill]
    n = len(X) * reps
    SKILLS8[skill].episode_s = max(build(x).total for x in X)  # room for the slowest candidate
    env = BatchEnv([skill] * n, seed=seed, curriculum=False, version=ENV_VERSION)
    out_of = np.zeros(len(X))
    for i, x in enumerate(X):
        e = build(x)
        env.set_emote(np.arange(i * reps, (i + 1) * reps), e, ideal=True)
        q = env.tab_q[i * reps]
        out_of[i] = np.degrees(np.maximum(np.maximum(env.lo[0] + 0.02 - q, q - env.hi[0] + 0.02), 0).max(1).mean())
    env._plan()
    if WEAK:
        env.tau[:] = np.random.default_rng(seed).uniform(*R.tau_weak, (n, 1))
        env.m.body_mass[:] *= 1.1
        env.m.body_inertia[:] *= 1.1
    h0, h1 = env.hold[0]
    acc = dict(wob=0, tq=0, tq_all=0, slip=0, rate=0)
    nose, roll, paw, z, fell = [], [], [], [], np.zeros(n, bool)
    prev, last, load = [None], {}, np.zeros((n, 12))
    paw_i = env.paw_idx[0]

    def on(t, e, done):
        fell[:] |= done
        s = e._state()
        xy = e.d.geom_xpos[e.toe][:, :, :2]
        if prev[0] is not None:
            acc["slip"] += (np.linalg.norm(xy - prev[0], axis=2) * (e.ref_down & s["contact"])).sum(1)
        prev[0] = xy.copy()
        acc["rate"] += s["wb"][:, 0] ** 2 + s["wb"][:, 2] ** 2
        load[:] += 0.08 * (np.abs(e.ctrl) - load)  # a quarter-second average, as a servo heats
        acc["tq_all"] = np.maximum(acc["tq_all"], load.max(1))
        if h0 <= t < h1:
            acc["wob"] += (s["wb"] ** 2).sum(1)
            acc["tq"] += np.max(np.abs(e.ctrl), 1)
            nose.append(s["nose_up"].copy())
            roll.append(np.arctan2(s["R"][:, 2, 1], s["R"][:, 2, 2]))
            paw.append(s["toe_z"][:, paw_i].copy())
            z.append(s["z"].copy())
        last["z"], last["up"], last["xy"] = s["z"].copy(), s["up"].copy(), e.qpos[:, :2] - e.origin[:, :2]
        last["dq"] = np.abs(s["j"] - HOME).max(1)

    rollout(env, on)
    H, T = h1 - h0, env.episode_steps[0]
    ns, rl, pw = np.degrees(np.mean(nose, 0)), np.degrees(np.mean(roll, 0)), 1000 * np.mean(paw, 0)
    wob = np.degrees(np.sqrt(acc["wob"] / H))
    rate = np.degrees(np.sqrt(acc["rate"] / T))
    tq, peak = acc["tq"] / H / R.tau, acc["tq_all"] / R.tau
    back = 1000 * np.abs(last["z"] - STAND_Z) + 1000 * np.hypot(*last["xy"].T) * 0.3 + 57 * np.sqrt(np.maximum(2 - 2 * last["up"], 0))
    cost = (0.5 * wob + 0.35 * rate + (1.0 * np.abs(ns - nose_goal) if nose_goal is not None else 0) + 0.7 * np.abs(rl) + 30 * np.maximum(tq - 0.55, 0) + 15 * np.maximum(peak - 0.7, 0)
            + (0.8 if WEAK else 0.25) * back + 0.05 * 1000 * acc["slip"] + 40 * fell)
    if paw_goal:
        cost = cost + 0.12 * np.maximum(paw_goal - pw, 0)
    if skill == "lie":
        cost = cost + 0.4 * np.maximum(40 * R.k - 1000 * (STAND_Z - np.mean(z, 0)), 0)
    parts = dict(nose=ns, roll=rl, paw=pw, wob=wob, rate=rate, torque=tq, peak=peak, back=back, slip=1000 * acc["slip"],
                 low=1000 * (STAND_Z - np.mean(z, 0)), fell=fell)
    shape = lambda v: v.reshape(len(X), reps)
    return shape(cost).mean(1) + 0.3 * shape(cost).max(1) + 2 * out_of, {k: shape(v).mean(1) for k, v in parts.items()}


def search(skill, pop, reps, gens, seed, keys=None, start=None):
    r = np.random.default_rng(seed)
    if skill in M.GAITS:
        keys = keys or [k for k in GAIT_KEYS if (skill == "walk") or not k.startswith("sway")]
        lo, hi = np.array([HZ[skill] if k == "hz" else DUTY.get(skill, GAIT_KEYS[k]) if k == "duty" else GAIT_KEYS[k] for k in keys]).T
        x0 = np.array([getattr(M.GAITS[skill], k) for k in keys], float)
        f = lambda X, sd: gait_cost(skill, X, keys, reps, sd)
    else:
        lo, hi = (np.array(v, float) for v in EMOTE_SPACE[skill][:2])
        x0 = (lo + hi) / 2
        f = lambda X, sd: emote_cost(skill, X, reps, sd)
    mu, sd = np.clip(x0, lo, hi) * 0.5 + 0.25 * (lo + hi), (hi - lo) / 3 + 1e-9
    best = None
    for g in range(gens):
        X = np.clip(mu + sd * r.standard_normal((pop, len(mu))), lo, hi)
        X[0] = mu.clip(lo, hi)
        c, parts = f(X, 100 + g)
        o = np.argsort(c)[: max(pop // 8, 6)]
        mu, sd = 0.2 * mu + 0.8 * X[o].mean(0), 0.2 * sd + 0.8 * X[o].std(0)
        i = o[0]
        print(f"{skill} gen {g} best {c[i]:.2f} median {np.median(c):.2f} | " + " ".join(f"{k} {v[i]:.2f}" for k, v in parts.items()), flush=True)
    c, parts = f(np.stack([mu.clip(lo, hi)] * 12), 999)
    best = mu.clip(lo, hi)
    names = keys if skill in M.GAITS else None
    print(f"{skill} RESULT cost {c.mean():.2f} | " + " ".join(f"{k} {v.mean():.2f}" for k, v in parts.items()))
    print(f"{skill} PARAMS " + json.dumps(dict(zip(names, best.round(4).tolist())) if names else best.round(2).tolist()), flush=True)


if R.clip:
    lo, hi, *rest = EMOTE_SPACE["lie"]
    lo, hi = list(lo), list(hi)
    lo[1], hi[1], hi[2] = -48, -26, 10
    EMOTE_SPACE["lie"] = (lo, hi, *rest)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("skill")
    ap.add_argument("--pop", type=int, default=72)
    ap.add_argument("--reps", type=int, default=4)
    ap.add_argument("--gens", type=int, default=9)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--weak", action="store_true", help="tune emotes on weak servos and a heavier robot")
    ap.add_argument("--clear", type=float, default=10, help="wanted foot lift of the gaits, mm")
    a = ap.parse_args()
    WEAK, CLEAR = a.weak, a.clear / 1000
    search(a.skill, a.pop, a.reps, a.gens, a.seed)
