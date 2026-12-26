# SPDX-License-Identifier: GPL-3.0-only
"""Drive simulated robots with the program that runs on the real one.

    rl/.venv/bin/python rl/control/test/drive.py [scene ...]

Compiles control/core/pilot.h, lets it steer 48 robots that all differ (servos, friction, weight,
a badly levelled and noisy IMU), and moves the thumbsticks the way people do: full push, sudden
reversals, changes of mind in the middle of a move. Counts the robots that fall.
"""
import ctypes
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RL = HERE.parents[1]
sys.path.insert(0, str(RL))
import evaluate  # noqa: E402,F401  (first: envs puts sim/ on the path)
import motions as M  # noqa: E402
from envs import DT, HOME, SOFT_HI, SOFT_LO, STAND_Z, BatchEnv  # noqa: E402
from robots import BODY, DATA, MG996, R as BOT  # noqa: E402

SKILLS = "walk trot back side turn balance recover wave sit lie shake bow nod look pee".split()
STATES = "limp rising standing driving moving lying resting".split()
F, I = ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_int)


def library():
    data = DATA
    new = max(p.stat().st_mtime_ns for p in (RL / "control/core/pilot.h", HERE / "pilot.cpp", *data.glob("*.h")))
    out = Path(tempfile.gettempdir()) / f"sarama-pilot-{BODY or BOT.name}-{new}.dylib"
    if not out.exists():
        subprocess.run(["c++", "-O2", "-std=c++17", "-shared", "-fPIC", "-I", str(RL / "control/core"), "-I", str(data),
                        str(HERE / "pilot.cpp"), "-o", str(out)], check=True)
    lib = ctypes.CDLL(str(out))
    lib.make.restype = ctypes.c_void_p
    lib.tune.argtypes = [ctypes.c_void_p] + [ctypes.c_float] * 3
    lib.place.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
    lib.again.argtypes, lib.again.restype = [ctypes.c_void_p, ctypes.c_int], ctypes.c_bool
    lib.step.argtypes = [ctypes.c_void_p, F, F, I, F, I]
    return lib


class Pack:
    """n robots, each with its own pilot. want: (n, 5) forward, left, turn, unused, learned."""

    def __init__(self, n=48, seed=5, tune=None, randomize=True, seconds=60):
        self.n, self.lib = n, library()
        self.env = e = BatchEnv(["walk"] * n, seed=seed, randomize=randomize, curriculum=False, version=9)
        T = int(seconds / DT) + 10
        e.episode_steps[:] = 10 ** 9
        e.tab_q, e.tab_b, e.tab_down = np.tile(HOME, (n, T, 1)), np.zeros((n, T, 6)), np.ones((n, T, 4), bool)
        e.tab_off = np.zeros((n, T, 12), bool)
        e.term_on_fall = np.zeros(n, bool)
        e.lo, e.hi = np.broadcast_to(SOFT_LO, (n, 12)), np.broadcast_to(SOFT_HI, (n, 12))
        e.slew_step = 10.0  # the pilot limits the speed itself
        e.qpos[:, 7:] = HOME
        e.target[:] = HOME
        self.p = ctypes.c_void_p(self.lib.make(n))
        if tune:
            self.lib.tune(self.p, *tune)
        for i in range(n):
            self.lib.place(self.p, i, 2)
        self.t, self.fell = 0, np.zeros(n, bool)
        self.info = np.zeros((n, 4), np.int32)
        self.angle = np.zeros((n, 12), np.float32)
        self.o = e.obs()
        self.f = np.zeros((n, 2))  # the robot's own tilt filter, as in sarama.ino
        self.log = []

    def step(self, want, act=None, rng=None):
        e, n = self.env, self.n
        gyro = self.o[:, 3:6] * 4
        g = self.o[:, :3]
        sense = np.zeros((n, 7), np.float32)
        sense[:, 0], sense[:, 1] = np.arctan2(-g[:, 1], -g[:, 2]), np.arcsin(np.clip(g[:, 0], -1, 1))
        sense[:, 2:5], sense[:, 5], sense[:, 6] = gyro, 1, -1 if rng is None else rng
        want = np.ascontiguousarray(np.broadcast_to(np.asarray(want, np.float32), (n, 5)))
        act = np.ascontiguousarray(np.broadcast_to(np.asarray(0 if act is None else act, np.int32), (n,)))
        self.lib.step(self.p, want.ctypes.data_as(F), sense.ctypes.data_as(F), act.ctypes.data_as(I),
                      self.angle.ctypes.data_as(F), self.info.ctypes.data_as(I))
        off = (self.info[:, 2:3] >> np.arange(12)) & 1
        e.play = self.angle.astype(float)
        e.tab_off[np.arange(n), e.t] = off
        self.o = e.step(np.zeros((n, 12)))[0]
        s = e._state()
        self.up, self.z = s["up"], s["z"]
        self.fell |= (s["up"] < 0.8) | (self.info[:, 1] == 1)
        self.t += 1
        yaw = np.unwrap([l[2] for l in self.log[-1:]] + [e._yaw()], axis=0)[-1] if self.log else e._yaw()
        self.log.append((e.qpos[:, 0].copy(), e.qpos[:, 1].copy(), yaw, s["wb"].copy(), self.angle.copy(), self.info.copy(), s["vb"].copy(), s["z"].copy()))

    def run(self, seconds, want, act=None, rng=None):
        for k in range(round(seconds / DT)):
            self.step(want, act if k == 0 else None, rng)

    def col(self, k):
        return np.array([l[k] for l in self.log])


def report(name, p, extra=""):
    a = p.col(4)
    sp = np.degrees(np.abs(np.diff(a, axis=0))) / DT
    wob = np.degrees(np.sqrt((p.col(3)[:, :, :2] ** 2).sum(2).mean()))
    return f"{name:34s} fell {p.fell.sum():2d}/{p.n}  body wobble {wob:4.1f} deg/s  fastest servo {np.percentile(sp, 99.9):3.0f} deg/s, most {sp.max():3.0f}  {extra}"


import os
TUNE = tuple(float(v) for v in os.environ["TUNE"].split()) if "TUNE" in os.environ else None  # ramp, fade, seconds until rest


def straight(fast, f, learned=1):
    p = Pack(tune=TUNE)
    p.run(1, [0, 0, 0, fast, learned]); p.run(6, [f, 0, 0, fast, learned]); p.run(1.5, [0, 0, 0, fast, learned])
    x, y = p.col(0), p.col(1)
    c, s = np.cos(p.env.yaw0), np.sin(p.env.yaw0)
    fwd = c * (x[300] - x[100]) + s * (y[300] - y[100])
    yaw = np.degrees(p.col(2)[-1])
    st = p.col(5)[:, :, 0]
    # how long after the push the robot has moved its first joint by 2 degrees, and stands after letting go
    a = np.degrees(np.abs(p.col(4) - p.col(4)[49]).max(2))
    first = np.array([np.argmax(a[50:, i] > 2) for i in range(p.n)]) * DT
    halt = np.array([np.argmax(st[350:, i] == 2) for i in range(p.n)]) * DT
    return report(f"{'trot' if fast else 'walk'} {f:+.1f}{'' if learned else ' (plan alone)'}", p,
                  f"{100 * np.median(fwd) / 4:5.1f} cm/s  course off {np.median(np.abs(yaw)):3.1f} deg  first motion {np.median(first):.2f} s  stands after {np.median(halt):.2f} s")


def steer(fast, f, r):
    p = Pack(tune=TUNE)
    p.run(1, [0, 0, 0, fast, 1]); p.run(7, [f, 0, r, fast, 1]); p.run(1, [0, 0, 0, fast, 1])
    w = np.degrees(p.col(2)[350] - p.col(2)[150]) / 4
    d = np.hypot(*(p.col(k)[1:] - p.col(k)[:-1] for k in (0, 1)))[150:350].sum(0) / 4
    return report(f"fwd {f:+.1f} turn {r:+.1f} {'trot' if fast else 'walk'}", p, f"turns {np.median(w):+5.1f} deg/s ({w.min():+.0f}..{w.max():+.0f})  path {100 * np.median(d):4.1f} cm/s")


def spin(r):
    p = Pack(tune=TUNE)
    p.run(1, [0, 0, 0, 0, 1]); p.run(6, [0, 0, r, 0, 1]); p.run(1, [0, 0, 0, 0, 1])
    w = np.degrees(p.col(2)[300] - p.col(2)[100]) / 4
    return report(f"turn on the spot {r:+.1f}", p, f"turns {np.median(w):+5.1f} deg/s")


def side(l):
    p = Pack(tune=TUNE)
    p.run(1, [0, 0, 0, 0, 1]); p.run(6, [0, l, 0, 0, 1]); p.run(1, [0, 0, 0, 0, 1])
    x, y = p.col(0), p.col(1)
    c, s = np.cos(p.env.yaw0), np.sin(p.env.yaw0)
    left = -s * (x[300] - x[100]) + c * (y[300] - y[100])
    return report(f"sideways {l:+.1f}", p, f"{100 * np.median(left) / 4:+5.1f} cm/s")


def flip(name, seq, each=1.6):
    p = Pack(tune=TUNE)
    p.run(1, [0, 0, 0, 0, 1])
    for w in seq * 2:
        p.run(each, w)
    p.run(1.5, [0, 0, 0, 0, 1])
    return report(name, p)


def thumbs(seed, seconds=30, still=0.15):
    """Thumbs that jump about: a new wish every 0.2 to 2 s, all robots differently."""
    p, r = Pack(tune=TUNE, seed=seed), np.random.default_rng(seed)
    want, left = np.zeros((p.n, 5), np.float32), np.zeros(p.n)
    want[:, 4] = 1
    for _ in range(round(seconds / DT)):
        left -= DT
        for i in np.where(left <= 0)[0]:
            left[i] = r.uniform(0.2, 2)
            m = r.random(3) < [0.7, 0.35, 0.45]
            want[i, :3] = m * np.clip(r.uniform(-1.3, 1.3, 3), -1, 1) * (r.random() > still)
            want[i, 3] = r.random() < 0.5
        p.step(want)
    return report(f"restless thumbs, {seconds} s, seed {seed}", p)


def moves(k, cut):
    """Play a move; push the stick after `cut` seconds (None: let it finish)."""
    p, i = Pack(tune=TUNE), SKILLS.index(k)
    p.run(0.6, [0, 0, 0, 0, 1])
    p.run(cut or 11, [0, 0, 0, 0, 1], 100 + i)
    if cut:
        p.run(6, [1, 0, 0, 0, 1])
        st = p.col(5)[:, :, 0][30 + round(cut / DT):]
        go = np.array([np.argmax(st[:, j] == 3) for j in range(p.n)]) * DT
        return report(f"{k}, cut short after {cut} s", p, f"walks {np.median(go):.2f} s after the push")
    return report(f"{k}", p, f"ends {'standing' if (p.info[:, 0] == 2).all() else [STATES[j] for j in set(p.info[:, 0])]}")


def rock(k, seed):
    """Up from a sit. Weak servos rock back there; those robots must lie down and get up by themselves."""
    p, i, again = Pack(tune=TUNE, seed=seed), SKILLS.index(k), 0
    p.run(0.6, [0, 0, 0, 0, 1])
    for t in range(850):
        p.step([0, 0, 0, 0, 1], 100 + i if t == 0 else None)
        again |= np.array([p.lib.again(p.p, j) for j in range(p.n)])
    return report(f"{k}, seed {seed}", p, f"rocked back and lay down {again.sum()}  standing at the end {(p.info[:, 0] == 2).sum()}/{p.n}")


def sleep_and_rise():
    p = Pack(tune=TUNE)
    p.run(0.6, [0, 0, 0, 0, 1]); p.run(5, [0, 0, 0, 0, 1], 2)
    z0, rest = p.z.copy(), (p.info[:, 0] == 6).all()
    p.run(2, [0, 0, 0, 0, 1]); z1 = p.z.copy()
    p.run(4, [0, 0, 0, 0, 1], 1)
    up = (p.info[:, 0] == 2) & (np.abs(p.z - (STAND_Z if MG996 else 0.115)) < 0.012 * BOT.k)
    p.run(3, [1, 0, 0, 0, 1])
    return report("lie down, servos off, get up, walk", p, f"all resting {rest}  height resting {1000 * z0.mean():.0f} -> {1000 * z1.mean():.0f} mm  up again {up.sum()}/{p.n} at {1000 * np.median(p.z):.0f} mm")


F1, B1, L1, R1, TL, TR = [1, 0, 0, 1, 1], [-1, 0, 0, 1, 1], [0, 1, 0, 1, 1], [0, -1, 0, 1, 1], [0, 0, 1, 1, 1], [0, 0, -1, 1, 1]
W1, O = [.6, 0, 0, 0, 1], [0, 0, 0, 0, 1]
SCENES = dict(
    straight=[(straight, (0, 0.2)), (straight, (0, 0.6)), (straight, (1, 0.72)), (straight, (1, 1.0)), (straight, (0, 0.6, 0)), (straight, (1, 1.0, 0)), (straight, (0, -1.0))],
    steer=[(steer, (0, .6, 1)), (steer, (0, .6, -1)), (steer, (0, 0.3, 0.5)), (steer, (1, 1, 1)), (steer, (1, 1, -1)), (steer, (1, -1, 1)), (spin, (1,)), (spin, (-1,)), (spin, (0.3,)), (side, (1,)), (side, (-1,))],
    flip=[(flip, ("trot forward, back, forward", [F1, B1])), (flip, ("sideways left, right", [L1, R1])), (flip, ("turn left, right", [TL, TR])),
          (flip, ("walk, trot", [W1, F1])), (flip, ("trot, side, back, turn", [F1, L1, B1, TR])), (flip, ("walk, back", [W1, B1])), (flip, ("start, stop, 0.4 s each", [F1, O] * 3, 0.4)),
          (flip, ("walk, stop, 0.5 s each", [W1, O] * 3, 0.5))],
    thumbs=[(thumbs, (1,)), (thumbs, (2,)), (thumbs, (3,)), (thumbs, (4,))],
    moves=[(moves, (k, None)) for k in ("sit", "wave", "shake", "bow", "nod", "look", "pee")] + [(sleep_and_rise, ())],
    rock=[(rock, (k, s)) for k in ("shake", "wave", "sit") for s in (5, 7, 9, 10, 11)],
    cuts=[(moves, (k, c)) for k in ("sit", "wave", "shake", "bow", "nod", "look", "pee", "lie") for c in (1.0, 3.2)],
)


def _go(job):
    return job[0](*job[1])


if __name__ == "__main__":
    library()
    todo = [j for k in (sys.argv[1:] or SCENES) for j in SCENES[k]]
    with ProcessPoolExecutor(6) as pool:
        for line in pool.map(_go, todo):
            print(line, flush=True)
