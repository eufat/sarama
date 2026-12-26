# SPDX-License-Identifier: GPL-3.0-only
"""A practice robot: the real firmware, running on this computer inside the physics simulation.

    rl/.venv/bin/python rl/control/practice/robot.py [--new]
                                          both boards, joined by a line as in reality, and a camera that sees the simulation

Then in the app: Settings, Address, this computer's address, Connect. The phone and this computer must
be on the same Wi-Fi. --new starts with no servo checked, to practise the setup.
"""
import argparse
import ctypes
import os
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RL = HERE.parents[1]
sys.path.insert(0, str(RL))
os.environ.setdefault("SARAMA_BODY", "mg996c")
import evaluate  # noqa: E402,F401  (first: envs puts sim/ on the path)
from envs import DT, HOME, SOFT_HI, SOFT_LO, BatchEnv  # noqa: E402
from robots import BODY, DATA, MG996, R  # noqa: E402

R.tick = 0  # board.cpp already counts the pulses in the steps of the real chip

# m: where the distance sensor sits, the body held up, on its side, and just above the floor.
NOSE, HELD, SIDE, BELLY = (.105, .22, .115, .14) if MG996 else (.13, .17, .09, .115)
SIGN = np.array([-1, -1, 1, 1, 1, -1, 1, -1, 1, -1, 1, -1])


def build(which="board"):
    """which: board (the one with the servos) or head (Wi-Fi and camera, MG996R robot only)."""
    data, board = (DATA, RL / "control/firmware" / ("s3" if MG996 else "r02"))
    parts = [*(RL / "control/firmware").glob("*/*.cpp"), *board.glob("*.h"), *data.glob("*.h"),
             *(RL / "control/core").glob("*.h"), *HERE.rglob("*.h"), HERE / f"{which}.cpp"]
    out = Path(tempfile.gettempdir()) / f"sarama-{which}{'-s3' if MG996 else ''}-{max(p.stat().st_mtime_ns for p in parts)}.dylib"
    if not out.exists():
        extra = ["-DS3_BOARD"] if MG996 else []
        if which == "head":
            extra += [f for k in ("ImageIO", "CoreGraphics", "CoreFoundation") for f in ("-framework", k)]
        subprocess.run(["c++", "-O2", "-std=c++17", "-shared", "-fPIC", *(f"-I{p}" for p in (HERE / "arduino", board, RL / "control/core", data)),
                        str(HERE / f"{which}.cpp"), *extra, "-o", str(out)], check=True)
    return ctypes.CDLL(str(out))


class Battery:
    """What is in the pack and what comes out of it."""
    if MG996:  # two LiFe cells, 2100 mAh, straight to the servos; cells, plug, fuse and wires about 0.05 ohm
        REST = (2.5, 3.0, 3.20, 3.22, 3.25, 3.26, 3.27, 3.30, 3.32, 3.35, 3.40)  # V a cell, 0 to 100 %

        def amps(self, e, live):
            watts = np.maximum(e.ctrl[0] * e.qvel[0, 6:], 0) + (np.abs(e.ctrl[0]) / 1.079) ** 2 * 2.5 * 6  # motion plus heat: 2.5 A at stall
            return (watts * live).sum() / 6

        def drain(self, amps, charge):
            v = 2 * np.interp(charge * 10, range(11), self.REST)
            i = amps + 3 / v  # 3 W for the boards
            return i, v - i * 0.05
        mah = 2100


class Robot:
    def __init__(self, memory, new=False, seed=3, offsets=None, stand=False, sensor=0x5640):
        """offsets: degrees by which each servo arm was fitted wrong, to practise the setup. stand: its legs hang free."""
        self.stand = stand
        self.lib, self.memory = build(), Path(memory)
        self.head = build("head") if MG996 else None
        self.line = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM) if MG996 else None
        self.pack = Battery()
        if new:
            self.memory.unlink(missing_ok=True)
        elif not self.memory.exists():  # all twelve servos checked
            self.memory.write_bytes(np.full(12, 1500, "<i2").tobytes() + SIGN.astype("i1").tobytes() + np.full(12, 1000, "<i2").tobytes() + np.uint16(0xFFF).tobytes())
        e = self.env = BatchEnv(["walk"], seed=seed, randomize=True, curriculum=False, version=9)
        e.episode_steps[:] = 10 ** 9
        e.tab_q, e.tab_b, e.tab_down = np.tile(HOME, (1, 3, 1)), np.zeros((1, 3, 6)), np.ones((1, 3, 4), bool)
        e.tab_off = np.ones((1, 3, 12), bool)
        e.term_on_fall = np.zeros(1, bool)
        e.lo, e.hi = SOFT_LO[None] - 1, SOFT_HI[None] + 1
        e.slew_step = 10.0
        e.yaw0[:] = 0
        e.qpos[:, :2], e.qpos[:, 3:7], e.qpos[:, 7:] = 0, [1, 0, 0, 0], HOME
        e.origin[:, :2] = 0
        self.offsets = np.zeros(12) if offsets is None else np.radians(offsets)
        self.held, self.wall, self.tip = HOME.copy(), None, None
        self.us = np.zeros(12, np.float32)
        self.rng = np.random.default_rng(seed)
        self.charge = 0.85          # of the battery, 0 to 1. None: no battery, only USB
        self.balance = True         # the white plug of the battery is in
        self.tick()
        if self.head:
            for s in self.line:
                s.setblocking(False)
            self.lib.start(str(self.memory).encode(), self.line[0].fileno())
            self.head.start(self.line[1].fileno(), sensor)  # the camera board starts on its own power, a moment later
        else:
            self.lib.start(str(self.memory).encode(), -1)

    def show(self, rgb):
        """What the camera sees now: (h, w, 3) bytes."""
        rgb = np.ascontiguousarray(rgb, np.uint8)
        self.head.picture(rgb.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)), rgb.shape[1], rgb.shape[0])

    def join(self, there=True):
        """The line between the two boards: there, or pulled out."""
        self.lib.plugMore(1, self.line[0].fileno() if there else -1)
        self.head.plug(self.line[1].fileno() if there else -1)

    def tick(self):
        """20 ms of physics with the pulses the firmware sends now."""
        e = self.env
        self.lib.servos(self.us.ctypes.data_as(ctypes.POINTER(ctypes.c_float)))
        live = self.us > 500
        self.held = np.where(live, HOME + SIGN * np.radians((self.us - 1500) / 10) + self.offsets, self.held)
        e.t[:] = 0
        e.play, e.tab_off[:] = self.held[None].astype(float), ~live
        e.step(np.zeros((1, 12)))
        if self.stand:
            e.qpos[0, :7], e.qvel[0, :6] = [0, 0, HELD, 1, 0, 0, 0], 0
        if self.tip:  # someone lays the robot on its side
            e.qpos[0, 2:7], e.qvel[0] = [SIDE, np.cos(self.tip / 2), np.sin(self.tip / 2), 0, 0], 0
        s = e._state()
        g, w = s["g"][0], s["wb"][0]
        raw = np.r_[-g * 16384 + self.rng.normal(0, 60, 3), 0, np.degrees(w) * 131 + self.rng.normal(0, 40, 3) + 90]
        rng, yaw = -1, float(e._yaw()[0])
        if self.wall is not None:  # a flat side 40 cm wide: how far straight ahead of the nose it is
            at, way = self.wall
            look, gap = np.array([np.cos(yaw), np.sin(yaw)]), at - e.qpos[0, :2]
            if look @ way > .3:
                far = gap @ way / (look @ way)
                if far > 0 and np.linalg.norm(far * look - gap) < .2:
                    rng = max(35, int(1000 * (far - NOSE)))
        self.lib.feelings(np.clip(raw, -32767, 32767).astype(np.int16).ctypes.data_as(ctypes.POINTER(ctypes.c_int16)), rng if rng < 1400 else -1)
        if self.charge is None:
            self.lib.cells(0, 0)
        else:
            i, v = self.pack.drain(self.pack.amps(e, live), self.charge)
            self.charge = max(0, self.charge - i * DT / 3.6 / self.pack.mah)
            self.lib.cells(int(1000 * v), int(1000 * v / 2) if self.balance else 0)
        self.x, self.y, self.z, self.yaw = *e.qpos[0, :3], float(e._yaw()[0])

    def put_wall(self, metres):
        """A wall in front of the robot, this far from its nose. None takes it away."""
        way = np.array([np.cos(self.yaw), np.sin(self.yaw)])
        self.wall = None if metres is None else (np.array([self.x, self.y]) + (metres + NOSE) * way, way)

    def put_back(self):
        """On its belly, a little above the floor."""
        e = self.env
        self.tip = None
        e.qpos[0, 2:7], e.qpos[0, 7:], e.qvel[0] = [BELLY, 1, 0, 0, 0], HOME, 0

    def run(self, seconds=None, each=None):
        t0, k = time.perf_counter(), 0
        while seconds is None or k * DT < seconds:
            self.tick()
            if each:
                each(k * DT)
            k += 1
            time.sleep(max(0, t0 + k * DT - time.perf_counter()))

    def about(self):
        out = np.zeros(7, np.int32)
        self.lib.about(out.ctypes.data_as(ctypes.POINTER(ctypes.c_int)))
        return dict(zip(("state", "trouble", "approved", "late", "step", "power", "asleep"), out.tolist()))


def my_address():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("192.0.2.1", 9))  # sends nothing; only asks which way a packet would leave
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--new", action="store_true", help="no servo checked yet")
    ap.add_argument("--stand", action="store_true", help="the robot sits on a box and its legs hang free")
    ap.add_argument("--off", type=float, nargs=12, metavar="DEGREES", help="how far off each servo arm was fitted")
    ap.add_argument("--log", help="write where the body and the joints are, 50 times a second, to this file")
    ap.add_argument("--wall", type=float, help="put a wall this many metres ahead")
    ap.add_argument("--blind", action="store_true", help="MG996R robot: no camera on its head board")
    ap.add_argument("--charge", type=float, default=85, help="how full the battery is, percent")
    ap.add_argument("--missing", choices=("legs", "servos", "motion"), help="MG996R robot: this board is not connected")
    a = ap.parse_args()
    robot = Robot(RL / "cache" / (f"practice-robot-{BODY}.bin" if MG996 else "practice-robot.bin"), a.new, offsets=a.off, stand=a.stand, sensor=0 if a.blind else 0x5640)
    robot.put_wall(a.wall)
    robot.charge = a.charge / 100
    if a.missing == "legs":
        robot.join(False)
    elif a.missing == "servos":
        robot.lib.plugMore(0, robot.line[0].fileno())
    elif a.missing == "motion":
        robot.lib.plug(0, 0)
    if MG996 and not a.blind:
        import room
        room.film(robot)
    print(f"practice robot ready at {my_address()}   (Ctrl-C stops it)", flush=True)
    try:
        if a.log:
            with open(a.log, "wb") as f:  # rows of 20 doubles: this computer's clock, body x y z, turn w x y z, 12 joints
                robot.run(each=lambda t: (f.write(np.r_[time.perf_counter(), robot.env.qpos[0, :19]].astype("<f8").tobytes()), f.flush()))
        else:
            robot.run()
    except KeyboardInterrupt:
        pass
