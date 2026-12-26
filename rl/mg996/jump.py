# SPDX-License-Identifier: GPL-3.0-only
"""How high can this robot jump, and which servo would it need?

    SARAMA_BODY=mg996 rl/.venv/bin/python rl/mg996/jump.py --tau 11 --speed 0.14 --inertia 0.014

A search over standing jumps: crouch, push off with hips and knees (front and rear legs may start
at different moments), tuck the feet, land. Every candidate gets the best case: a servo exactly as
its data sheet says, full battery, grippy floor. A jump counts only if all four feet are off the
floor at once and the robot is standing upright afterwards.

tau is stall torque in kgf cm, speed the unloaded time for 60 degrees in s, inertia the motor's own
inertia through its gears in kg m2 (see robots.py).
"""
import argparse
import json
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import motions as M  # noqa: E402
from model import HOME, NQ, NV, build_xml  # noqa: E402
from robots import R  # noqa: E402

LO, HI = np.radians([6.0, 20.0]), np.radians([46.0, 88.0])  # hip, knee: the firmware's limits
NAMES = ["crouch_f", "crouch_r", "back", "push_hf", "push_kf", "push_hr", "push_kr", "lag", "tuck_t", "tuck", "land"]
#         m down     m down      m shift  rad targets for the push (hip, knee; front, rear)   s     s     m      m down
P_LO = np.array([0.010, 0.010, -0.020, 0.10, 0.35, 0.10, 0.35, -0.06, 0.04, 0.00, 0.000])
P_HI = np.array([0.062, 0.062, 0.030, 0.55, 0.70, 0.55, 0.70, 0.06, 0.20, 0.06, 0.030])
T_PUSH, T_END = 0.9, 1.9


class Bench:
    def __init__(self, n, tau, speed, inertia, friction, extra=0.0):
        xml, _ = build_xml(n)
        self.n, self.m = n, mj.MjModel.from_xml_string(xml)
        m = self.m
        dof = np.arange(n * NV).reshape(n, NV)[:, 6:].ravel()
        m.dof_armature[dof], m.dof_frictionloss[dof] = inertia, friction
        m.geom_friction[:, 0] = 1.0
        self.base = [mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, f"base_{i}") for i in range(n)]
        if extra:
            k = 1 + extra / m.body_mass[self.base[0]]
            m.body_mass[self.base] *= k
            m.body_inertia[self.base] *= k
        self.d = mj.MjData(m)
        mj.mj_setConst(m, self.d)
        self.toe = np.array([[mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, f"{l}toe_{i}") for l in ("FL", "FR", "RL", "RR")] for i in range(n)])
        root = m.body_rootid[m.geom_bodyid]
        self.who = np.full(m.ngeom, n)  # which robot a geom belongs to; n is the floor
        for i, b in enumerate(self.base):
            self.who[root == b] = i
        self.tau, self.speed = tau * 0.0980665, np.pi / 3 / speed  # N m, rad/s
        self.kp, self.kd = R.kp * self.tau / R.tau, self.tau / self.speed

    def run(self, X, trace=None):
        n, m, d = self.n, self.m, self.d
        mj.mj_resetData(m, d)
        qpos, qvel, ctrl = d.qpos.reshape(n, NQ), d.qvel.reshape(n, NV), d.ctrl.reshape(n, 12)
        qpos[:, 7:] = HOME
        p = dict(zip(NAMES, X.T))
        body = np.zeros((n, 6))
        body[:, 0], body[:, 2] = p["back"], -(p["crouch_f"] + p["crouch_r"]) / 2
        body[:, 4] = (p["crouch_r"] - p["crouch_f"]) / (2 * M.HIP_X)
        crouch = np.clip(M.body_ik(body), M.LIM_LO, M.LIM_HI)
        push = crouch.copy()
        for leg in range(4):
            f = "f" if leg < 2 else "r"
            push[:, 3 * leg + 1], push[:, 3 * leg + 2] = p["push_h" + f], p["push_k" + f]
        up = np.zeros((n, 6))
        up[:, 2] = -p["tuck"]
        tuck = np.clip(M.body_ik(up), M.LIM_LO, M.LIM_HI)
        up[:, 2] = -p["land"]
        land = np.clip(M.body_ik(up), M.LIM_LO, M.LIM_HI)
        t0 = T_PUSH + np.stack([np.maximum(p["lag"], 0)] * 6 + [np.maximum(-p["lag"], 0)] * 6, 1)
        air = np.zeros(n)
        best_air, clear, rise, tipped = np.zeros(n), np.zeros(n), np.zeros(n), np.zeros(n, bool)
        target = np.tile(HOME, (n, 1))
        for i in range(round(T_END / 0.002)):
            t = i * 0.002
            if i % 10 == 0:  # the firmware sends new pulses 50 times a second
                u = M.ease((t - 0.1) / 0.6)
                target = HOME + u * (crouch - HOME)
                go = t >= t0 - 1e-9
                target = np.where(go, push, target)
                target = np.where(t >= t0 + p["tuck_t"][:, None], tuck, target)
                v = M.ease((t - t0 - p["tuck_t"][:, None] - 0.10) / 0.12)
                target = target + v * (land - target)
                w = M.ease((t - T_PUSH - 0.55) / 0.35)
                target = target + w * (HOME - target)
            v = qvel[:, 6:]
            u = np.clip(self.kp * (target - qpos[:, 7:]), -self.tau, self.tau)
            ctrl[:] = np.clip(u - self.kd * v, -self.tau, self.tau)  # drive voltage minus back-EMF
            mj.mj_step(m, d)
            z = d.geom_xpos[self.toe][:, :, 2] - R.toe_r
            low = z.min(1)
            # In the air means that nothing touches the floor: no foot, no knee, no belly.
            con = d.contact
            g = np.concatenate([con.geom1[: d.ncon], con.geom2[: d.ncon]]) if d.ncon else np.zeros(0, int)
            touching = np.bincount(self.who[g], minlength=n + 1)[:n] > 0
            off = ~touching & (low > 0) & (t > T_PUSH)
            air = np.where(off, air + 0.002, 0)
            best_air = np.maximum(best_air, air)
            clear = np.where(off, np.maximum(clear, low), clear)
            upright = 1 - 2 * (qpos[:, 4] ** 2 + qpos[:, 5] ** 2)
            tipped |= (upright < 0.8) | (qpos[:, 2] < R.low)
            rise = np.maximum(rise, (t > T_PUSH) * (qpos[:, 2] - R.stand_z))
            if trace is not None:
                trace.append(qpos.copy())
        upright = 1 - 2 * (qpos[:, 4] ** 2 + qpos[:, 5] ** 2)
        ok = ~tipped & (upright > 0.97) & (np.abs(qpos[:, 2] - R.stand_z) < 0.02)
        # A real flight obeys gravity: its height follows from its length.
        return dict(hop=9.81 * best_air ** 2 / 8 * 1000, clear=clear * 1000, air=best_air * 1000, rise=rise * 1000, ok=ok)


def search(bench, gens, seed=0):
    r = np.random.default_rng(seed)
    mu, sd = (P_LO + P_HI) / 2, (P_HI - P_LO) / 2.5
    best = (-1e9, None, None)
    for _ in range(gens):
        X = np.clip(mu + sd * r.standard_normal((bench.n, len(mu))), P_LO, P_HI)
        if best[1] is not None:
            X[0] = best[1]
        o = bench.run(X)
        # time in the air first; body rise guides the search while nothing leaves the floor
        score = o["air"] + 0.3 * o["clear"].clip(0, 5) + 0.1 * o["rise"] - 1000 * ~o["ok"]
        k = np.argsort(-score)[: max(bench.n // 8, 8)]
        if score[k[0]] > best[0]:
            best = (score[k[0]], X[k[0]].copy(), {a: float(v[k[0]]) for a, v in o.items()})
        mu, sd = 0.2 * mu + 0.8 * X[k].mean(0), 0.2 * sd + 0.8 * X[k].std(0) + 1e-4
    return best


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tau", type=float, nargs="+", default=[11])
    ap.add_argument("--speed", type=float, nargs="+", default=[0.14])
    ap.add_argument("--inertia", type=float, nargs="+", default=[0.014])
    ap.add_argument("--friction", type=float, default=0.04)
    ap.add_argument("--extra", type=float, default=0.0, help="kg added to the body")
    ap.add_argument("--n", type=int, default=160)
    ap.add_argument("--gens", type=int, default=12)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    rows = []
    for tau in a.tau:
        for speed in a.speed:
            for inertia in a.inertia:
                b = Bench(a.n, tau, speed, inertia, a.friction, a.extra)
                s, x, o = search(b, a.gens)
                rows.append(dict(tau=tau, speed=speed, inertia=inertia, extra=a.extra, **o, x=[round(v, 4) for v in x]))
                print(f"{tau:5.1f} kgf cm  {speed:.3f} s/60deg  inertia {inertia:.4f}  | feet clear {o['clear']:6.1f} mm  body flies {o['hop']:5.1f} mm  air {o['air']:4.0f} ms  body up {o['rise']:6.1f} mm  lands {bool(o['ok'])}", flush=True)
    if a.out:
        Path(a.out).write_text(json.dumps(rows, indent=1))
