# SPDX-License-Identifier: GPL-3.0-only
"""How much current does the robot draw while it moves, and what does that mean for battery, fuses, wires and board?

    SARAMA_BODY=mg996c rl/.venv/bin/python rl/mg996/power.py RUN     -> prints a table, writes rl/mg996/power.json

Every movement runs in the simulator with 12 robots that differ like real ones; torque and speed of each servo are read 500 times a second.
The servo is a motor behind gears: 2.5 A when it stalls at 6 V, 1.08 N m, 7.5 rad/s without load (shop's and maker's figures). Its driver switches
the supply on and off, so it takes from the supply  current x (current x resistance + speed x back-EMF) / voltage.  A stalled servo takes the full 2.5 A.
Added for each servo: 10 mA for its electronics and 0.1 A x speed / full speed for the friction in the motor. Boards: 0.35 A at 5 V.
"""
import json
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
V, STALL, TAU, FREE = 6.0, 2.5, 1.079, 7.48
R, KE, KT = V / STALL, V / FREE, TAU / STALL


def supply(tau, w, volt=V):
    """Current from the supply, for the torque at the shaft and its speed."""
    i = np.abs(tau) / KT
    duty = np.clip((i * R + KE * w * np.sign(tau)) / volt, 0, 1)
    return i * duty + .010 + .1 * np.abs(w) / FREE


def one(a):
    run, skill = a
    import mujoco as mj
    import torch

    from evaluate import load  # before envs.py, which puts the release's own programs first
    from envs import SUBSTEPS, BatchEnv, run_env_version
    torch.set_num_threads(1)
    env = BatchEnv([skill] * 12, seed=3, curriculum=False, version=run_env_version(HERE.parent / "runs" / run, skill))
    policy, o, amps, heat, real = load(run, skill, "best").policy_only, env.obs(), [], [], mj.mj_step

    def spy(m, d, *x):
        t, w = np.array(d.ctrl).reshape(12, 12), np.array(d.qvel).reshape(12, -1)[:, 6:]
        amps.append(supply(t, w)), heat.append((np.abs(t) / KT) ** 2)
        real(m, d, *x)
    mj.mj_step = spy
    for _ in range(env.episode_steps[0] - 1):
        o = env.step(policy(o))[0]
    x, h = np.array(amps), np.array(heat)  # time, robot, servo
    total, leg = x.sum(2), x.reshape(*x.shape[:2], 4, 3).sum(3)
    dt = 1 / (50 * SUBSTEPS)
    k = max(int(.02 / dt), 1)
    soft = lambda y: np.apply_along_axis(lambda q: np.convolve(q, np.ones(k) / k, "valid"), 0, y)  # what the 470 uF per leg and the pack see in 20 ms
    return skill, dict(mean=float(total.mean()), p99=float(np.percentile(soft(total), 99)), top=float(soft(total).max()), leg_mean=float(leg.mean((0, 1)).max()),
                       leg_top=float(max(soft(leg[:, :, j]).max() for j in range(4))), heat=float(np.sqrt(h.mean(0)).max()), dt=dt, joints=[float(v) for v in x.reshape(-1, 4, 3).mean((0, 1))])


# The way of the current, in thousandths of an ohm. Copper wire: AWG 14 8.3, AWG 16 13.2, AWG 18 21, AWG 20 33 a metre. Cells, fuses, switch and
# connectors: usual figures, not measured. The battery drives the servos directly, two LiFe cells, 3.3 V each at rest, 3.2 V when nearly empty.
CELLS = 30.0
ALL = dict(battery_wires=2 * .25 * 8.3, plug=1.0, main_fuse_20A=3.5, its_holder=.29 * 13.2, switch=20.0, lever_connectors=2.0)
ONE_LEG = dict(fuse_7A5=11.0, its_holder=.29 * 13.2, wires=2 * .15 * 21, board=.7, servo_lead=0)


def volts(all_, leg, rest=6.6):
    """At the servo sockets of one leg and at the board's own supply, which leaves before the switch pole of the servos."""
    main = all_ * sum(ALL.values()) / 1000
    return rest - all_ * CELLS / 1000 - main - leg * sum(ONE_LEG.values()) / 1000, rest - all_ * (CELLS + sum(v for k, v in ALL.items() if k not in ("switch", "lever_connectors"))) / 1000


if __name__ == "__main__":
    run = sys.argv[1]
    skills = json.loads((HERE.parent / "runs" / run / "layout.json").read_text())["skills"]
    out = {}
    print("amps at 6 V, all twelve servos together         one leg          hardest servo")
    print("movement         mean   99%   highest 20 ms    mean  highest    heating current (rms)")
    with mp.get_context("spawn").Pool(int(sys.argv[2]) if len(sys.argv) > 2 else 4) as pool:
        for s, r in pool.imap(one, [(run, s) for s in skills]):
            out[s] = r
            print(f"{s:15s} {r['mean']:5.2f} {r['p99']:5.1f} {r['top']:9.1f} {r['leg_mean']:13.2f} {r['leg_top']:7.1f} {r['heat']:13.2f}", flush=True)
    print("\nvolts               at the servos: mean  99 %  lowest 20 ms      at the main board: lowest")
    for s, r in out.items():
        m, q, t = (volts(r[a], r[b]) for a, b in (("mean", "leg_mean"), ("p99", "leg_mean"), ("top", "leg_top")))
        r["volts"] = [round(x, 2) for x in (m[0], q[0], t[0], t[1])]
        print(f"{s:15s} {m[0]:19.2f} {q[0]:6.2f} {t[0]:9.2f} {t[1]:24.2f}")
    print(f"all twelve stalled, 30 A: {volts(30, 7.5)[0]:.1f} V at the servos, {volts(30, 7.5)[1]:.1f} V at the board, until the 20 A fuse opens")
    (HERE / "power.json").write_text(json.dumps(out, indent=1))
