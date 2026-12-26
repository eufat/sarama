# SPDX-License-Identifier: GPL-3.0-only
"""How far can the real robot be from the simulated one before a movement fails?

    rl/.venv/bin/python rl/faults.py current            # -> runs/current/faults.json

Plays every skill's best policy on 64 random robots that are worse than any seen in
training, one fault at a time: horns fitted 3 degrees off, sloppy gears, weak servos,
a slippery or sloping floor, a heavier body, a crooked IMU. Success is the scorecard's.
"""
import argparse
import json
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from robots import R  # noqa: E402

WEAK = 0.095 if R.tau < 1 else 0.70  # N m

# fault: (label, what it changes)
FAULTS = {
    "none": "as in the scorecard",
    "horns": f"every horn up to 3° off (scored robots: {np.degrees(R.bias):.1f}°)",
    "gears": f"1.5° of gear play (scored robots: {np.degrees(R.dead):.1f}°)",
    "weak": f"servos at {WEAK} N·m (scored robots: {R.tau_rng[0]} and up), as with a tired battery",
    "slip": "slippery floor, friction 0.35 (scored robots: 0.48 and up)",
    "slope": "floor sloping 3°",
    "heavy": "20% more weight",
    "imu": "IMU board 3° crooked (scored robots: 0.9°)",
}


def stressed(skill, policy, fault, n=64, seed=4321, version=None):
    """Success and fall rate of a version 8 policy with one fault in every robot."""
    from envs import DT, ENV_VERSION, BatchEnv
    env = BatchEnv([skill] * n, seed=seed, curriculum=False, version=ENV_VERSION if version is None else version)
    r = np.random.default_rng(seed + 7)
    if fault == "horns":
        env.bias[:] = r.uniform(-1, 1, env.bias.shape) * np.radians(3)
    elif fault == "gears":
        env.dead[:] = np.radians(1.5) / 2  # play is the whole gap, the dead band half of it
    elif fault == "weak":
        env.tau[:] = WEAK
    elif fault == "slip":
        env.m.geom_friction[env.robot_geoms, 0] = 0.35
    elif fault == "slope":
        t = np.radians(3)
        env.m.opt.gravity[:] = [9.81 * np.sin(t), 0, -9.81 * np.cos(t)]
    elif fault == "imu":
        env.imu_tilt[:] = r.choice([-1, 1], env.imu_tilt.shape) * np.radians(3) / np.sqrt(2)
    elif fault == "heavy":
        env.m.body_mass[:] *= 1.2
        env.m.body_inertia[:] *= 1.2
    first, o = [None] * n, env.obs()
    for _ in range(env.episode_steps[0]):
        o, _, done, _, info = env.step(policy(o))
        for d, i in zip(np.where(done)[0], info):
            first[d] = first[d] or i
    rows = [f for f in first if f]
    fell = float(np.mean([f[2] < env.episode_steps[0] * DT - 0.05 for f in rows]))
    return float(np.mean([f[4] for f in rows])), fell


def job(a):
    run, skill, fault, n, which = a
    import torch

    from evaluate import load
    from envs import run_env_version
    torch.set_num_threads(1)
    return skill, fault, *stressed(skill, load(run, skill, which).policy_only, fault, n,
                                    version=run_env_version(HERE / "runs" / run, skill))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--n", type=int, default=64)
    ap.add_argument("--jobs", type=int, default=7)
    ap.add_argument("--skills", default="")
    ap.add_argument("--faults", default=",".join(FAULTS))
    ap.add_argument("--which", default="best", help="best or latest")
    a = ap.parse_args()
    rd = HERE / "runs" / a.run
    skills = a.skills.split(",") if a.skills else json.loads((rd / "layout.json").read_text())["skills"]
    faults = a.faults.split(",")
    out = {s: {} for s in skills}
    with mp.get_context("spawn").Pool(a.jobs) as pool:
        for s, f, ok, fell in pool.imap(job, [(a.run, s, f, a.n, a.which) for s in skills for f in faults]):
            out[s][f] = dict(success=ok, fell=fell)
    print(f"{'':9s}" + "".join(f"{f:>12s}" for f in faults) + "    (success, and falls if any)")
    for s in skills:
        print(f"{s:9s}" + "".join(f"{v['success']:>7.0%}" + (f" f{v['fell']:.0%}".rjust(5) if v["fell"] else "     ") for v in out[s].values()))
    if len(faults) < len(FAULTS) or a.skills:
        return  # a partial look is not the run's result
    (rd / "faults.json").write_text(json.dumps(dict(faults=FAULTS, results=out), indent=1))


if __name__ == "__main__":
    main()
