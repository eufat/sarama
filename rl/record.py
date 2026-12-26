# SPDX-License-Identifier: GPL-3.0-only
"""Record "watch it learn" clips from a run's policy snapshots.

    rl/.venv/bin/python rl/record.py v3            # once, after training
    rl/.venv/bin/python rl/record.py v3 --watch    # keep up while training runs

Every snapshot (iteration 1, 2, 3, 5, 8, ...) is replayed on the same robots
with the same seeds, so the only thing that changes between clips is how far
training had got. The policy's exploration noise is off, so you see the movement the
robot would make; --noise adds it back, as the robots practised (the replays of runs v1
to v17 were recorded that way, which makes them look shakier than they are).

Output: rl/runs/<run>/replay.bin — uint32 header length, JSON header, then int16
poses [skill][snapshot][frame][robot][19]: x,y,z in mm, quaternion x32767,
joint angles x10000 rad.
"""

import argparse
import json
import struct
import sys
import time
from pathlib import Path

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from envs import SKILLS, BatchEnv, run_env_version  # noqa: E402
from ppo import PPO  # noqa: E402

SEED = 777


def clip(skill, snap_path, robots, seconds, every, version, noise=False):
    st = torch.load(snap_path, weights_only=True)
    p = PPO(52, 12, 1, 1)
    p.load(st)
    torch.manual_seed(SEED)
    env = BatchEnv([skill] * robots, seed=SEED, curriculum=False, version=version)
    o = env.obs()
    frames = []
    for t in range(int(seconds * 50)):
        if t % every == 0:
            q = env.qpos.copy()
            q[:, :2] -= env.origin[:, :2]
            frames.append(q)
        o, *_ = env.step(p.policy_only(o, deterministic=not noise))
    f = np.stack(frames)  # (F, R, 19)
    out = np.empty(f.shape, np.int16)
    out[..., 0:3] = np.clip(np.round(f[..., 0:3] * 1000), -32767, 32767)
    out[..., 3:7] = np.round(f[..., 3:7] * 32767)
    out[..., 7:] = np.clip(np.round(f[..., 7:] * 10000), -32767, 32767)
    return out


def pick(iters, limit):
    if len(iters) <= limit:
        return iters
    # Keep the first and last, and spread the rest evenly in log-iteration.
    idx = np.unique(np.round(np.geomspace(1, len(iters), limit)).astype(int) - 1)
    return [iters[i] for i in idx]


def record(run, robots, seconds, fps, limit, noise=False):
    rd = HERE / "runs" / run
    layout = json.loads((rd / "layout.json").read_text())
    skills = layout["skills"]
    # A set put together by assemble.py shows its own scorecard: a planned movement that no
    # training improved has no training numbers.
    card = rd / "scorecard-best.json"
    card = json.loads(card.read_text()) if "sources" in layout and card.exists() else {}
    snaps = {s: {int(p.stem[2:]): p for p in (rd / "snapshots" / s).glob("it*.pt")} for s in skills}
    common = sorted(set.intersection(*(set(v) for v in snaps.values())))
    if not common:
        return False
    iters = pick(common, limit)
    cache = rd / "clips"
    cache.mkdir(exist_ok=True)
    curves = json.loads((rd / "curves.json").read_text()) if (rd / "curves.json").exists() else {}
    every = 50 // fps
    blobs, stats = [], {}
    for s in skills:
        stats[s] = []
        rows = curves.get(s, [])
        for it in iters:
            f = cache / f"{s}-{it:05d}-{robots}-{seconds}-{fps}{'' if noise else '-still'}.npy"
            if not f.exists():
                np.save(f, clip(s, snaps[s][it], robots, seconds, every, run_env_version(rd, s), noise))
            blobs.append(np.load(f).tobytes())
            # Training-time numbers at that iteration, for the replay HUD.
            near = [r for r in rows if r["it"] <= it]
            row = near[-1] if near else None
            if s in card:
                row = dict(row or {}, **{k: card[s]["policy"][k] for k in ("success", "metric", "swing") if k in card[s]["policy"]})
            stats[s].append(row)
    head = dict(skills=skills, titles={s: SKILLS[s].title for s in skills},
                sim_only={s: SKILLS[s].sim_only if s != "jump" or run_env_version(rd, s) else "" for s in skills}, iterations=iters, robots=robots,
                frames=int(seconds * fps), fps=fps, scale=dict(pos=1000, quat=32767, joint=10000),
                stats=stats, run=run, body=layout.get("body", ""), recorded=time.strftime("%Y-%m-%d %H:%M"))
    hb = json.dumps(head).encode()
    hb += b" " * (-len(hb) % 2)  # int16 alignment
    tmp = rd / "replay.bin.tmp"
    tmp.write_bytes(struct.pack("<I", len(hb)) + hb + b"".join(blobs))
    tmp.replace(rd / "replay.bin")
    print(f"{run}: {len(iters)} iterations x {len(skills)} skills -> {(rd / 'replay.bin').stat().st_size / 1e6:.1f} MB "
          f"(iterations {iters[0]}..{iters[-1]})", flush=True)
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--robots", type=int, default=20)
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--max", type=int, default=28, help="most snapshots to include")
    ap.add_argument("--noise", action="store_true", help="keep the training noise on")
    ap.add_argument("--watch", action="store_true", help="re-record as new snapshots appear")
    a = ap.parse_args()
    while True:
        record(a.run, a.robots, a.seconds, a.fps, a.max, a.noise)
        if not a.watch:
            break
        time.sleep(30)


if __name__ == "__main__":
    main()
