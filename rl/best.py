# SPDX-License-Identifier: GPL-3.0-only
"""Pick each skill's best policy from a run's saved snapshots.

    rl/.venv/bin/python rl/best.py v7            # writes rl/runs/v7/best.pt
    rl/.venv/bin/python rl/evaluate.py v7 --which best

PPO does not improve every skill monotonically: one can peak, then drift while the
run goes on. This scores the final policy and the later snapshots of every skill on
fresh randomised robots and keeps the one with the best success rate less its roughness
(evaluate.py: wobble, shaking, drift, servo load). Selection uses its own seed, so the
scorecard from evaluate.py (a different seed) is an honest check of the picked policies, not
the selection itself. From environment version 8 the planned motion alone competes too, as
iteration 0, and half of the success counted is on robots with a fault (faults.py): the real
robot will have some.
"""

import argparse
import json
import multiprocessing as mp
import sys
from pathlib import Path

import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from evaluate import roughness, score  # noqa: E402  (first: envs puts sim/, which has its own evaluate.py, on the path)
from envs import run_env_version  # noqa: E402
from ppo import PPO  # noqa: E402
from faults import stressed  # noqa: E402

SELECT_SEED = 2024
PICK_FAULTS = ("horns", "weak", "slip", "slope", "heavy", "imu")


def policy(state):
    p = PPO(52, 12, 1, 1)  # load() resizes it to the saved policy
    p.load(state)
    return lambda o: p.policy_only(o)


def pick(job):
    """Score every candidate for one skill; returns its rows (without the policies) and the winner's state."""
    run, s, from_frac, n, restart = job
    torch.set_num_threads(1)
    rd = HERE / "runs" / run
    latest = torch.load(rd / "latest.pt", weights_only=True)
    final_it, ver = latest["iteration"], run_env_version(rd, s)
    cands = [(final_it, latest["ppo"][s])]
    for f in sorted((rd / "snapshots" / s).glob("it*.pt")):
        it = int(f.stem[2:])
        if from_frac * final_it <= it < final_it and it > restart:
            st = torch.load(f, weights_only=True)
            cands.append((it, dict(net=st["net"], norm=st["norm"])))
    if ver >= 8:  # iteration 0: the planned motion with no correction, which training must beat
        net = {k: v.clone() for k, v in latest["ppo"][s]["net"].items()}
        last = max(k for k in net if k.startswith("actor.") and k.endswith("weight"))
        net[last].zero_(), net[last.replace("weight", "bias")].zero_()
        cands.append((0, dict(net=net, norm=latest["ppo"][s]["norm"])))
    rows = []
    for it, st in cands:
        r = score(s, policy(st), n, seed=SELECT_SEED, version=ver)
        bad = r["success"]
        if ver >= 8:
            bad = sum(stressed(s, policy(st), f, n // 2, SELECT_SEED, ver)[0] for f in PICK_FAULTS) / len(PICK_FAULTS)
        rows.append((r["success"], it, r["metric"], st, roughness(s, r), bad))
    # One percent of success is worth one point of roughness.
    best = max(rows, key=lambda x: (50 * x[0] + 50 * x[5] - x[4], x[1]))
    return s, [dict(it=x[1], success=x[0], metric=x[2], roughness=x[4], stressed=x[5]) for x in rows], best[1], best[3]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--from-frac", type=float, default=0.3,
                    help="only consider snapshots after this fraction of the final iteration")
    ap.add_argument("--n", type=int, default=96)
    ap.add_argument("--jobs", type=int, default=7)
    ap.add_argument("--skills", default="", help="pick only these again, keep the other picks")
    a = ap.parse_args()
    rd = HERE / "runs" / a.run
    latest = torch.load(rd / "latest.pt", weights_only=True)
    skills = a.skills.split(",") if a.skills else json.loads((rd / "layout.json").read_text())["skills"]
    # Skills restarted from scratch during a run (restarts.json: skill -> iteration) only
    # consider snapshots taken after their restart.
    rs = rd / "restarts.json"
    restart = {k: v for k, v in json.loads(rs.read_text()).items() if isinstance(v, int)} if rs.exists() else {}
    picked, states, report = {}, {}, {}
    if a.skills:
        old = torch.load(rd / "best.pt", weights_only=True)
        picked, states, report = old["picked"], old["ppo"], json.loads((rd / "best.json").read_text())["candidates"]
    with mp.get_context("spawn").Pool(a.jobs) as pool:
        for s, rows, it, st in pool.imap(pick, [(a.run, s, a.from_frac, a.n, restart.get(s, -1)) for s in skills]):
            picked[s], states[s], report[s] = it, st, rows
            for r in sorted(rows, key=lambda r: r["it"]):
                print(f"{s:8s} it {r['it']:5d}  success {r['success']:5.0%}  metric {r['metric']:8.3f}  with a fault {r['stressed']:5.0%}  roughness {r['roughness']:5.1f}"
                      + ("  <- picked" if r["it"] == it else ""), flush=True)
    torch.save(dict(ppo=states, curves=latest["curves"], iteration=latest["iteration"], picked=picked), rd / "best.pt")
    (rd / "best.json").write_text(json.dumps(dict(picked=picked, candidates=report), indent=2))
    print("picked:", picked, flush=True)


if __name__ == "__main__":
    main()
