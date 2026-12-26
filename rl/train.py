# SPDX-License-Identifier: GPL-3.0-only
"""Train every sarama skill at once and stream all robots live to a browser.

    rl/.venv/bin/python rl/train.py                       # all skills, 128 robots each
    rl/.venv/bin/python rl/train.py --skills walk --per-skill 512
    open http://localhost:8765

Layout: W worker processes each own one MuJoCo scene holding a slice of every
skill's robots. Observations, actions and poses travel through shared memory;
the pipes only carry "step" and the finished-episode summaries. The main process
runs one PPO learner per skill and an HTTP server for the live view.
"""

import argparse
import json
import multiprocessing as mp
import os
import sys
import threading
import time
from collections import deque
from multiprocessing import shared_memory
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
# Plain list (no imports of mujoco here): the default skills, kept equal to envs.DEFAULT_SKILLS.
DEFAULT_SKILLS = ["walk", "trot", "back", "side", "turn", "balance", "recover", "wave", "sit", "lie",
                  "shake", "bow", "nod", "look", "pee"]

OBS_DIM, ACT_DIM = 90, 12  # env8.CRITIC_DIM: the policy sees the first 52
HIDDEN = (128, 64)  # small enough for the ESP32: 16,000 weights a skill
FIELDS = {"obs": OBS_DIM, "act": ACT_DIM, "rew": 1, "done": 1, "tout": 1, "pose": 19}
# Log-spaced so the first iterations — where behaviour changes fastest — are dense.
SNAPSHOTS = sorted({1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 20, 25, 30, 40, 50, 60, 75, 100, 125, 150,
                    200, 250, 300, 400, 500, 600, 750, 1000, 1250, 1500, 2000, 2500, 3000,
                    4000, 5000, 6000, 8000, 10000})


def attach(names, n):
    shms = {k: shared_memory.SharedMemory(name=names[k]) for k in FIELDS}
    arrs = {k: np.ndarray((n, FIELDS[k]), np.float32, shms[k].buf) for k in FIELDS}
    return shms, arrs


def worker(lo, hi, skills, seed, names, n_total, conn, version):
    os.environ["OMP_NUM_THREADS"] = "1"
    import envs

    env = envs.BatchEnv(skills, seed=seed, version=version)
    shms, A = attach(names, n_total)
    A = {k: v[lo:hi] for k, v in A.items()}

    def publish(o):
        A["obs"][:] = o
        p = env.qpos.copy()
        p[:, :2] -= env.origin[:, :2]  # poses are sent relative to each robot's own spot
        A["pose"][:] = p

    publish(env.obs())
    conn.send("ready")
    while True:
        cmd = conn.recv()
        if cmd == "step":
            o, r, d, to, info = env.step(A["act"].astype(np.float64))
            A["rew"][:, 0], A["done"][:, 0], A["tout"][:, 0] = r, d, to
            publish(o)
            conn.send(info)
        else:
            break
    for s in shms.values():
        s.close()


class Live:
    """Ring buffer of recent poses + training curves, served over HTTP."""

    def __init__(self, layout, keep=150):
        self.lock = threading.Lock()
        self.frames = deque(maxlen=keep)
        self.next_id = 0
        self.layout = layout
        self.curves = {s: [] for s in layout["skills"]}
        self.status = {}

    def push(self, pose, iteration):
        blob = pose.astype(np.float32).tobytes()
        with self.lock:
            self.frames.append((self.next_id, iteration, blob))
            self.next_id += 1

    def frames_since(self, since, limit=60):
        with self.lock:
            fr = [f for f in self.frames if f[0] > since]
        if len(fr) > limit:  # viewer fell behind: jump to the most recent stretch
            fr = fr[-limit:]
        return fr


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--skills", default=",".join(DEFAULT_SKILLS))
    ap.add_argument("--per-skill", type=int, default=160)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--horizon", type=int, default=32)
    ap.add_argument("--iters", type=int, default=3000)
    ap.add_argument("--minutes", type=float, default=0, help="stop after this wall time (0 = off)")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--run", default="", help="run folder name under rl/runs")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--init-from", default="",
                    help="start each skill from other runs' policies: RUN[,RUN...] (best.pt if present, "
                         "else latest.pt; the first run that has the skill wins)")
    ap.add_argument("--init-map", default="",
                    help="with --init-from: start a skill from another skill's policy, e.g. trot:walk")
    ap.add_argument("--init-skip", default="",
                    help="with --init-from: skills that start fresh instead (comma-separated)")
    ap.add_argument("--init-std", type=float, default=0.5,
                    help="with --init-from: cap the inherited exploration noise at this std")
    ap.add_argument("--noise", type=float, default=0.5, help="exploration noise a new policy starts with (std)")
    ap.add_argument("--entropy", type=float, default=0.001, help="reward for keeping that noise")
    a = ap.parse_args()

    import torch
    from env8 import ACTOR_DIM
    from envs import ENV_VERSION, SKILLS, run_env_version
    from ppo import PPO

    torch.manual_seed(a.seed)
    skills = a.skills.split(",")
    for s in skills:
        assert s in SKILLS, f"unknown skill {s}; choose from {list(SKILLS)}"
    W = a.workers
    assert a.per_skill % W == 0, "--per-skill must be a multiple of --workers"
    per_w = a.per_skill // W
    K = per_w * len(skills)
    N = K * W
    # Global robot index = worker-major, skill blocks inside each worker.
    assign = [skills[(i % K) // per_w] for i in range(N)]
    idx = {s: np.array([i for i in range(N) if assign[i] == s]) for s in skills}
    run = HERE / "runs" / (a.run or time.strftime("%Y%m%d-%H%M%S"))
    # A resumed run keeps the environment version it was started with.
    version = run_env_version(run) if a.resume and (run / "layout.json").exists() else ENV_VERSION
    assert version >= 8, "runs before environment version 8 can be replayed and scored, not trained further"
    run.mkdir(parents=True, exist_ok=True)

    shms = {k: shared_memory.SharedMemory(create=True, size=N * d * 4) for k, d in FIELDS.items()}
    names = {k: s.name for k, s in shms.items()}
    _, A = attach(names, N)
    ctx = mp.get_context("spawn")
    conns, procs = [], []
    for w in range(W):
        p_conn, c_conn = ctx.Pipe()
        sl = assign[w * K:(w + 1) * K]
        pr = ctx.Process(target=worker, args=(w * K, (w + 1) * K, sl, a.seed * 1000 + w, names, N, c_conn, version),
                         daemon=True)
        pr.start()
        conns.append(p_conn)
        procs.append(pr)
    for c in conns:
        assert c.recv() == "ready"

    layout = dict(n=N, skills=skills, titles={s: SKILLS[s].title for s in skills},
                  sim_only={s: SKILLS[s].sim_only for s in skills},
                  robot_skill=[skills.index(s) for s in assign],
                  robot_slot=[int(np.where(idx[assign[i]] == i)[0][0]) for i in range(N)],
                  per_skill=a.per_skill, run=run.name, env_version=version, body=os.environ.get("SARAMA_BODY", ""),
                  init_from=a.init_from or None, init_skip=a.init_skip or None,
                  init_map=a.init_map or None)
    (run / "layout.json").write_text(json.dumps(layout))
    live = Live(layout)
    from server import serve
    serve(a.port, live)
    print(f"live view: http://localhost:{a.port}   run: {run}", flush=True)

    # The corrections start at nothing, so iteration 1 is the planned motion plus noise.
    ppo = {s: PPO(OBS_DIM, ACT_DIM, a.per_skill, a.horizon, init_std=a.noise, entropy=a.entropy,
                  actor_dim=ACTOR_DIM, hidden=HIDDEN) for s in skills}
    start_it = 1
    if a.resume and (run / "latest.pt").exists():
        ck = torch.load(run / "latest.pt", weights_only=True)
        for s in skills:
            ppo[s].load(ck["ppo"][s])
        live.curves = ck["curves"]
        start_it = ck["iteration"] + 1
    elif a.init_from:
        cks = []
        for name in a.init_from.split(","):
            src = HERE / "runs" / name
            cks.append((name, torch.load(src / "best.pt" if (src / "best.pt").exists() else src / "latest.pt",
                                         weights_only=True)["ppo"]))
        skip = set(a.init_skip.split(",")) if a.init_skip else set()
        src_of = {s: s for s in skills}
        src_of.update(dict(m.split(":") for m in a.init_map.split(",")) if a.init_map else {})
        loaded = []
        for s in skills:
            hit = next(((n, c) for n, c in cks if src_of[s] in c), None)
            if hit and s not in skip:
                ppo[s].load(hit[1][src_of[s]])
                loaded.append(f"{s}<-{hit[0]}" + ("" if src_of[s] == s else f":{src_of[s]}"))
                with torch.no_grad():  # less inherited exploration noise: it shows as shaking
                    ppo[s].net.log_std.clamp_(max=float(np.log(a.init_std)))
        print(f"initialised: {loaded}", flush=True)
    for s in skills:
        (run / "snapshots" / s).mkdir(parents=True, exist_ok=True)

    window = {s: deque(maxlen=max(64, a.per_skill)) for s in skills}
    from concurrent.futures import ThreadPoolExecutor
    pool = ThreadPoolExecutor(len(skills))
    t0 = time.time()
    steps = 0
    try:
        for it in range(start_it, a.iters + 1):
            for s in skills:
                if it in SNAPSHOTS:
                    torch.save(dict(net=ppo[s].net.state_dict(), norm=ppo[s].norm.state(), iteration=it),
                               run / "snapshots" / s / f"it{it:05d}.pt")
            torch.set_num_threads(1)
            tm = np.zeros(4)
            for t in range(a.horizon):
                c0 = time.perf_counter()
                for s in skills:
                    A["act"][idx[s]] = ppo[s].act(A["obs"][idx[s]])
                c1 = time.perf_counter()
                for c in conns:
                    c.send("step")
                for c in conns:
                    for info in c.recv():
                        window[info[0]].append(info)
                c2 = time.perf_counter()
                for s in skills:
                    ppo[s].record(A["rew"][idx[s], 0], A["done"][idx[s], 0], A["tout"][idx[s], 0])
                live.push(A["pose"], it)
                steps += N
                tm += [c1 - c0, c2 - c1, time.perf_counter() - c2, 0]
            c3 = time.perf_counter()
            # One thread per skill: the learners share nothing, and torch releases
            # the GIL inside each op, so the updates overlap on the idle cores.
            torch.set_num_threads(max(1, 8 // len(skills)))
            last = {s: A["obs"][idx[s]].copy() for s in skills}
            logs = dict(zip(skills, pool.map(lambda s: ppo[s].update(last[s]), skills)))
            tm[3] = time.perf_counter() - c3
            el = time.time() - t0
            line = [f"it {it:5d}  {steps / el:7.0f} steps/s  {el / 60:5.1f} min"]
            if os.environ.get("TIMING"):
                line.append("act %.0f  step %.0f  rec %.0f  update %.0f ms" % tuple(tm * 1000))
            with live.lock:
                for s in skills:
                    w = window[s]
                    if not w:
                        continue
                    row = dict(it=it, ret=float(np.mean([x[1] for x in w])),
                               metric=float(np.mean([x[3] for x in w])),
                               success=float(np.mean([x[4] for x in w])),
                               len=float(np.mean([x[2] for x in w])), std=logs[s]["std"])
                    for key in w[0][5]:
                        row[key] = float(np.mean([x[5][key] for x in w]))
                    live.curves[s].append(row)
                    line.append(f"{s} ret {row['ret']:6.1f} m {row['metric']:6.3f} ok {row['success']:.2f}")
                live.status = dict(iteration=it, steps=steps, minutes=el / 60, sps=steps / el,
                                   robots=N)
            print(" | ".join(line), flush=True)
            if it % 25 == 0 or it == a.iters:
                torch.save(dict(ppo={s: ppo[s].state() for s in skills}, curves=live.curves,
                                iteration=it), run / "latest.pt")
                (run / "curves.json").write_text(json.dumps(live.curves))
            if a.minutes and el > a.minutes * 60:
                break
    finally:
        torch.save(dict(ppo={s: ppo[s].state() for s in skills}, curves=live.curves,
                        iteration=it), run / "latest.pt")
        (run / "curves.json").write_text(json.dumps(live.curves))
        for s in skills:
            torch.save(dict(net=ppo[s].net.state_dict(), norm=ppo[s].norm.state(), iteration=it),
                       run / "snapshots" / s / f"it{it:05d}.pt")
        for c in conns:
            try:
                c.send("close")
            except OSError:
                pass
        for p in procs:
            p.join(timeout=2)
        for s in shms.values():
            s.close()
            s.unlink()


if __name__ == "__main__":
    main()
