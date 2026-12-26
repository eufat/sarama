# SPDX-License-Identifier: GPL-3.0-only
"""Turn trained emote policies into keyframe tables the ESP32 can play without a network.

    rl/.venv/bin/python rl/keyframes.py v7            # -> runs/v7/keyframes.json and emotes.h
    rl/.venv/bin/python rl/keyframes.py v7 --which best

Small robot dogs such as Petoi's Bittle play their tricks from short tables of joint
angles that the firmware interpolates (see EMOTES.md); they run no network for them.
This does the same for sarama. Each emote policy is run on the nominal robot with its
clock starting at phase 0, as the firmware would start it, and its joint targets are
recorded every 20 ms step. The first 2 s (the approach) are reduced to the fewest
frames whose straight-line interpolation stays within --tol degrees of the policy,
each frame with its own time, like Petoi's per-frame delay. Several policies do their
whole move in about 0.1 s and the order of the legs matters, so fixed-interval frames
do not work. After 2 s the table holds the pose, or for the wave, nod and look around
loops one clock cycle, reduced the same way.

The table is then played open loop (no feedback, no network) on randomised robots,
like the scorecard, twice: with the full mechanical joint range the policies trained
with, and as the firmware would play it: whole degrees, clipped to gait.h's soft limits.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from envs import DT, HOME, SKILLS, BatchEnv, run_env_version  # noqa: E402
from ppo import PPO  # noqa: E402

SOFT_LO = np.radians(np.tile([-13, 6, 20], 4))  # firmware/sarama/gait.h lo[], hi[]
SOFT_HI = np.radians(np.tile([7, 46, 88], 4))
APPROACH_S = 2.0  # a whole number of cycles at 1 Hz and 0.5 Hz, so the loop starts at phase 0
HOLD_BLEND_S = 0.25
PERIODIC = {"wave", "nod", "look"}
JOINTS = [f"{leg}{j}" for leg in ("FL", "FR", "RL", "RR") for j in "AHK"]


def load(run, skill, which):
    p = PPO(52, 12, 1, 1)
    p.load(torch.load(HERE / "runs" / run / f"{which}.pt", weights_only=True)["ppo"][skill])
    return lambda o: p.policy_only(o)


def dense(skill, policy, version, n=16):
    """Joint targets of the nominal robot at every step, clock starting at phase 0.

    The n robots start from slightly different joint angles, so their motions differ a
    little. The table follows the one robot closest to the median of all of them: a
    joint-by-joint median mixes robots into a pose none of them made (the v9 wave's paw
    came out 9 mm lower than any robot's, and the table failed half its tests).
    """
    env = BatchEnv([skill] * n, seed=7, randomize=False, curriculum=False, version=version)
    env.phase[:] = 0
    o = env.obs()
    out = []
    for _ in range(env.episode_steps[0]):
        o, *_ = env.step(policy(o))
        out.append(env.target.copy())  # applied from k*DT to (k+1)*DT
    T = np.array(out)
    i = int(np.argmin(np.abs(T - np.median(T, 1, keepdims=True)).mean((0, 2))))
    return T[:, i]


def simplify(ts, q, tol):
    """Fewest frames whose linear interpolation stays within tol of q in every joint
    (Ramer-Douglas-Peucker with the max norm)."""
    keep, stack = {0, len(ts) - 1}, [(0, len(ts) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        w = ((ts[i + 1:j] - ts[i]) / (ts[j] - ts[i]))[:, None]
        err = np.abs(q[i + 1:j] - (q[i] + w * (q[j] - q[i]))).max(1)
        k = int(np.argmax(err))
        if err[k] > tol:
            m = i + 1 + k
            keep.add(m)
            stack += [(i, m), (m, j)]
    idx = sorted(keep)
    return ts[idx], q[idx]


def extract(skill, policy, tol, version):
    d = dense(skill, policy, version)
    k0 = round(APPROACH_S / DT)
    at, aq = simplify(np.arange(k0 + 1) * DT, d[:k0 + 1], tol)
    out = dict(approach_t=at, approach=aq)
    late = d[k0:]
    if skill in PERIODIC:
        per = round(1 / (SKILLS[skill].clock_hz * DT))  # steps per cycle
        cycles = len(late) // per
        cyc = np.median(late[:cycles * per].reshape(cycles, per, 12), 0)
        ct, cq = simplify(np.arange(per + 1) * DT, np.concatenate([cyc, cyc[:1]]), tol)
        out.update(cycle_t=ct[:-1], cycle=cq[:-1], cycle_s=per * DT)
    else:
        out["hold"] = np.median(late, 0)
    return out


def _interp(ts, q, t):
    i = np.clip(np.searchsorted(ts, t, side="right") - 1, 0, len(ts) - 2)
    w = np.clip((t - ts[i]) / (ts[i + 1] - ts[i]), 0, 1)[:, None]
    return q[i] + w * (q[i + 1] - q[i])


def table_target(kf, t):
    """Joint targets at time t (s, one per robot) from the table, as the firmware would play it."""
    at, aq = kf["approach_t"], kf["approach"]
    q = _interp(at, aq, np.minimum(t, at[-1]))
    end = at[-1]
    if "cycle" in kf:
        ct = np.append(kf["cycle_t"], kf["cycle_s"])
        cq = np.concatenate([kf["cycle"], kf["cycle"][:1]])
        later = _interp(ct, cq, np.mod(t - end, kf["cycle_s"]))
    else:
        b = np.clip((t - end) / HOLD_BLEND_S, 0, 1)[:, None]
        later = (1 - b) * aq[-1] + b * kf["hold"]
    return np.where((t > end)[:, None], later, q)


def play(skill, kf, version, n=96, seed=12345):
    """Open-loop playback on randomised robots; success rate as in the scorecard."""
    env = BatchEnv([skill] * n, seed=seed, curriculum=False, version=version)
    env.phase[:] = 0  # the emote's clock starts with the emote
    first = [None] * n
    for _ in range(env.episode_steps[0]):
        q = table_target(kf, env.t * DT)
        _, _, done, _, info = env.step((q - HOME) / env.scale)
        k = 0
        for i in np.where(done)[0]:
            if first[i] is None:
                first[i] = info[k]
            k += 1
    rows = [f for f in first if f is not None]
    return float(np.mean([r[4] for r in rows])), float(np.mean([r[3] for r in rows]))


def firmware(kf):
    """As the ESP32 would store it: whole degrees inside gait.h's soft limits."""
    def fw(a):
        return np.radians(np.round(np.degrees(np.clip(a, SOFT_LO, SOFT_HI))))
    return {k: (fw(v) if k in ("approach", "cycle", "hold") else v) for k, v in kf.items()}


def c_header(run, tables):
    lines = [
        "// SPDX-License-Identifier: GPL-3.0-only",
        f"// Generated by rl/keyframes.py from training run {run}. Do not edit by hand.",
        "// Emote keyframes: joint angles in whole degrees, A,H,K for FL,FR,RL,RR (the same",
        "// angles as gait.h's q[]), clipped to gait.h's soft limits. Start the emote from the",
        "// standing pose, interpolate linearly between frames by their times, then hold the",
        "// last frame (cycle == 0) or loop the cycle frames every cycle_ms. Simulation-checked",
        "// only: see rl/runs/<run>/keyframes.json for the open-loop results.",
        "#pragma once",
        "#include <stdint.h>",
        "",
        "struct Emote {",
        "  const char *name;",
        "  uint8_t approach;        // frames from the start, times in ms since the start",
        "  uint8_t cycle;           // 0: hold after the approach; else frames in one loop",
        "  uint16_t cycle_ms;       // loop period; loop frame times are ms since the loop began",
        "  const uint16_t *ms;      // approach then cycle frame times",
        "  const int8_t (*deg)[12]; // approach then cycle (or hold) frames",
        "};",
        "",
    ]
    entries = []
    for name, kf in tables.items():
        times = list(kf["approach_t"])
        rows = list(kf["approach"])
        if "cycle" in kf:
            times += list(kf["cycle_t"])
            rows += list(kf["cycle"])
        ident = f"EMOTE_{name.upper()}"
        lines.append(f"static const uint16_t {ident}_MS[] = {{" + ", ".join(str(int(round(t * 1000))) for t in times) + "};")
        lines.append(f"static const int8_t {ident}_DEG[][12] = {{")
        for r in rows:
            lines.append("  {" + ", ".join(f"{int(round(v)):4d}" for v in np.degrees(r)) + "},")
        lines.append("};")
        cyc = len(kf["cycle"]) if "cycle" in kf else 0
        cms = int(round(kf.get("cycle_s", 0) * 1000))
        entries.append(f'  {{"{name}", {len(kf["approach"])}, {cyc}, {cms}, {ident}_MS, {ident}_DEG}},')
    lines += ["", "static const Emote EMOTES[] = {", *entries, "};", ""]
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--which", default="latest", choices=["latest", "best"])
    ap.add_argument("--skills", default="")
    ap.add_argument("--tol", type=float, default=2.0, help="max interpolation error, degrees")
    a = ap.parse_args()
    rd = HERE / "runs" / a.run
    skills = a.skills.split(",") if a.skills else json.loads((rd / "layout.json").read_text())["skills"]
    skills = [s for s in skills if SKILLS[s].pose]
    report, tables = {}, {}
    for s in skills:
        ver = run_env_version(rd, s)
        kf = extract(s, load(a.run, s, a.which), np.radians(a.tol), ver)
        fw = firmware(kf)
        mech_ok, mech_m = play(s, kf, ver)
        fw_ok, fw_m = play(s, fw, ver)
        keys = [k for k in ("approach", "cycle", "hold") if k in kf]
        clip = float(np.mean(np.concatenate([np.abs(np.atleast_2d(kf[k]) - np.atleast_2d(fw[k])).ravel() for k in keys])))
        nframes = len(kf["approach"]) + (len(kf["cycle"]) if "cycle" in kf else 1)
        report[s] = dict(keyframes_full_range=dict(success=mech_ok, metric=mech_m),
                         keyframes_firmware=dict(success=fw_ok, metric=fw_m),
                         frames=nframes, bytes=nframes * 14,
                         mean_change_from_soft_limits_deg=float(np.degrees(clip)),
                         table={k: (np.round(np.degrees(v), 1).tolist() if k in keys
                                    else (np.round(v * 1000).astype(int).tolist() if isinstance(v, np.ndarray)
                                          else round(v * 1000))) for k, v in kf.items()})
        tables[s] = fw
        print(f"{s:6s} {nframes:2d} frames  open loop: full range {mech_ok:5.0%} ({mech_m:6.1f})   "
              f"firmware limits {fw_ok:5.0%} ({fw_m:6.1f})   mean clip {np.degrees(clip):4.1f} deg", flush=True)
    (rd / "keyframes.json").write_text(json.dumps(dict(joints=JOINTS, tol_deg=a.tol, emotes=report), indent=1))
    (rd / "emotes.h").write_text(c_header(a.run, tables))
    print(f"wrote {rd / 'keyframes.json'} and {rd / 'emotes.h'}")


if __name__ == "__main__":
    main()
