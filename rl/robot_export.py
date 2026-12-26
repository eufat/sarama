# SPDX-License-Identifier: GPL-3.0-only
"""Everything the real robot needs from training: servo angles, and code that plays them.

    rl/.venv/bin/python rl/robot_export.py current

Writes into rl/mg996/clip/robot/ (sarama_motion.h, the player, is hand-written and stays), or with
SARAMA_BODY=mg996, the screwed robot, into rl/mg996/robot/, where it also puts a copy of the player:
  servo_angles.csv  every movement, every 20 ms: joint angles, servo horn angles and pulses
  SERVOS.md         the range, speed and load of all twelve servos in every movement,
                    checked against the firmware's limits
  sarama_data.h     the plans and the correction networks (16-bit weights) for the ESP32
and compiles the player on this computer to check that it gives the same angles as the
simulation.
"""
import argparse
import csv
import json
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import evaluate as ev  # noqa: E402  (first: envs puts sim/, which has its own evaluate.py, on the path)
import motions as M  # noqa: E402
from env8 import CORR, SKILLS8  # noqa: E402
from envs import DT, ENV_VERSION, HOME, SOFT_HI, SOFT_LO, BatchEnv, run_env_version  # noqa: E402
from keyframes import _interp, simplify  # noqa: E402
from model import JNT_HI, JNT_LO, JOINTS  # noqa: E402
from robots import DATA, MG996, RELEASE, R  # noqa: E402

OUT = DATA
SERVO = list(csv.DictReader((RELEASE / "assembly" / "Servo-map.csv").open(encoding="utf-8-sig")))
SIGN = np.array([int(r["assumed_sign"]) for r in SERVO])
assert [r["corner"] + r["axis"] for r in SERVO] == JOINTS
assert np.allclose([float(r["home_deg"]) for r in SERVO], np.degrees(HOME), atol=0.01)
# rad per step of the 16-bit plans, up to 94 degrees. 1e-4 was too coarse: lying down, the network fed the rounding
# back to itself until the angles were 0.11 degrees off.
PLAN_UNIT = 5e-5
NAMES = dict(walk="Walk", trot="Trot", back="Walk backwards", side="Sidestep", turn="Turn in place",
             balance="Balance under pushes", recover="Fall recovery", wave="Wave", sit="Sit", lie="Lie down",
             shake="Shake hands", bow="Play bow", nod="Nod", look="Look around", pee="Leg lift")
# MG90S data sheet (TowerPro): 1.8 kg cm stall and 0.1 s per 60 degrees at 4.8 V.
# MG996R: 11 kg cm and 0.14 s per 60 degrees at 6 V.
STALL = R.tau if MG996 else 1.8 * 9.81 / 100
UNLOADED = 60 / 0.14 if MG996 else 600  # degrees a second
# Speeds shown in the tables, m/s and rad/s: slowest, middle, fastest.
SPEEDS = (dict(walk=(0.05, 0.08, 0.10), trot=(0.10, 0.15, 0.20), back=(-0.05, -0.09, -0.13), side=(0.05, -0.05), turn=(0.85, -0.85)) if MG996 else
          dict(walk=(0.04, 0.06, 0.08), trot=(0.08, 0.11, 0.135), back=(-0.04, -0.065, -0.09), side=(0.04, -0.04), turn=(0.75, -0.75)))


def horn(q):
    """Servo horn angle in degrees, 90 at home (1500 us), 10 us a degree."""
    return 90 + SIGN * np.degrees(q - HOME)


def pulses(q):
    return np.clip(1500 + SIGN * np.degrees(q - HOME) * 10, 1000, 2000)


def play(skill, policy, version, cmd=None, n=1, randomize=False, seed=11):
    """Run the movement; returns joint targets (T, n, 12) and quarter-second-average torques."""
    env = BatchEnv([skill] * n, seed=seed, randomize=randomize, curriculum=False, version=version)
    env.phase[:] = 0
    if not randomize:
        env.yaw0[:] = 0
        env.qpos[:, 3:7], env.qpos[:, 7:] = [1, 0, 0, 0], HOME
        if skill != "recover":  # that one starts from the folded pose
            env.target[:] = HOME
    if cmd is not None:
        env.cmd[:] = cmd
    env._plan()
    o, q, u, heat, alive = env.obs(), [], [], np.zeros((n, 12)), np.ones(n, bool)
    for _ in range(env.episode_steps[0] - 1):
        o, _, done, _, _ = env.step(policy(o))
        alive &= ~done
        heat += 0.08 * (np.abs(env.ctrl) - heat)
        q.append(env.target.copy())
        u.append(np.where(alive[:, None], heat, 0))
    return np.array(q), np.array(u)


def f32(v):
    s = f"{float(v):.7g}"
    return s + ("f" if "." in s or "e" in s else ".f")


def _measured(job):
    run, s, which = job
    p = ev.load(run, s, which)
    return play(s, lambda o: p.policy_only(o), run_env_version(HERE / "runs" / run, s), None, n=48, randomize=True)


def flist(a):
    return "{" + ", ".join(f32(v) for v in np.ravel(a)) + "}"


def quantise(w):
    k = np.abs(w).max() / 32767
    return np.round(w / k).astype(int), k


def keyframes(skill, cmd=None, tol=1.0):
    """The planned movement as a short list of (ms, 12 joint angles in whole degrees) that a
    controller with no network can play by straight-line interpolation. Gaits: one stride."""
    if skill in M.EMOTES:
        q = np.clip(M.emote_table(M.EMOTES[skill])[0], SOFT_LO, SOFT_HI)
        t, k = simplify(np.arange(len(q)) * DT, q, np.radians(tol))
    elif skill in ("balance", "recover"):  # one slow move, then hold
        q = play(skill, lambda o: np.zeros((len(o), 12)), ENV_VERSION)[0][:150, 0]
        t, k = simplify((np.arange(len(q)) + 1) * DT, q, np.radians(tol))
    else:
        g = {a: np.repeat(v, 241, 0) for a, v in M.gait_arrays([M.GAITS[skill]]).items()}
        z, c = np.zeros(241), np.full(241, cmd)
        fixed = np.full(241, SKILLS8[skill].fixed_roll)
        ph = np.linspace(0, 1, 241)
        q, _ = M.gait_ref(g, ph, z if skill in ("side", "turn") else c, c if skill == "side" else z,
                          c if skill == "turn" else z, np.ones(241), fixed)
        q = np.clip(q, SOFT_LO, SOFT_HI)
        if fixed[0]:
            q[:, 0::3] = HOME[0]
        t, k = simplify(ph / M.GAITS[skill].hz, q, np.radians(tol))
    return t, np.round(np.degrees(k))


def _table_test(job):
    """Play the whole-degree keyframes with no sensors and no network on 96 random robots."""
    skill, cmd = job
    t, k = keyframes(skill, cmd)
    env = BatchEnv([skill] * 96, seed=77, curriculum=False, version=ENV_VERSION)
    if cmd is not None:
        env.cmd[:] = cmd
    first, T = [None] * env.n, env.episode_steps[0]
    for i in range(T):
        now = (i + 1) * DT
        if cmd is None:
            q = np.radians(_interp(t, k, np.array([now])))
            env.play = np.repeat(q, env.n, 0)
        else:  # loop the stride, grown from standing and shrunk back to it
            q = np.radians(_interp(t, k, np.array([now % t[-1]])))
            amp = float(M.ease(now / 0.6) * M.ease((T * DT - 0.3 - now) / 0.6))
            env.play = np.repeat(HOME + amp * (q - HOME), env.n, 0)
        _, _, done, _, info = env.step(np.zeros((env.n, 12)))
        for j, d in zip(info, np.where(done)[0]):
            if first[d] is None:
                first[d] = j
    rows = [f for f in first if f is not None]
    return float(np.mean([r[4] for r in rows])), float(np.mean([r[3] for r in rows]))


def body_lines():
    """What sarama_motion.h and control/core/pilot.h must know about a body other than r0.1's."""
    if not MG996:
        return []
    size = dict(THIGH=R.thigh, SHIN=R.shin, ROLL_ARM=R.side, STAND=R.stand, HIP_X=R.hip_x, HIP_Y=R.hip_y, FOOT_Y=R.foot_y)
    v = dict(WALK_V=(.05, .10), TROT_V=(.10, .20), BACK_V=(.05, .13), SIDE_V=(.03, .08), TURN_V=(.5, 1.2))
    return ['#define SARAMA_BODY "MG996R"', "constexpr float " + ", ".join(f"{k} = {f32(x)}" for k, x in size.items()) + ";",
            "#define SARAMA_SPEEDS", "constexpr float " + ", ".join(f"{k}[2] = {flist(x)}" for k, x in v.items()) + f", STEER_MORE = {f32(R.steer_more)};"]


def data_header(run, skills, nets):
    L = ["// SPDX-License-Identifier: GPL-3.0-only",
         f"// Generated by rl/robot_export.py from training run {run}. Do not edit by hand.",
         "#pragma once", f"#define SARAMA_PLAN_UNIT {PLAN_UNIT:.0e}f", "#include <math.h>", "#include <stdint.h>", "", "namespace sarama {", *body_lines(),
         f"enum {{ {', '.join(s.upper() for s in skills)}, SKILL_COUNT }};",
         f"const float HOME[12] = {flist(HOME)};",
         "const int SIGN[12] = {" + ", ".join(map(str, SIGN)) + "};",
         "struct GaitPlan { float hz, duty, off[4], lift, drop, gain, x0, nose, push, sway, sway_ph, ramp, yaw_p, yaw_max; bool fixed_roll; };",
         "enum Moves { STILL, FORWARD, SIDEWAYS, TURNING };",
         "// A 52-128-64-12 network with ELU units; weights are 16-bit with one scale per layer.",
         "struct Net {",
         "  const float *mean, *inv_std;  // input normalisation",
         "  const int16_t *w0, *w1, *w2; float k0, k1, k2; const float *b0, *b1, *b2;",
         "  static void layer(const int16_t *w, float k, const float *b, const float *x, int n, float *y, int m, bool elu) {",
         "    for (int i = 0; i < m; i++) {",
         "      float s = 0;",
         "      for (int j = 0; j < n; j++) s += w[i * n + j] * x[j];",
         "      s = s * k + b[i];",
         "      y[i] = elu && s < 0 ? expf(s) - 1 : s;",
         "    }",
         "  }",
         "  void run(const float *o, float *out) const {",
         "    float x[52], h1[128], h2[64];",
         "    for (int i = 0; i < 52; i++) x[i] = fminf(5, fmaxf(-5, (o[i] - mean[i]) * inv_std[i]));",
         "    layer(w0, k0, b0, x, 52, h1, 128, true);",
         "    layer(w1, k1, b1, h1, 128, h2, 64, true);",
         "    layer(w2, k2, b2, h2, 64, out, 12, false);",
         "  }",
         "};",
         "struct Skill { const char *name; int frames; const int16_t (*table)[12]; bool is_gait; Moves moves; GaitPlan gait;",
         "               float lo[3], hi[3], corr[3], alpha, slew, from[12], wait, rise, front_lag, stance[12]; const Net *net; int off_from, off_to, off_joints; };", ""]
    rows = []
    for s in skills:
        c = SKILLS8[s]
        st = nets[s]
        # The emotes that no correction improved (best.py iteration 0) carry no network.
        parts, plain = {}, not st["net"]["actor.4.weight"].any()
        for i, k in enumerate(("actor.0", "actor.2", "actor.4") if not plain else ()):
            q, scale = quantise(st["net"][k + ".weight"].numpy())
            L.append(f"static const int16_t {s}_w{i}[] = {{" + ",".join(map(str, q.ravel())) + "};")
            L.append(f"static const float {s}_b{i}[] = {flist(st['net'][k + '.bias'].numpy())};")
            parts[i] = scale
        mean, var = np.array(st["norm"]["mean"])[:52], np.array(st["norm"]["var"])[:52]
        if not plain:
            L.append(f"static const float {s}_mean[] = {flist(mean)};")
            L.append(f"static const float {s}_inv[] = {flist(1 / np.sqrt(var + 1e-8))};")
            L.append(f"static const Net {s}_net = {{{s}_mean, {s}_inv, {s}_w0, {s}_w1, {s}_w2, " +
                     ", ".join(f32(parts[i]) for i in range(3)) + f", {s}_b0, {s}_b1, {s}_b2}};")
        table, frames = "nullptr", 0
        if c.pose:
            q = np.clip(M.emote_table(M.EMOTES[s])[0], SOFT_LO, SOFT_HI)
            frames, table = len(q), f"{s}_plan"
            assert np.abs(q).max() / PLAN_UNIT < 32767
            L.append(f"// {NAMES[s]}: joint angles in {PLAN_UNIT:.0e} rad every 20 ms, A H K for FL FR RL RR.")
            L.append(f"static const int16_t {s}_plan[][12] = {{" +
                     ",".join("{" + ",".join(map(str, np.round(r / PLAN_UNIT).astype(int))) + "}" for r in q) + "};")
        g = M.GAITS.get(s, M.GAITS["walk"])
        lo, hi = (SOFT_LO, SOFT_HI) if c.firmware_limits else (JNT_LO, JNT_HI)
        lo, hi = np.array(lo[:3]), np.array(hi[:3])
        e = M.EMOTES.get(s)
        relax = (round(e.relax[0] / DT), round(e.relax[1] / DT), sum(1 << j for j in e.relax[2])) if e and e.relax else (0, 0, 0)
        if c.fixed_roll:  # walking and running keep the first joint at home
            lo[0] = hi[0] = HOME[0]
        kind = "emote" if c.pose else "gait" if s in M.GAITS else s
        moves = "STILL" if s not in M.GAITS else {"side": "SIDEWAYS", "turn": "TURNING"}.get(s, "FORWARD")
        gp = (f"{{{f32(g.hz)}, {f32(g.duty)}, {flist(g.off)}, " +
              ", ".join(f32(getattr(g, k)) for k in ("lift", "drop", "gain", "x0", "nose", "push", "sway", "sway_ph", "ramp", "yaw_p", "yaw_max")) +
              f", {'true' if c.fixed_roll else 'false'}}}")
        # Movements without a table or a stride: from one pose, after a wait, to another.
        start = M.FOLD if s == "recover" else HOME
        wait, rise, lag = (M.FOLD_WAIT, M.FOLD_RISE, M.FOLD_LAG) if s == "recover" else (0, M.BRACE_S, 0)
        rows.append(f'  {{"{s}", {frames}, {table}, {"true" if s in M.GAITS else "false"}, {moves}, {gp}, {flist(lo[:3])}, {flist(hi[:3])}, '
                    f"{flist(CORR[kind][0])}, {f32(CORR[kind][1])}, {f32(c.slew)}, "
                    f"{flist(start)}, {f32(wait)}, {f32(rise)}, {f32(lag)}, {flist(np.clip(M.brace(), SOFT_LO, SOFT_HI) if s == 'balance' else HOME)}, {'nullptr' if plain else '&' + s + '_net'}, {relax[0]}, {relax[1]}, {relax[2]}}},")
    return "\n".join(L + ["", "static const Skill SKILLS[] = {", *rows, "};", "}  // namespace sarama", ""])


TEST = r"""
#include "sarama_motion.h"
#include <stdio.h>
int main(int argc, char **argv) {
  FILE *f = fopen(argv[1], "rb"); int32_t h[3];
  while (fread(h, 4, 3, f) == 3) {              // skill, steps, episode steps
    float c[2]; fread(c, 4, 2, f);              // command, learned
    sarama::Motion m; m.start(h[0], c[0]); m.learned = c[1] > 0; m.steps = h[2];
    for (int k = 0; k < h[1]; k++) {
      float s[6]; fread(s, 4, 6, f);            // roll, pitch, gyro x y z, heading
      m.step(s[0], s[1], s + 2, s[5]);
      fwrite(m.target, 4, 12, stdout);
    }
  }
}
"""


def parity(skills, policies):
    """Feed the compiled player the same sensor readings as the simulation; compare angles."""
    blob, want = [], []
    for i, s in enumerate(skills):
        for learned in (0, 1):
            env = BatchEnv([s], seed=21, randomize=False, curriculum=False, version=ENV_VERSION)
            env.phase[:], env.yaw0[:] = 0, 0
            env.qpos[:, 3:7], env.qpos[:, 7:] = [1, 0, 0, 0], HOME
            if s != "recover":  # that one starts from the folded pose
                env.target[:] = HOME
            env.corr[:] = env.corr1[:] = env.corr2[:] = 0
            env._plan()
            env.g_old[:] = [0, 0, -1]
            T, cmd = env.episode_steps[0] - 1, env.cmd[0]
            sens, q = np.zeros((T, 6), np.float32), np.zeros((T, 12), np.float32)
            o = env.obs()
            for t in range(T):
                st = env._state()
                g = st["g"][0]
                pitch = np.arcsin(np.clip(g[0], -1, 1))
                sens[t] = [np.arctan2(-g[1], -g[2]), pitch, *st["wb"][0], st["yaw_rel"][0]]
                a = policies[s](o) if learned else np.zeros((1, 12))
                o, _, done, _, _ = env.step(a)
                q[t] = env.target[0]
                if done[0]:
                    sens, q = sens[:t], q[:t]
                    break
            blob += [np.array([i, len(sens), env.episode_steps[0]], np.int32).tobytes(),
                     np.array([cmd, learned], np.float32).tobytes(), sens.tobytes()]
            want.append((s, learned, q))
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        (d / "t.cpp").write_text(TEST)
        (d / "in.bin").write_bytes(b"".join(blob))
        subprocess.run(["c++", "-O2", "-std=c++11", "-Wall", "-Wno-unused-result", "-I", str(OUT), str(d / "t.cpp"), "-o", str(d / "t")], check=True)
        got = np.frombuffer(subprocess.run([str(d / "t"), str(d / "in.bin")], check=True, capture_output=True).stdout, np.float32).reshape(-1, 12)
    worst, k = {}, 0
    for s, learned, q in want:
        e = np.degrees(np.abs(got[k:k + len(q)] - q).max()) if len(q) else 0
        k += len(q)
        worst[s] = max(worst.get(s, 0), e)
    assert k == len(got)
    return worst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--which", default="best", choices=["latest", "best"])
    a = ap.parse_args()
    import torch
    rd = HERE / "runs" / a.run
    skills = json.loads((rd / "layout.json").read_text())["skills"]
    assert all(run_env_version(rd, s) >= (9 if s == "recover" else 8) for s in skills), "needs policies of environment version 8 (recovery: 9)"
    nets = torch.load(rd / f"{a.which}.pt", weights_only=True)["ppo"]
    pol = {s: (lambda p: lambda o: p.policy_only(o))(ev.load(a.run, s, a.which)) for s in skills}
    OUT.mkdir(parents=True, exist_ok=True)
    if not (OUT / "sarama_motion.h").exists():  # the player, written by hand
        shutil.copy(HERE / "mg996/clip/robot/sarama_motion.h", OUT)
    (OUT / "sarama_data.h").write_text(data_header(a.run, skills, nets))
    err = parity(skills, pol)
    print("C++ player against the simulation, worst joint angle difference (deg):",
          {s: round(float(v), 3) for s, v in err.items()})
    assert max(err.values()) < 0.1, "the C++ player does not match the simulation"

    # Two versions of every movement: the plan alone, and as 48 randomised robots play it
    # with the correction on, which is the range the servos must be able to reach.
    zero = lambda o: np.zeros((len(o), 12))
    rows, table = [], []
    speeds = SPEEDS
    for s in skills:
        for c in speeds.get(s, (None,)):
            q = play(s, zero, ENV_VERSION, c)[0][:, 0]
            label = NAMES[s] + (f" {c:+.3g} {'rad/s' if s == 'turn' else 'm/s'}" if c is not None else "")
            for t, r in enumerate(q):
                rows.append([label, (t + 1) * 20, *np.round(np.degrees(r), 1), *np.round(horn(r), 1), *np.round(pulses(r)).astype(int)])
    with (OUT / "servo_angles.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["movement", "ms"] + [f"{j}_joint_deg" for j in JOINTS] + [f"{j}_servo_deg" for j in JOINTS] + [f"{j}_us" for j in JOINTS])
        w.writerows(rows)

    warn = []
    with ProcessPoolExecutor(4) as pool:  # four fast cores on an M1
        played = list(pool.map(_measured, [(a.run, s, a.which) for s in skills]))
    for s, (q, u) in zip(skills, played):
        lo, hi = (SOFT_LO, SOFT_HI) if SKILLS8[s].firmware_limits else (JNT_LO, JNT_HI)
        h = np.sort(np.stack([horn(np.percentile(q, 0.5, (0, 1))), horn(np.percentile(q, 99.5, (0, 1)))]), 0)
        sp = np.degrees(np.abs(np.diff(q, axis=0))) / DT
        load = u.max(0).max(1).mean() / STALL  # each robot's hardest-worked servo at its worst quarter second
        inside = bool((q >= lo - 1e-6).all() and (q <= hi + 1e-6).all())
        us = 1500 + SIGN * np.degrees(q - HOME) * 10
        fits = bool(us.min() >= 1000 and us.max() <= 2000)
        table.append((s, h, np.percentile(sp, 99.9), load, inside, fits))
        if not (inside and fits):
            warn.append(s)
    with ProcessPoolExecutor(4) as pool:
        jobs = [(s, speeds[s][len(speeds[s]) // 2] if s in speeds else None) for s in skills]
        tests = dict(zip([j[0] for j in jobs], pool.map(_table_test, jobs)))
    md = [f"""# Servo angles for the real robot

Generated by `rl/robot_export.py` from training run `{a.run}`. **Simulation only: nothing here
has moved a real servo yet.** Calibrate first (firmware `CALIBRATED` is still false), support
the body, and start with the plan alone.

All angles are servo horn angles in degrees, with **90 = home** (the pulse of 1500 µs at which
`assembly/Servo-map.csv` says to fit every horn). One degree is 10 µs, so
`pulse = 1500 + 10 × (angle − 90)`. The mounting direction of each servo is already included.
Every 20 ms of every movement is in [servo_angles.csv](servo_angles.csv); the code that plays
them on the ESP32 is [sarama_motion.h](sarama_motion.h) with [sarama_data.h](sarama_data.h).

## The twelve servos

| Servo | Joint | {'Servo board channel' if MG996 else 'GPIO'} | Power rail | Direction | Home joint angle | Allowed servo range |
|---|---|---|---|---|---|---|"""]
    names = dict(FL="front left", FR="front right", RL="rear left", RR="rear right")
    joint = dict(A="first joint (roll)", H="hip", K="knee")
    for i, rw in enumerate(SERVO):
        h = sorted((horn(np.where(np.arange(12) == i, SOFT_LO, HOME))[i], horn(np.where(np.arange(12) == i, SOFT_HI, HOME))[i]))
        md.append(f"| {JOINTS[i]} | {names[rw['corner']]} {joint[rw['axis']]} | {rw['channel' if MG996 else 'GPIO']} | {rw['rail']} | "
                  f"{'+' if SIGN[i] > 0 else '−'} | {np.degrees(HOME[i]):.1f}° | {h[0]:.0f}–{h[1]:.0f} |")
    md += ["", "## Range each servo uses", "",
           "Lowest to highest servo angle over 48 simulated robots with different servos, friction and",
           "weight, with the learned correction on. Fastest: the top speed asked of any servo (an unloaded",
           f"{'MG996R' if MG996 else 'MG90S'} does about {UNLOADED:.0f}°/s). Load: the hardest-worked servo in its worst quarter second, as a share",
           f"of the data sheet's stall torque ({STALL:.3f} N·m at {6 if MG996 else 4.8} V).", "",
           "| Movement | " + " | ".join(JOINTS) + " | Fastest | Load |", "|---" * (len(JOINTS) + 3) + "|"]
    for s, h, sp, load, inside, fits in table:
        md.append(f"| {NAMES[s]} | " + " | ".join(f"{h[0, i]:.0f}–{h[1, i]:.0f}" for i in range(12)) + f" | {sp:.0f}°/s | {load:.0%} |")
    md += ["", "## Keyframes", "",
           "The planned movements in whole degrees. Move in straight lines between the rows; walking",
           "movements repeat their stride. *Works from the table alone* is how many of 96 random simulated",
           "robots did the movement right playing only these rows, with no sensor and no network.", ""]
    for s, c in jobs:
        t, k = keyframes(s, c)
        unit = "" if c is None else f" at {abs(c):.3g} {'rad/s to the left' if s == 'turn' else 'm/s' + (' to the left' if s == 'side' else '')}, one stride"
        rest = M.EMOTES[s].relax if s in M.EMOTES else ()
        rest = f" Switch {', '.join(JOINTS[j] for j in rest[2])} off from {rest[0] * 1000:.0f} to {rest[1] * 1000:.0f} ms: the robot then rests on its folded knees." if rest else ""
        md += [f"### {NAMES[s]}{unit}", "", f"Works from the table alone: {tests[s][0]:.0%}.{rest}", "",
               "| ms | " + " | ".join(JOINTS) + " |", "|---" * 13 + "|"]
        md += [f"| {round(x * 1000)} | " + " | ".join(f"{v:.0f}" for v in np.round(horn(np.radians(y)))) + " |" for x, y in zip(t, k)]
        md.append("")
    if MG996:
        md += ["## Playing them", "",
               "`rl/control/firmware/` is the finished program for the two ESP32-S3 boards (`pio run -e legs` and `pio run -e head`);",
               "the iPhone app has one button per movement. Try them in this order: look around, play bow, nod, lie down, leg lift,",
               "balance, sit, wave, shake hands, then sidestep, turn, walk backwards, walk, trot, and fall recovery last. Feel the servos after",
               "each one: a hot servo means the real load is higher than simulated.", ""]
    else:
        md += ["## Hooking it up", "",
           "`rl/robot/make_firmware.py` already does this: `rl/robot/firmware/` is the finished program with one key per movement. The lines below are for adding the player to another program.", "",
           "`sarama.ino` already reads the IMU, limits the tilt to 28.6° (the sit leans about 18°) and turns",
           "joint angles into pulses. After calibration, a new mode needs only this in its 20 ms loop:", "",
           "```cpp", '#include "sarama_motion.h"   // copy sarama_motion.h and sarama_data.h next to sarama.ino',
           "static sarama::Motion motion;", "// when the key is pressed, from standing still:",
           "motion.learned = false;      // first tries: the plan alone", "motion.start(sarama::WAVE);",
           "// every 20 ms, in place of gait(...) and the q[] update:",
           "motion.step(obs[0], obs[1], obs + 2);", "for (int i = 0; i < 12; i++)", "  if (motion.resting(i)) ledcWrite(i, 0);  // lying down: hind hips and knees off", "  else pulse(i, motion.target[i] - rest(i));",
           "if (motion.done) neutral();", "```", "",
           "Try them in this order: look around, play bow, nod, lie down, leg lift, balance, sit, wave, shake",
           "hands, then sidestep, turn, walk backwards, walk, trot, and fall recovery last. Feel the servos after",
           "each one: a hot servo means the real load is higher than simulated.", "",
           "Fall recovery needs one change in `sarama.ino`: past 28.6° of tilt it switches all servos off and",
           "waits for a reset, and that must stay. Recovery is for after that, once the robot lies with its body",
           "within 28° of level: read the IMU again, then start `sarama::RECOVER`. It folds the legs, then stands up,",
           "hind legs first, and is up after 2.7 s. On its back, on its side, or on its chest with the nose more than 25° down it cannot get up:",
           "stand it up by hand.", ""]
    (OUT / "SERVOS.md").write_text("\n".join(md) + "\n")
    for s, h, sp, load, inside, fits in table:
        print(f"{s:8s} fastest {sp:4.0f} deg/s  load {load:4.0%}  " + (f"table alone {tests[s][0]:4.0%} ({len(keyframes(s, dict(jobs)[s])[0])} rows)" if s in tests else ""))
    print("outside limits:", warn or "none")
    print(f"wrote {OUT}/sarama_data.h ({(OUT / 'sarama_data.h').stat().st_size / 1e6:.1f} MB of text, about "
          f"{(sum(32740 for s in skills if nets[s]['net']['actor.4.weight'].any()) + sum(len(M.emote_table(e)[0]) * 24 for s, e in M.EMOTES.items() if s in skills)) / 1024:.0f} KB of flash), servo_angles.csv ({len(rows)} rows), SERVOS.md")


if __name__ == "__main__":
    main()
