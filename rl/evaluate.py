# SPDX-License-Identifier: GPL-3.0-only
"""Scorecard: run trained policies deterministically on fresh randomised robots.

    rl/.venv/bin/python rl/evaluate.py v2            # latest policies of run v2
    rl/.venv/bin/python rl/evaluate.py v2 --baseline # also score "hold HOME"

Each skill gets its own robots with the training randomisation (mass, friction,
servo strength/speed/offset) but seeds the trainer never saw. Episodes run to
their full length; a robot is scored once, on its first episode.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import dogref  # noqa: E402
from envs import DT, ENV_VERSION, SKILLS, STAND_Z, BatchEnv, quat_to_mat, run_env_version  # noqa: E402
from ppo import PPO  # noqa: E402
from robots import R as BOT  # noqa: E402


def load(run, skill, which="latest"):
    p = PPO(52, 12, 1, 1)
    if which in ("latest", "best"):  # best.pt is written by best.py, same layout
        st = torch.load(HERE / "runs" / run / f"{which}.pt", weights_only=True)["ppo"][skill]
    else:
        st = torch.load(which, weights_only=True)
    p.load(st)
    return p


def score(skill, policy, n=96, seed=12345, version=ENV_VERSION, film=None):
    """film(t, env), if given, is called before every step (history.py records poses with it)."""
    env = BatchEnv([skill] * n, seed=seed, curriculum=False, version=version)
    steps = env.episode_steps[0]
    o = env.obs()
    first = [None] * n
    vz_max = np.zeros(n)
    C, TZ, BODY = [], [], []
    # Smoothness, per joint per 20 ms step, over each robot's first episode: how far the
    # commanded target moves, and the second difference of the target and of the actual
    # joint angle (step-to-step changes of direction: jitter, shaking).
    jit = np.zeros(4)
    hist = []
    # Heights of the torso underside (rump, belly, chest) over the emotes' scored window.
    under = np.array(list(dogref.UNDERSIDE.values()))
    hsum, hcount = np.zeros(3), 0
    course = None
    win0, win1 = (steps - 1 - round(2.0 / DT) if SKILLS[skill].pose else steps), steps
    if SKILLS[skill].pose and version >= 8:  # the part of the emote where the pose is held
        win0, win1 = env.hold[0]
    steady = []  # torso pose and turn rate over that window: does the body keep still?
    live = np.ones(n, bool)
    heat, peak, lsum, lcount = np.zeros((n, 12)), np.zeros((n, 12)), np.zeros((n, 12)), np.zeros(n)
    for t in range(steps):
        if film:
            film(t, env)
        a = policy(o) if policy else np.zeros((n, 12))
        o, r, done, tout, info = env.step(a)
        vz_max = np.maximum(vz_max, env.qvel[:, 2])
        hist = (hist + [(env.target.copy(), env.qpos[:, 7:].copy())])[-3:]
        m = live & ~done  # done robots were already reset to their next episode's pose
        u = np.abs(env.ctrl) / BOT.tau
        heat += 0.08 * (u - heat)
        peak[m] = np.maximum(peak[m], heat[m])
        lsum[m] += u[m]
        lcount[m] += 1
        if len(hist) == 3 and m.any():
            (t0, q0), (t1, q1), (t2, q2) = hist
            jit += [np.abs(t2 - t1)[m].sum(), np.abs(t2 - 2 * t1 + t0)[m].sum(),
                    np.abs(q2 - 2 * q1 + q0)[m].sum(), m.sum() * 12]
        if win0 <= t < win1:
            Rw = quat_to_mat(env.qpos[:, 3:7])
            steady.append(np.concatenate([
                np.stack([np.arctan2(Rw[:, 2, 1], Rw[:, 2, 2]), np.arcsin(np.clip(Rw[:, 2, 0], -1, 1)),
                          np.arctan2(Rw[:, 1, 0], Rw[:, 0, 0])], 1), env.qpos[:, :3], env.qvel[:, 3:6],
                m[:, None]], 1))
        if win0 <= t < win1 and m.any():
            R = quat_to_mat(env.qpos[m, 3:7])
            hsum += (env.qpos[m, 2][:, None] + np.einsum("nj,pj->np", R[:, 2, :], under)).sum(0)
            hcount += m.sum()
        live &= ~done
        if skill in GAITS and 50 <= t < 250:
            st = env._state()
            BODY.append(np.stack([st["g"][:, 0], st["g"][:, 1], st["z"], st["yaw_rel"]], 1))
            C.append(st["contact"].copy())
            TZ.append(st["toe_z"].copy())
        if skill in STRAIGHT and t == steps - 2 and m.any():
            # Where each robot ends up, against the heading and line it started on.
            yaw0 = env.yaw0[m]
            dx, dy = (env.qpos[m, 0:2] - env.origin[m, :2]).T
            fwd = np.cos(yaw0) * dx + np.sin(yaw0) * dy
            left = -np.sin(yaw0) * dx + np.cos(yaw0) * dy
            travel, off = (left, fwd) if skill == "side" else (fwd, left)
            course = dict(drift_deg=float(np.degrees(np.abs(env._state()["yaw_rel"][m])).mean()),
                          off_line_cm=float(np.abs(off).mean() * 100),
                          travel_m=float(np.abs(travel).mean()), course_s=float((t + 1) * DT))
        if SKILLS[skill].pose and version >= 8 and t == steps - 2 and m.any():
            # A pose ends where it began: how far has the robot turned meanwhile?
            course = dict(turned_deg=float(np.degrees(np.sqrt((env._state()["yaw_rel"][m] ** 2).mean()))))
        k = 0
        for i in np.where(done)[0]:
            if first[i] is None:
                first[i] = info[k]
            k += 1
    rows = [f for f in first if f is not None]
    out = dict(
        episodes=len(rows),
        success=float(np.mean([r[4] for r in rows])),
        metric=float(np.mean([r[3] for r in rows])),
        seconds=float(np.mean([r[2] for r in rows])),
        target_step_deg=float(np.degrees(jit[0] / max(jit[3], 1))),
        target_jitter_deg=float(np.degrees(jit[1] / max(jit[3], 1))),
        joint_shake_deg=float(np.degrees(jit[2] / max(jit[3], 1))),
    )
    if hcount:
        out.update({f"{k}_mm": float(v) * 1000 / hcount for k, v in zip(dogref.UNDERSIDE, hsum)})
    if steady:
        out.update(steady_stats(np.array(steady)))
    if C:
        out.update(gait_stats(np.array(C), np.array(TZ)))
        out.update(body_stats(np.array(BODY)))
    if course:
        out.update(course)
    if "drift_deg" in out:
        out["sway_deg"] = sway(np.array(BODY)[..., 3])
    if SKILLS[skill].pose:
        out["hold"] = float(np.mean([r[5]["hold"] for r in rows]))
        out["swing"] = float(np.mean([r[5]["swing"] for r in rows]))
        for k in ("wobble_dps", "lean_err_deg"):
            if k in rows[0][5]:
                out[k] = float(np.mean([r[5][k] for r in rows]))
    for k in ("speed_err", "stance_deg"):
        if k in rows[0][5]:
            out[k] = float(np.mean([r[5][k] for r in rows]))
    # The hardest-worked servo: its torque averaged over a quarter second, worst moment and
    # worst joint, as a share of the servo's nominal stall torque. Near 1 a servo stalls and heats.
    out["servo_peak"] = float(peak.max(1).mean())
    out["servo_mean"] = float((lsum / np.maximum(lcount, 1)[:, None]).max(1).mean())
    if skill == "jump":
        out["clear_mm"] = float(np.mean([r[5]["clear_mm"] for r in rows]))
        out["flight_ms"] = float(np.mean([r[5]["flight_ms"] for r in rows]))
        out["peak_up_m_s"] = float(vz_max.mean())
    return out


GAITS = ("walk", "trot", "back", "side", "turn")
STRAIGHT = ("walk", "trot", "back", "side")  # gaits that should hold their heading and line


def roughness(skill, r):
    """One number for how unlike a good robot dog a movement looks (0 is perfect), used by
    best.py to choose between snapshots that succeed equally often: body wobble, lean,
    shaking joints, drift, wrong speed, overworked servos."""
    c = 4 * r["target_jitter_deg"] + 2 * r["joint_shake_deg"] + 10 * max(r["servo_peak"] - 0.8, 0)
    if skill in GAITS:
        c += 2 * r["tilt_deg"] + 2 * r["rock_deg"] + 0.5 * r["bob_mm"] + 10 * r.get("speed_err", 0)
        c += 0.5 * r.get("drift_deg", 0) + 0.3 * r.get("off_line_cm", 0) + 0.3 * max(10 - r["swing_mm"], 0)
    elif SKILLS[skill].pose:
        c += 1.0 * r.get("wobble_dps", r.get("body_rate_dps", 0)) + 1.0 * r.get("lean_err_deg", 0) + 10 * (1 - r["hold"])
    else:
        c += 0.5 * r.get("stance_deg", 0)
    return float(c)


def sway(Y):
    """Side-to-side heading sway, deg: per-robot std of the heading (Y: steps x robots, rad)
    after removing its straight-line trend, so a steady drift does not count as sway."""
    t = np.arange(len(Y)) - (len(Y) - 1) / 2
    slope = (t[:, None] * Y).sum(0) / (t ** 2).sum()
    res = Y - Y.mean(0) - t[:, None] * slope
    return float(np.degrees(res.std(0)).mean())


def steady_stats(S):
    """How much the torso moves while an emote is held (S: steps x robots x [roll, pitch, yaw,
    x, y, z, turn rates, alive]): swing (max - min) of each angle in degrees and of the
    position in mm, and the RMS turn rate in degrees a second. Up to v17 nothing measured
    this, and a wave that rocked the whole robot scored 100%."""
    S = S[:, S[..., -1].all(0)]
    if not S.shape[1]:
        return {}
    ang = np.degrees(np.ptp(np.unwrap(S[..., :3], axis=0), 0)).mean(0)
    pos = 1000 * np.ptp(S[..., 3:6], 0).mean(0)
    return dict(body_roll_deg=float(ang[0]), body_pitch_deg=float(ang[1]), body_yaw_deg=float(ang[2]),
                body_xy_mm=float(np.hypot(pos[0], pos[1])), body_z_mm=float(pos[2]),
                body_rate_dps=float(np.degrees(np.sqrt((S[..., 6:9] ** 2).sum(-1).mean()))))


def limb_phase(C):
    """Hildebrand's limb phase: when each front foot touches down, as a share of the stride,
    after the hind foot on the same side (median over strides and robots). A lateral-sequence
    walk is between 0 and 0.5 (0.25 for an evenly spaced four-beat walk), a trot about 0.5,
    a pace about 0 or 1."""
    down = C[1:] & ~C[:-1]
    lp = []
    for i in range(C.shape[1]):
        for hind, fore in ((2, 0), (3, 1)):
            th, tf = np.where(down[:, i, hind])[0], np.where(down[:, i, fore])[0]
            if len(th) < 2 or not len(tf):
                continue
            per = np.median(np.diff(th))
            for a, b in zip(th[:-1], th[1:]):
                f = tf[(tf >= a) & (tf < b)]
                if len(f):
                    lp.append((f[0] - a) / per)
    return float(np.median(lp)) if lp else float("nan")


def body_stats(B):
    """How level and steady the body is while moving (B: steps x robots x [g_x, g_y, z]).
    tilt: mean angle from level; rock: per-robot wobble (std over time) of pitch and roll
    combined; bob: per-robot std of the torso height, mm."""
    pitch = np.degrees(np.arcsin(np.clip(B[..., 0], -1, 1)))
    roll = np.degrees(np.arcsin(np.clip(B[..., 1], -1, 1)))
    return dict(tilt_deg=float(np.mean(np.hypot(pitch, roll))),
                rock_deg=float(np.mean(np.hypot(pitch.std(0), roll.std(0)))),
                bob_mm=float(np.mean(B[..., 2].std(0)) * 1000))


def gait_stats(C, TZ):
    """How the feet move, from 4 s of floor contacts (after a 1 s settle).

    trot_sync: mean contact correlation of the diagonal pairs (FL-RR, FR-RL) minus
    that of the lateral pairs. A clean trot is strongly positive; scrabbling ~0.
    """
    T, n, _ = C.shape
    c = C.astype(float) - C.mean(0)

    def corr(a, b):
        v = [np.corrcoef(c[:, i, a], c[:, i, b])[0, 1] for i in range(n)
             if c[:, i, a].std() > 0 and c[:, i, b].std() > 0]
        return float(np.mean(v)) if v else 0.0

    diag = (corr(0, 3) + corr(1, 2)) / 2
    lat = (corr(0, 1) + corr(2, 3)) / 2
    steps = (C[1:] & ~C[:-1]).sum(0) / (T * 0.02)  # touchdowns per second, per robot and foot
    swing = [np.median(TZ[~C[:, i, f], i, f]) * 1000 for i in range(n) for f in range(4) if (~C[:, i, f]).sum() > 3]
    never = float(np.mean(C.sum(0) == 0))  # feet that never touched the floor
    return dict(trot_sync=diag - lat, limb_phase=limb_phase(C), steps_per_s=float(steps.mean()),
                steps_spread=float(steps.std()),
                duty=float(C.mean()), swing_mm=float(np.median(swing)) if swing else 0.0, foot_never_down=never)


UNIT = dict(walk="m/s fwd", trot="m/s fwd", back="m/s backward", side="m/s sideways", turn="rad/s", jump="mm jump height", balance="s upright",
            recover="standing", roll="rolled+standing", wave="mm paw height",
            sit="deg nose up", lie="mm torso lowered", shake="mm paw height",
            bow="deg nose down", nod="deg pitch swing", look="deg heading swing",
            pee="mm paw height")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--skills", default="")
    ap.add_argument("--baseline", action="store_true")
    ap.add_argument("--n", type=int, default=96)
    ap.add_argument("--which", default="latest", choices=["latest", "best"])
    a = ap.parse_args()
    skills = a.skills.split(",") if a.skills else json.loads((HERE / "runs" / a.run / "layout.json").read_text())["skills"]
    front = dogref.front_load_share()
    report = {}
    for s in skills:
        ver = run_env_version(HERE / "runs" / a.run, s)
        p = load(a.run, s, a.which)
        res = score(s, lambda o: p.policy_only(o), a.n, version=ver)
        report[s] = dict(policy=res)
        line = f"{s:8s} policy   success {res['success']:5.0%}  {res['metric']:7.3f} {UNIT[s]}"
        if "trot_sync" in res:
            line += (f"  limb phase {res['limb_phase']:.2f}  trot sync {res['trot_sync']:+.2f}  {res['steps_per_s']:.1f} steps/s/foot (spread {res['steps_spread']:.1f})"
                     f"  duty {res['duty']:.2f}  swing {res['swing_mm']:.0f} mm  idle feet {res['foot_never_down']:.0%}"
                     f"  | body: tilt {res['tilt_deg']:.1f} deg, rocks {res['rock_deg']:.1f} deg, bobs {res['bob_mm']:.1f} mm")
        if "drift_deg" in res:
            line += (f"  | course: heading drift {res['drift_deg']:.1f} deg in {res['course_s']:.0f} s,"
                     f" sway {res['sway_deg']:.1f} deg, {res['off_line_cm']:.1f} cm off line over {res['travel_m']:.2f} m")
        if "hold" in res:
            line += f"  in pose {res['hold']:.0%} of the last 2 s"
            if s in ("wave", "nod", "look"):
                line += f"  swing {res['swing']:.0f} {'mm' if s == 'wave' else 'deg'}"
        if "body_rate_dps" in res:
            line += (f"  | body while held: roll {res['body_roll_deg']:.1f}, pitch {res['body_pitch_deg']:.1f}, yaw"
                     f" {res['body_yaw_deg']:.1f} deg, moves {res['body_xy_mm']:.0f} mm, bobs {res['body_z_mm']:.1f} mm,"
                     f" turns {res['body_rate_dps']:.1f} deg/s")
        if "wobble_dps" in res:
            line += f" (unplanned {res['wobble_dps']:.1f} deg/s, lean off by at most {res['lean_err_deg']:.1f} deg)"
        if "turned_deg" in res:
            line += f"  | ends {res['turned_deg']:.1f} deg from where it faced"
        line += (f"  | smoothness: target moves {res['target_step_deg']:.2f} deg/step, jitter {res['target_jitter_deg']:.2f},"
                 f" joint shake {res['joint_shake_deg']:.2f}")
        line += f"  | servo load mean {res['servo_mean']:.0%}, peak {res['servo_peak']:.0%}  roughness {roughness(s, res):.1f}"
        if "speed_err" in res:
            line += f"  speed error {res['speed_err']:.0%}"
        if s == "jump":
            line += f"  {res['flight_ms']:.0f} ms airborne  toe clearance {res['clear_mm']:.1f} mm  peak upward {res['peak_up_m_s']:.2f} m/s"
        print(line, flush=True)
        dog = dogref.line(s, res, front)
        report[s]["real_dog"] = dog
        print(f"{'':8s} {dog}", flush=True)
        robots = dogref.robot_line(s, res)
        if robots:
            report[s]["robot_dogs"] = robots
            print(f"{'':8s} {robots}", flush=True)
        if a.baseline:
            b = score(s, None, a.n, version=ver)
            report[s]["hold_home"] = b
            print(f"{'':8s} baseline success {b['success']:5.0%}  {b['metric']:7.3f} {UNIT[s]}", flush=True)
    print("\nReal-dog sources:", flush=True)
    for k, v in dogref.SOURCES.items():
        print(f"  [{k}] {v}", flush=True)
    name = "scorecard.json" if a.which == "latest" else "scorecard-best.json"
    (HERE / "runs" / a.run / name).write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
