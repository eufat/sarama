# SPDX-License-Identifier: GPL-3.0-only
"""Stress test in the simulator: how much can the robot take before it falls, and what do its legs feel?

    SARAMA_BODY=mg996c rl/.venv/bin/python rl/stress.py RUN [limits] [loads] [drops]     -> runs/RUN/stress.json

limits  shoves, weaker servos, weight on its back, a slippery or sloping floor, strips lying on it and legs that bend, each turned
        up step by step while 48 robots walk, trot and turn. All 48 differ as in the scorecard (servo strength, play, friction, sensors).
loads   the highest force on a foot in every movement, and the torque in the gears. The training floor is hard, so every step there
        starts with a knock. Here one robot on legs that bend like the calculated ones repeats what the policy told the servos.
drops   that robot let go above the floor, up to 10 degrees tilted, its servos holding: the same forces and torques.
"""
import argparse
import json
import multiprocessing as mp
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

def load(*a):
    sys.path.insert(0, str(HERE))  # the release has an evaluate.py of its own, and envs.py puts that one first
    from evaluate import load as ours
    return ours(*a)


GAITS = ("walk", "trot", "turn")
LIMITS = {  # what: (unit, levels)
    "shove": ("m/s, a sudden push from any side", (.2, .4, .6, .8, 1.0, 1.2)),
    "servos": ("N m, all twelve servos", (.9, .8, .7, .5, .35, .25)),
    "load": ("g extra on its back", (250, 500, 750, 1000, 1500, 2000)),
    "slippery": ("friction of the floor", (.4, .3, .2, .15, .1, .05)),
    "uphill": ("degrees", (2, 3, 5, 8, 11, 13)),
    "sidehill": ("degrees", (5, 8, 11, 14, 17, 20)),
    "strips": ("mm high strips on the floor", (2, 3, 4, 6, 8, 10)),
    "legs": ("stiffness of the legs, 1 = as calculated in strength.txt; the training has rigid legs", (1, .7, .5, .35, .25, .15)),
}


def strengths():
    """From strength.txt, for the clip-on robot in plain PETG: the force on a foot (N along, sideways, up) at which each part cracks,
    and how stiff a whole leg is at its foot (N/mm), every part and servo arm bending at once. Screws as if nobody had tightened them."""
    crack, gives = {}, np.zeros(3)
    for line in (HERE / "mg996/clip/strength.txt").read_text().splitlines():
        m = re.match(r"(thigh|carrier|shin|keel) +click +(\d+) N (\w+) .*? foot gives +([\d.]+) mm +breaks PETG +([\d.]+)", line)
        if not m or m[3] == "pull":
            continue
        i = dict(forwards=0, sideways=1, inwards=1, up=2)[m[3]]
        row = crack.setdefault(m[1], np.full(3, np.inf))
        row[i] = min(row[i], float(m[2]) * float(m[5]))
        if m[3] != "inwards":
            gives[i] += float(m[4]) / float(m[2])
    assert len(crack) == 4 and np.isfinite(np.array(list(crack.values()))).all(), "strength.txt is not complete"
    return crack, 1 / gives


def with_strips(high, seed):
    """The simulator's floor with loose strips on it, 40 mm wide, 30 cm long, about every 25 cm."""
    from model import build_xml as plain

    def build(n, *a, **k):
        text, side = plain(n, *a, **k)
        root = ET.fromstring(text)
        world = root.find("worldbody")
        floor = next(g for g in world.findall("geom") if g.get("type") == "plane")
        same = {k: v for k, v in floor.attrib.items() if k in ("friction", "solref", "solimp", "contype", "conaffinity", "condim", "margin")}
        r = np.random.default_rng(seed)
        size = side + 1.5
        for _ in range(int(size * size * 12)):
            x, y = r.uniform(-.75, side + .75, 2)
            if np.hypot(x - round(x), y - round(y)) < .33:  # not under a robot that stands up to start
                continue
            ET.SubElement(world, "geom", type="box", size=f".02 .15 {high / 2000}", pos=f"{x} {y} {high / 2000}", euler=f"0 0 {r.uniform(-90, 90)}", **same)
        return ET.tostring(root, encoding="unicode"), side
    return build


def lay(high=0):
    """Every job lays its own floor. A process goes from job to job, and the strips of the one before would still lie there."""
    import envs
    import model
    envs.build_xml = with_strips(high, 5) if high else model.build_xml


def limit(a):
    run, skill, what, level, n, which = a
    import torch

    from envs import DT, BatchEnv, run_env_version
    torch.set_num_threads(1)
    lay(level if what == "strips" else 0)
    policy = load(run, skill, which).policy_only
    env = BatchEnv([skill] * n, seed=99, curriculum=False, version=run_env_version(HERE / "runs" / run, skill))
    m, r = env.m, np.random.default_rng(3)
    if what == "servos":
        env.tau[:] = level * r.uniform(.95, 1.05, env.tau.shape)
    elif what == "slippery":
        m.geom_friction[:, 0] = level  # floor and feet: the simulator takes the higher of the two
    elif what == "legs":
        bend(env, level)
    elif what in ("uphill", "sidehill"):
        t = np.radians(level)
        m.opt.gravity[:] = [-9.81 * np.sin(t) * (what == "uphill"), 9.81 * np.sin(t) * (what == "sidehill"), -9.81 * np.cos(t)]
    elif what == "load":  # a flat bag of sand on the hood: 60 mm above the shoulder axes
        for b in np.unique(m.geom_bodyid[np.where(env.is_base)[0]]):
            g, w, at = level / 1000, m.body_mass[b], np.array([0, 0, .06])
            c = (m.body_ipos[b] * w + at * g) / (w + g)
            d1, d2 = m.body_ipos[b] - c, at - c
            m.body_inertia[b] += [w * (d1 @ d1 - d1[i] ** 2) + g * (d2 @ d2 - d2[i] ** 2) for i in range(3)]
            m.body_mass[b], m.body_ipos[b] = w + g, c
    steps = env.episode_steps[0]
    kick = set((np.array([2.0, 3.6, 5.2, 6.8]) / DT).round().astype(int))
    first, o = [None] * n, env.obs()
    for k in range(steps):
        if what == "shove" and k in kick:
            t = r.uniform(0, 2 * np.pi, n)
            env.qvel[:, 0] += level * np.cos(t)
            env.qvel[:, 1] += level * np.sin(t)
        o, _, done, _, info = env.step(policy(o))
        for d, i in zip(np.where(done)[0], info):
            first[d] = first[d] or i
    rows = [f for f in first if f]
    return skill, what, level, float(np.mean([f[2] < steps * DT - .05 for f in rows])), float(np.mean([f[4] for f in rows]))


GEARS = 2.16  # N m, twice the stall torque: where I expect the teeth of a servo to give. Nobody has published it.


def elastic(n=1, stiff=1.0):
    """Robots whose feet sit on springs, so that a landing feels like one on bending legs and not on stone."""
    import mujoco as mj

    from envs import HOME
    from model import build_xml
    root, springs = ET.fromstring(build_xml(n)[0]), strengths()[1] * stiff
    root.find("option").set("timestep", ".0002")
    for j in root.iter("joint"):  # a servo's own stop is far away; the simulator's limits would take load off the gears
        j.attrib.pop("range", None)
        if j.get("name", "")[2:3] in ("A", "H", "K"):
            j.set("limited", "false")
    for shin in [b for b in root.iter("body") if re.fullmatch(r"..shin_\d+", b.get("name", ""))]:
        leg = shin.get("name")[:2]
        toe = next(g for g in shin.findall("geom") if g.get("name", "").startswith(leg + "toe"))
        shin.remove(toe)
        i = 3 * ("FL", "FR", "RL", "RR").index(leg)
        lean = HOME[i + 1] - HOME[i + 2]
        b = ET.SubElement(shin, "body", name=shin.get("name").replace("shin", "foot"), pos=toe.get("pos"), quat=f"{np.cos(lean / 2)} 0 {-np.sin(lean / 2)} 0")
        for ax, k in zip(("1 0 0", "0 1 0", "0 0 1"), springs):
            ET.SubElement(b, "joint", type="slide", axis=ax, stiffness=f"{k * 1000}", damping=f"{.2 * np.sqrt(k * 1000 * .4):.2f}", armature="0", frictionloss="0", limited="false")
        toe.set("pos", "0 0 0")
        toe.set("mass", ".004")
        toe.set("solref", ".001 1")
        b.append(toe)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def bend(env, stiff):
    """Put the robots of a training environment on elastic legs: a second simulation moves them, the environment watches and scores."""
    import mujoco as mj

    from envs import JOINTS
    m, d, n = env.m, env.d, env.n
    m2 = elastic(n, stiff)
    d2 = mj.MjData(m2)
    at = lambda kind, name: mj.mj_name2id(m2, kind, name)
    base = np.array([at(mj.mjtObj.mjOBJ_BODY, f"base_{i}") for i in range(n)])
    free = m2.body_jntadr[base]
    hinge = np.array([[at(mj.mjtObj.mjOBJ_JOINT, f"{j}_{i}") for j in JOINTS] for i in range(n)])
    q = np.hstack([m2.jnt_qposadr[free][:, None] + np.arange(7), m2.jnt_qposadr[hinge]])
    v = np.hstack([m2.jnt_dofadr[free][:, None] + np.arange(6), m2.jnt_dofadr[hinge]])
    was = np.where(env.is_base)[0]  # the same differences between the robots: weight, motors, friction
    was = np.array([m.geom_bodyid[was][env.geom_robot[was] == i][0] for i in range(n)])
    for name in ("body_mass", "body_inertia", "body_ipos"):
        getattr(m2, name)[base] = getattr(m, name)[was]
    for name in ("dof_armature", "dof_frictionloss"):
        getattr(m2, name)[v[:, 6:]] = getattr(m, name).reshape(n, -1)[:, 6:]
    root = m2.body_rootid[m2.geom_bodyid]
    for i, b in enumerate(base):
        m2.geom_friction[root == b, 0] = env.fr[i]
    small = round(m.opt.timestep / m2.opt.timestep)

    def step():
        d2.qpos[q], d2.qvel[v], d2.ctrl[:] = env.qpos, env.qvel, d.ctrl
        for _ in range(small):
            mj.mj_step(m2, d2)
        env.qpos[:], env.qvel[:] = d2.qpos[q], d2.qvel[v]
        mj.mj_forward(m, d)
    env._mj_step = step


class Soft:
    """One robot on the elastic legs of elastic(), with the servos of the training. Its own axes: along, sideways, up."""

    def __init__(self):
        import mujoco as mj

        from envs import HOME, KD, KP
        from robots import R as BOT
        self.mj, self.HOME, self.KP, self.KD, self.BOT = mj, HOME, KP, KD, BOT
        self.m = m = elastic()
        self.d = mj.MjData(m)
        names = [mj.mj_id2name(m, mj.mjtObj.mjOBJ_JOINT, j) or "" for j in range(m.njnt)]
        self.hinge = np.array([j for j in range(m.njnt) if m.jnt_type[j] == mj.mjtJoint.mjJNT_HINGE])
        slide = np.array([j for j in range(m.njnt) if m.jnt_type[j] == mj.mjtJoint.mjJNT_SLIDE]).reshape(4, 3)
        self.qh, self.vh, self.qs = m.jnt_qposadr[self.hinge], m.jnt_dofadr[self.hinge], m.jnt_qposadr[slide]
        self.order = np.array([mj.mj_name2id(m, mj.mjtObj.mjOBJ_ACTUATOR, names[j]) for j in self.hinge])
        self.leg = [[k for k, j in enumerate(self.hinge) if names[j].startswith(leg)] for leg in ("FL", "FR", "RL", "RR")]
        self.toes = [mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, f"{leg}toe_0") for leg in ("FL", "FR", "RL", "RR")]
        self.k = strengths()[1] * 1000

    def start(self, tilt=(0, 0), speed=0.0):
        mj, m, d = self.mj, self.m, self.d
        mj.mj_resetData(m, d)
        t = tilt
        d.qpos[3:7] = [np.cos(t[0] / 2) * np.cos(t[1] / 2), np.sin(t[0] / 2) * np.cos(t[1] / 2), np.cos(t[0] / 2) * np.sin(t[1] / 2), -np.sin(t[0] / 2) * np.sin(t[1] / 2)]
        d.qpos[2], d.qpos[self.qh] = 1.0, self.HOME
        mj.mj_forward(m, d)
        d.qpos[2] += .0101 - min(d.geom_xpos[g][2] for g in self.toes)
        d.qvel[2] = -speed

    def go(self, target, tau, speed, seconds, seen):
        """Hold the servos' target; seen(force on each foot, torque in each servo's gears) after every 0.2 ms."""
        m, d, B = self.m, self.d, self.BOT
        for _ in range(round(seconds / m.opt.timestep)):
            v = d.qvel[self.vh]
            err = target - d.qpos[self.qh]
            err = np.sign(err) * np.maximum(np.abs(err) - B.dead, 0)
            d.ctrl[self.order] = np.clip(np.clip(self.KP * err - self.KD * v, tau * (-1 - v / speed), tau * (1 - v / speed)), -tau, tau)
            self.mj.mj_step(m, d)
            f = d.qpos[self.qs] * self.k
            gear = np.zeros(12)
            for i in np.where(f[:, 2] > 3)[0]:  # the foot's force times its distance from each axis
                j = self.hinge[self.leg[i]]
                w = d.xmat[1].reshape(3, 3) @ f[i]
                gear[self.leg[i]] = np.einsum("ij,ij->i", d.xaxis[j], np.cross(d.geom_xpos[self.toes[i]] - d.xanchor[j], w))
            seen(f * OUT, np.abs(gear))


BLIND = ("balance", "recover")  # they answer to what they feel, so another robot cannot repeat them
OUT = np.array([[1, 1, 1], [1, -1, 1], [1, 1, 1], [1, -1, 1]])  # sideways: plus is away from the robot


def used(f):
    """Share of the strength of the weakest printed part, for forces on a foot (…, along / sideways / up). The three ways are added up,
    as if they all pulled at the same point: the true value is lower."""
    crack = np.array(list(strengths()[0].values()))
    return (np.abs(f)[..., None, :] / crack).sum(-1).max(-1)


def loads(a):
    """The policy moves robots in the simulator as usual; one robot on elastic legs then repeats what their servos were told."""
    run, skill, n, which = a
    import torch

    from envs import DT, BatchEnv, run_env_version
    torch.set_num_threads(1)
    lay()
    env = BatchEnv([skill] * n, seed=17, curriculum=False, version=run_env_version(HERE / "runs" / run, skill))
    policy, o, told = load(run, skill, which).policy_only, env.obs(), []
    for _ in range(env.episode_steps[0] - 1):
        o = env.step(policy(o))[0]
        told.append(env.target.copy())
    told, soft = np.array(told), Soft()
    foot, gear, stands = [], [], []
    for i in range(n):
        top, rows, g = [], [], np.zeros(12)

        def seen(f, q):
            nonlocal g
            rows.append(f)
            g = np.maximum(g, q)
        soft.start()
        soft.go(soft.HOME, env.tau[i], env.speed[i], .5, lambda f, q: None)
        for q in told[:, i]:
            soft.go(q, env.tau[i], env.speed[i], DT, seen)
        foot.append(np.array(rows, np.float32)[::5]), gear.append(g), stands.append(soft.d.xmat[1][8] > .8)
    f = np.array(foot)  # robot, time (1 ms), foot, along / out / up
    use = used(f)
    k = np.unravel_index(np.argmax(use), use.shape)
    second = use[:, :use.shape[1] // 1000 * 1000].reshape(n, -1, 1000, 4).max(2)  # hardest moment of every second, for each foot
    k2 = np.argsort(use.max((1, 2)))[n // 2]
    return skill, dict(up=float(f[..., 2].max()), side=float(np.abs(f[..., 1]).max()), along=float(np.abs(f[..., 0]).max()), up_typical=float(np.median(f[..., 2].max(1))),
                       worst=f[k].round(1).tolist(), use=float(use.max()), use_typical=float(np.median(second)), gears=[float(x) for x in np.max(gear, 0).reshape(4, 3).max(0)],
                       stands=float(np.mean(stands)))


def drop(a):
    high, n = a
    from robots import R as BOT
    soft, r, rows = Soft(), np.random.default_rng(8), []
    for _ in range(n):
        top, gear, worst = np.zeros(3), np.zeros(3), np.zeros(3)

        def seen(f, q):
            nonlocal top, gear, worst
            top, gear = np.maximum(top, np.abs(f).max(0)), np.maximum(gear, q.reshape(4, 3).max(0))
            i = np.argmax(np.linalg.norm(f, axis=1))
            worst = f[i] if np.linalg.norm(f[i]) > np.linalg.norm(worst) else worst
        soft.start(r.uniform(-1, 1, 2) * np.radians(10), np.sqrt(2 * 9.81 * high / 100))
        soft.go(soft.HOME, r.uniform(*BOT.tau_rng, 12), BOT.speed, .25, seen)
        rows.append([*top, *gear, *worst])
    x = np.array(rows)
    return dict(cm=int(high), along=x[:, 0].tolist(), side=x[:, 1].tolist(), up=x[:, 2].tolist(), gears=x[:, 3:6].tolist(), worst=x[:, 6:].tolist())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("what", nargs="*")
    ap.add_argument("--n", type=int, default=48)
    ap.add_argument("--jobs", type=int, default=7)
    ap.add_argument("--which", default="best", help="best or latest policies")
    a = ap.parse_args()
    what = a.what or ["limits", "loads", "drops"]
    rd = HERE / "runs" / a.run
    path = rd / "stress.json"
    out = json.loads(path.read_text()) if path.exists() else {}
    with mp.get_context("spawn").Pool(a.jobs) as pool:
        if "limits" in what:
            res = {}
            jobs = [(a.run, s, w, v, a.n, a.which) for w, (_, lv) in LIMITS.items() for s in GAITS for v in lv]
            for s, w, v, fell, ok in pool.imap_unordered(limit, jobs):
                res.setdefault(w, {}).setdefault(s, {})[str(v)] = dict(fell=round(fell, 3), ok=round(ok, 3))
            out["limits"] = dict(units={k: v[0] for k, v in LIMITS.items()}, results=res)
            for w, (unit, lv) in LIMITS.items():
                print(f"{w} ({unit}): share of robots that stay up, and share that still pass the scorecard")
                print(" " * 8 + "".join(f"{v:>8g}" for v in lv))
                for s in GAITS:
                    print(f"  {s:6s}" + "".join(f"{1 - res[w][s][str(v)]['fell']:>8.0%}" for v in lv) + "     " + "".join(f"{res[w][s][str(v)]['ok']:>6.0%}" for v in lv))
        if "loads" in what:
            skills = [s for s in json.loads((rd / "layout.json").read_text())["skills"] if s not in BLIND]
            out["loads"] = dict(pool.imap_unordered(loads, [(a.run, s, 12, a.which) for s in skills]))
            print("forces on the hardest foot (N) and torque in the gears (N m). use: share of the strength of the weakest printed part, plain PETG")
            print("              up  sideways  along   gears A    H    K   use: highest, typical second   still stands")
            for s in skills:
                f = out["loads"][s]
                print(f"  {s:9s} {f['up']:5.0f} {f['side']:9.0f} {f['along']:6.0f} {f['gears'][0]:9.2f} {f['gears'][1]:4.2f} {f['gears'][2]:4.2f} {f['use']:13.0%} {f['use_typical']:9.0%} {f['stands']:19.0%}")
        if "drops" in what:
            out["drops"] = pool.map(drop, [(h, 12) for h in (1, 3, 5, 10, 20, 30, 50, 75, 100)], 1)
            print("drops: highest of 12; forces on the hardest foot (N), torque in the gears (N m), use as above")
            for d in out["drops"]:
                use = used(np.array(d["worst"]))
                print(f"  {d['cm']:3d} cm: up {max(d['up']):4.0f}  sideways {max(d['side']):4.0f}  along {max(d['along']):4.0f}   gears " + " ".join(f"{x:5.2f}" for x in np.max(d["gears"], 0)) + f"   use {use.max():5.0%}")
    path.write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
