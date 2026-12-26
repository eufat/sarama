# SPDX-License-Identifier: GPL-3.0-only
"""Build one MuJoCo scene that holds many independent sarama robots.

Why one scene instead of one MjData per robot: a single mj_step advances every
robot inside C, and the servo model below becomes one vectorised numpy call per
substep. Stepping robots one by one from Python costs several times more per robot.

The robot itself is taken verbatim from sim/dog.py (the repo's authoritative
model: masses, joint ranges, contact parameters). Nothing here edits that file.
"""

import json
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from robots import RELEASE, WEIGHTS, R  # noqa: E402
sys.path.insert(0, str(RELEASE / "sim"))
import dog  # noqa: E402  (repo module: xml(), HOME, ik, servo constants)

LEGS = ["FL", "FR", "RL", "RR"]
JOINTS = [leg + j for leg in LEGS for j in "AHK"]
NQ, NV, NU = 19, 18, 12  # per robot: freejoint (7/6) + 12 hinges



def weighed(x):
    """The same robot with the weight, centre and inertia of every link taken from its drawn parts (weights.json)."""
    root, w = ET.fromstring(x), json.loads(WEIGHTS.read_text())["links"]
    for b in root.iter("body"):
        v = w[b.get("name")]
        if b.get("name").endswith("thigh"):  # the printed end of the thigh, on which the robot sits. The release's model ends 9 mm higher.
            y = .0045 if b.get("name")[1] == "L" else -.0045
            b.append(ET.Element("geom", type="capsule", fromto=f"-.009 {y} -.0892 .009 {y} -.0892", size=".005", mass="0", rgba="1 .57 .04 1"))
        b.insert(0, ET.Element("inertial", pos=" ".join(f"{c:.6g}" for c in v["at"]), mass=f"{v['mass']:.6g}", fullinertia=" ".join(f"{c:.6g}" for c in v["inertia"])))
    return ET.tostring(root, encoding="unicode")


def robot_xml():
    """The release's model with the servos' own inertia and friction (robots.py), and for the clip-on robot its own weights."""
    x = dog.xml().replace('<joint armature=".0003" damping=".011"/>', f'<joint armature="{R.arm}" damping=".011" frictionloss="{R.fric}"/>')
    return weighed(x) if R.clip else x


# Mechanical joint ranges straight from the repo XML, in A,H,K order per corner.
_one = ET.fromstring(robot_xml())
_rng = {j.get("name"): [float(v) for v in j.get("range").split()] for j in _one.iter("joint") if j.get("range")}
JNT_LO = np.array([_rng[n][0] for n in JOINTS])
JNT_HI = np.array([_rng[n][1] for n in JOINTS])
HOME = np.asarray(dog.HOME, dtype=float)  # standing pose used by the repo gait


def build_xml(n, spacing=1.0):
    """Return MJCF text with n robots on one floor, laid out on a square grid.

    Robots never collide with each other: the repo already gives robot geoms
    contype=1/conaffinity=2 and the floor contype=2/conaffinity=1, so only
    robot-floor pairs pass MuJoCo's filter. The grid spacing just keeps the
    broadphase from proposing thousands of robot-robot pairs.
    """
    root = ET.fromstring(robot_xml())
    world = root.find("worldbody")
    base = world.find("body")
    world.remove(base)
    act = root.find("actuator")
    for m in list(act):
        act.remove(m)
    # Island discovery lets the solver treat every robot as a separate problem.
    opt = root.find("option")
    ET.SubElement(opt, "flag", island="enable")
    side = int(np.ceil(np.sqrt(n)))
    for k in range(n):
        b = ET.fromstring(ET.tostring(base))
        for el in b.iter():
            if el.get("name"):
                el.set("name", f"{el.get('name')}_{k}")
        x, y = (k % side) * spacing, (k // side) * spacing
        b.set("pos", f"{x} {y} {dog.D/1000 + R.toe_r:.4f}")
        world.append(b)
        for j in JOINTS:
            ET.SubElement(act, "motor", joint=f"{j}_{k}", name=f"{j}_{k}")
    # The repo floor is a 2 m square visual; collision with a plane is infinite anyway.
    return ET.tostring(root, encoding="unicode"), side
