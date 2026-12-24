# SPDX-License-Identifier: GPL-3.0-only
"""sarama r0.1. +X forward, +Y left, +Z up. Ordered A, H, K per corner."""

import numpy as np, mujoco as mj, math
from pathlib import Path
from math import sin, cos, sqrt, atan2, acos, radians

ROOT = Path(__file__).resolve().parent
O = 71  # roll axis to foot plane
L = 74.4
B = 78
Y = 59
D = 139.5
HX, HY = 106, 30  # hip and roll axis offsets from the body centre


def ik(x, y, z):
    # Foot coordinates are millimetres. Positive z here means distance down from the hip.
    down = sqrt(max(1, z * z + y * y - O * O))
    a = atan2(y, z) - atan2(O, down)
    k = acos(max(-0.999, min(0.999, (x * x + down * down - L * L - B * B) / (2 * L * B))))
    h = atan2(B * sin(k), L + B * cos(k)) - atan2(x, down)
    return a, h, k


HOME = np.tile(ik(0, Y, D), 4)
LO = np.tile(np.radians([-13, 6, 20]), 4)
HI = np.tile(np.radians([7, 46, 88]), 4)
arms = [
    (23, 14, 0, 26),
    (19, 13, 0, 28),
    (24, 15, 0, 26),
    (23, 14, 2, 26),
    (23, 14, -2, 26),
    (22, 12, 0, 30),
]


def xml():
    bodies = []
    motors = []
    for leg, x, s in [("FL", 0.106, 1), ("FR", 0.106, -1), ("RL", -0.106, 1), ("RR", -0.106, -1)]:
        bodies.append(f"""
  <body name="{leg}roll" pos="{x} {s*.030} 0">
   <joint name="{leg}A" axis="{s} 0 0" range="-.32 .22"/>
   <geom type="box" pos="0 {s*.0107} .010" size=".0100 .0183 .0203" mass=".081" rgba=".09 .12 .14 1"/>
   <body name="{leg}thigh" pos="0 {s*.0425} 0">
    <joint name="{leg}H" axis="0 1 0" range="0 1"/>
    <geom type="capsule" fromto="0 0 0 0 0 -.0744" size=".010" mass=".030" rgba="1 .57 .04 1"/>
    <geom type="box" pos="0 {-s*.0058} -.0644" size=".0100 .0183 .0203" mass=".055" rgba=".1 .12 .15 1"/>
    <body name="{leg}shin" pos="0 {s*.0285} -.0744">
      <joint name="{leg}K" axis="0 -1 0" range=".18 1.74"/>
      <geom type="capsule" fromto="0 0 0 0 0 -.078" size=".007" mass=".013" rgba=".08 .1 .13 1"/>
      <geom name="{leg}toe" type="sphere" pos="0 0 -.078" size=".010" mass=".002" rgba=".04 .05 .06 1"/>
    </body>
   </body>
  </body>""")
        for j in "AHK":
            motors.append(f'<motor joint="{leg+j}" name="{leg+j}"/>')
    return f"""<mujoco model="sarama">
<compiler angle="radian"/>
<option timestep=".002" integrator="implicitfast" cone="elliptic"/>
<default><joint armature=".0003" damping=".011"/><geom contype="1" conaffinity="2" friction=".88 .005 .0001" solref=".006 1" solimp=".92 .99 .001"/></default>
<worldbody><light pos="0 0 1"/>
 <geom type="plane" size="2 2 .01" contype="2" conaffinity="1" friction=".2 .005 .0001"/>
 <body name="base" pos="0 0 .1495">
  <freejoint/>
  <geom type="box" size=".064 .044 .0375" pos="0 0 .015" mass=".700" rgba="1 .56 .03 1"/>
  <geom type="box" size=".017 .0165 .031" pos=".083 0 .0115" mass=".035" rgba=".1 .12 .2 1"/>
  <geom type="box" size=".017 .0165 .031" pos="-.083 0 .0115" mass=".020" rgba=".1 .12 .2 1"/>
  {''.join(bodies)}
 </body></worldbody>
<actuator>{''.join(motors)}</actuator></mujoco>"""


FAST = (32, 23, 14, 0.59, 141, 1, 0.12, 78, 1.2)
BASE = 0.755  # kg, printed body, pack, converter, boards and the four roll servos


def command(t, obs, W, mode="walk", arm=0, heading=0):
    stride, lift, trim, period = arms[arm] if mode == "walk" else (17, 11, 0, 32)
    if mode in ("fast", "weave"):
        stride, lift, period, duty, height, shape, step, kp, kd = FAST
    frame = round(t * 50)
    phase = (frame % period) / period
    ramp = min(1, frame / 20)
    feat = np.array(
        [
            1,
            sin(phase * math.tau),
            cos(phase * math.tau),
            obs[0] * 6,
            obs[1] * 6,
            obs[2] * 0.5,
            obs[3] * 0.5,
            obs[4] * 0.5,
        ]
    )
    u = np.tanh(W @ feat.clip(-1, 1)) if mode == "walk" else np.zeros(8)
    q = []
    for i in range(4):
        s = 1 if i % 2 == 0 else -1
        f = 1 if i < 2 else -1
        a = (phase + (0 if i in (0, 3) else 0.5)) % 1
        if a < 0.6:
            r = 1 - 2 * a / 0.6
            up = 0
        else:
            b = (a - 0.6) / 0.4
            r = -cos(math.pi * b)
            up = lift * sin(math.pi * b) ** 2
        x = (stride + trim * s) * r + 5 * u[2 * i]
        y = Y
        z = D - up + 3.6 * u[2 * i + 1]
        if mode in ("fast", "weave"):
            b = (a - duty) / (1 - duty)
            r = 1 - 2 * a / duty if b < 0 else -cos(math.pi * b)
            if shape:
                r = cos(math.tau * a)
            turn = min(8.5, max(-8.5, -kp * heading - kd * obs[4]))
            if mode == "weave":
                turn = 9.5 * sin(math.tau * frame / 75)
                stride = 23
            x = (stride - s * 0.84 * turn) * r
            y += s * f * turn * r
            z = height - (0 if b < 0 else lift * sin(math.pi * b) ** 2)
        if mode == "orbit":
            # Move about a fixed rectangular foot pattern in inverse yaw, pitch and roll.
            a = math.tau * frame / 150
            v = 0.057 * sin(a)
            p = 0.048 * cos(a)
            j = 0.085 * sin(2 * a)
            X = f * HX - 6 * sin(a)
            Y0 = s * (HY + Y) - 5 * cos(a)
            Z = -D + 4 + 3 * cos(2 * a)
            X, Y0 = cos(j) * X + sin(j) * Y0, -sin(j) * X + cos(j) * Y0
            X, Z = cos(p) * X - sin(p) * Z, sin(p) * X + cos(p) * Z
            x = X - f * HX
            y = s * (cos(v) * Y0 + sin(v) * Z) - HY
            z = sin(v) * Y0 - cos(v) * Z
        if mode in ("left", "right"):
            j = 1 if mode == "left" else -1
            x = -s * j * 10 * r
            y += s * f * j * 12 * r
        if mode in ("leanL", "leanR"):
            v = radians(-6 if mode == "leanL" else 6)
            x = 0
            y = (HY + Y) * cos(v) - s * D * sin(v) - HY
            z = D * cos(v) + s * (HY + Y) * sin(v)
        if mode in ("sideL", "sideR"):
            x = 0
            y += s * (1 if mode == "sideL" else -1) * 12 * r
        if mode == "reverse":
            x = -x
        if mode == "hop":
            x = 0
            z = (
                D - 19 * min(1, max(0, (t - 0.4) / 0.45))
                if frame < 50
                else (149 if frame < 52 else 123 + (D - 123) * min(1, max(0, (t - 1.3) / 0.3)))
            )
        if mode == "stand":
            x = 0
            z = D
        q.extend(ik(x, y, z))
    return (HOME + ramp * (np.asarray(q) - HOME)).clip(LO, HI)


def rollout(W, seed=-1, seconds=3.0, mode="walk", trace=None, extra=0.0, lag=0, weak=1.0, arm=0):
    rng = np.random.default_rng(max(0, seed))
    m = mj.MjModel.from_xml_string(xml())
    d = mj.MjData(m)
    d.qpos[7:] = HOME
    # MG996R at 4.8 V, its lowest rated supply: 9.4 kgf cm stall, 0.17 s per 60 degrees.
    # The robot feeds 6 V, so the nominal run keeps a supply margin.
    tau, speed, bias = 0.922, 6.16, np.zeros(12)
    if seed >= 0:
        m.body_mass[1] *= rng.uniform(0.85, 1.2)
        m.body_inertia[1] *= m.body_mass[1] / BASE
        m.body_ipos[1, 0] += rng.uniform(-0.004, 0.004)
        m.geom_friction[1:, 0] = rng.uniform(0.48, 1.1)
        # From 20% below the 4.8 V rating for weak copies up to the 6 V rating
        tau = rng.uniform(0.74, 1.08, 12)
        speed = rng.uniform(5.2, 7.5, 12)
        bias = rng.uniform(-0.025, 0.025, 12)
        mj.mj_setConst(m, d)
        d.qpos[7:] = HOME
    if extra:
        m.body_mass[1] += extra
        m.body_inertia[1] *= m.body_mass[1] / BASE
        mj.mj_setConst(m, d)
        d.qpos[7:] = HOME
    tau = tau * weak
    delay = [HOME] * lag
    mj.mj_forward(m, d)
    heading = 0.0
    prev = HOME
    pen = 0.0
    peak = 0.0
    flight = 0
    longest = 0
    clear = 0.0
    fallen = False
    for frame in range(round(seconds * 50)):
        t = frame * 0.02
        R = d.xmat[1]
        roll = math.atan2(R[7], R[8])
        pitch = math.asin(-np.clip(R[6], -1, 1))
        obs = np.r_[roll, pitch, d.qvel[3:6]]
        if seed >= 0:
            obs += rng.normal(size=5) * [0.01, 0.01, 0.03, 0.03, 0.03]
        heading += obs[4] * 0.02
        target = command(t, obs, W, mode, arm, heading)
        if mode in ("fast", "weave"):
            target = prev + (target - prev).clip(-FAST[6], FAST[6])
        elif mode != "hop":
            target = prev + (target - prev).clip(-0.09, 0.09)
        prev = target
        if lag:
            delay.append(target)
            target = delay.pop(0)
        if trace is not None:
            trace.append(np.r_[t, d.qpos, target])
        pen += (
            0.22 * (roll**2 + pitch**2)
            + 0.00014 * np.sum(d.qvel[3:6] ** 2)
            + 0.000004 * np.sum(d.qvel[6:] ** 2)
        ) * 0.02
        if max(abs(roll), abs(pitch)) > 0.52 or d.qpos[2] < 0.055:
            fallen = True
            break
        for j in range(10):
            v = d.qvel[6:]
            # PD servo with linear motor torque-speed envelope and saturation
            req = 11.9 * (target + bias - d.qpos[7:]) - 0.126 * v
            d.ctrl[:] = np.clip(
                np.clip(req, tau * (-1 - v / speed), tau * (1 - v / speed)), -tau, tau
            )
            peak = max(peak, float(np.max(np.abs(d.ctrl))))
            mj.mj_step(m, d)
            if mode == "hop" and 1 < t < 1.6:
                z = min(d.geom(i + "toe").xpos[2] for i in ["FL", "FR", "RL", "RR"]) - 0.010
                clear = max(clear, z)
                flight = flight + 1 if z > 0 else 0
                longest = max(longest, flight)
    R = d.xmat[1]
    yaw = math.atan2(R[3], R[0])
    x, y = d.qpos[:2]
    score = x - 1.4 * abs(y) - 0.13 * abs(yaw) - pen - float(fallen)
    return dict(
        roll_deg=math.degrees(roll),
        score=float(score),
        x_m=float(x),
        y_m=float(y),
        yaw_deg=math.degrees(yaw),
        fall=fallen,
        peak_Nm=peak,
        clear_mm=float(clear * 1000),
        air_ms=longest * 2,
    )


if __name__ == "__main__":
    (ROOT / "sarama.xml").write_text(xml())
    for mode in ("stand", "walk", "left", "right", "leanL", "leanR", "sideL", "sideR", "hop"):
        print(mode, rollout(np.zeros((8, 8)), mode=mode))
