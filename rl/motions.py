# SPDX-License-Identifier: GPL-3.0-only
"""Planned motions for every skill (environment version 8): joint angles from geometry.

Robot dogs do not learn a wave from nothing. Petoi's Bittle plays a short table (sit back,
hold three legs still, move only the waving leg three times, stand up again); Stanford
Pupper and Unitree's classic controller plan each foot's path and solve the leg angles.
This module does the same for sarama. The trained policy only adds a small correction on
top (env8.py), so the motion is smooth and repeatable before any learning, and what the
robot is asked to do is known, in servo degrees, for every moment.

Units: metres and radians. Frames: +X forward, +Y left, +Z up; the origin of the "ground
frame" is the body's position when standing at HOME, so a planted toe stays at FOOT0.
Legs are ordered FL, FR, RL, RR and joints A (roll), H (hip), K (knee), as everywhere else.
A body pose is (dx, dy, dz, roll, nose_up, yaw) relative to standing.
"""
from dataclasses import dataclass, field

import numpy as np

from robots import CLIP, MG996, R

DT = 0.02
THIGH, SHIN, SIDE, STAND = R.thigh, R.shin, R.side, R.stand  # sim/dog.py L, B, O, D
HIP_X, HIP_Y, FOOT_Y = R.hip_x, R.hip_y, R.foot_y
SX = np.array([1.0, 1.0, -1.0, -1.0])
SY = np.array([1.0, -1.0, 1.0, -1.0])
FOOT0 = np.stack([SX * HIP_X, SY * (HIP_Y + FOOT_Y), np.full(4, -STAND)], 1)  # toe centres


def ease(u):
    """0 to 1 with zero speed and zero acceleration at both ends (minimum-jerk curve)."""
    u = np.clip(u, 0, 1)
    return u ** 3 * (10 - 15 * u + 6 * u ** 2)


def leg_ik(x, y, z):
    """Joint angles for a toe x forward, y outward, z down from the leg's roll joint."""
    down = np.sqrt(np.maximum(z * z + y * y - SIDE * SIDE, 1e-6))
    a = np.arctan2(y, z) - np.arctan2(SIDE, down)
    c = (x * x + down * down - THIGH ** 2 - SHIN ** 2) / (2 * THIGH * SHIN)
    k = np.arccos(np.clip(c, -0.999, 0.999))
    h = np.arctan2(SHIN * np.sin(k), THIGH + SHIN * np.cos(k)) - np.arctan2(x, down)
    return np.stack([a, h, k], -1)


def leg_fk(q):
    """Toe centres in the body frame, (..., 4, 3), from joint angles (..., 12)."""
    q = np.asarray(q).reshape(*np.shape(q)[:-1], 4, 3)
    a, h, k = q[..., 0], q[..., 1], q[..., 2]
    fwd, up = SHIN * np.sin(k), THIGH + SHIN * np.cos(k)
    r, th = np.hypot(fwd, up), np.arctan2(fwd, up) - h
    x, down = r * np.sin(th), r * np.cos(th)
    m, an = np.hypot(down, SIDE), a + np.arctan2(SIDE, down)
    return np.stack([SX * HIP_X + x, SY * (HIP_Y + m * np.sin(an)), -m * np.cos(an)], -1)


def rot(roll, nose, yaw):
    """Body-to-ground rotation matrices; nose is positive nose up."""
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(-nose), np.sin(-nose), np.cos(yaw), np.sin(yaw)
    R = np.empty(np.shape(roll) + (3, 3))
    R[..., 0, 0], R[..., 0, 1], R[..., 0, 2] = cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr
    R[..., 1, 0], R[..., 1, 1], R[..., 1, 2] = sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr
    R[..., 2, 0], R[..., 2, 1], R[..., 2, 2] = -sp, cp * sr, cp * cr
    return R


def body_ik(body, foot=FOOT0):
    """Joint angles (..., 12) that hold the body pose (..., 6) with the toes at foot."""
    body = np.asarray(body, float)
    R = rot(body[..., 3], body[..., 4], body[..., 5])
    d = np.asarray(foot) - body[..., None, :3]
    f = np.einsum("...ji,...lj->...li", R, d)  # ground to body frame
    q = leg_ik(f[..., 0] - SX * HIP_X, SY * f[..., 1] - HIP_Y, -f[..., 2])
    return q.reshape(*q.shape[:-2], 12)


# ------------------------------------------------------------------ emotes
@dataclass
class Emote:
    """One emote: a timed list of body moves, foot steps and paw moves that starts and ends
    standing, as Petoi's tables do. Every move is a minimum-jerk curve.

    body: (t0, t1, pose) - the body goes to pose (mm, mm, mm, deg roll, nose up, yaw).
    steps: (t0, t1, leg, forward mm, outward mm) - the foot is lifted and put down at that
      offset from its standing spot. A dog steps its hind feet forward to sit and its
      forefeet forward to bow, and so does this robot: its hips cannot do it in place.
    paw, paw_q, swing: a leg raised to joint angles paw_q (deg), swinging by swing (deg).
    sway: a body oscillation (nod, look around) during beat.
    """
    body: list
    steps: list = field(default_factory=list)
    paw: int = -1
    paw_q: tuple = (0, 0, 0)
    lift: tuple = (0, 0)  # s, paw goes up (after the weight has moved off it)
    drop: tuple = (0, 0)
    swing: tuple = (0, 0, 0)
    sway: tuple = (0, 0, 0, 0, 0, 0)
    beat: tuple = (0, 1)  # s, when the swing or sway happens
    cycles: float = 3
    both: bool = False  # sway to both sides (else 0 -> swing -> 0 each cycle)
    total: float = 7.0
    hold: tuple = (2.0, 4.8)  # s, the part the scorecard judges
    step_lift: float = 12.0  # mm
    relax: tuple = ()  # (from s, to s, joints): servos switched off meanwhile, as Petoi does at rest


def _si(b):
    b = np.asarray(b, float)
    return np.concatenate([b[..., :3] * 1e-3, np.radians(b[..., 3:])], -1)


def emote_table(e):
    """The emote every 20 ms: joints (T+1, 12), body pose (T+1, 6), planted feet (T+1, 4)."""
    t = np.arange(round(e.total / DT) + 1) * DT
    B, last = np.zeros((len(t), 6)), np.zeros(6)
    for t0, t1, pose in e.body:
        pose = _si(pose)
        B += ease((t - t0) / (t1 - t0))[:, None] * (pose - last)
        last = pose
    u = np.clip((t - e.beat[0]) / (e.beat[1] - e.beat[0]), 0, 1) * e.cycles
    if e.both:  # a sine eased in and out, so it starts and stops at rest
        osc = np.sin(2 * np.pi * u) * ease(u / 0.4) * ease((e.cycles - u) / 0.4)
    else:
        osc = (1 - np.cos(2 * np.pi * u)) / 2
    B += osc[:, None] * _si(e.sway)
    foot = np.broadcast_to(FOOT0, (len(t), 4, 3)).copy()
    down = np.ones((len(t), 4), bool)
    at = np.zeros((4, 2))
    for t0, t1, leg, dx, dy in e.steps:
        v, new = np.clip((t - t0) / (t1 - t0), 0, 1), np.array([dx, SY[leg] * dy]) * 1e-3
        foot[:, leg, :2] += ease(v)[:, None] * (new - at[leg])
        foot[:, leg, 2] += e.step_lift * 1e-3 * np.sin(np.pi * v) ** 2
        down[:, leg] &= (v <= 0) | (v >= 1)
        at[leg] = new
    q = body_ik(B, foot)
    if e.paw >= 0:
        up = ease((t - e.lift[0]) / (e.lift[1] - e.lift[0])) - ease((t - e.drop[0]) / (e.drop[1] - e.drop[0]))
        i = slice(3 * e.paw, 3 * e.paw + 3)
        raised = np.radians(np.asarray(e.paw_q, float) + osc[:, None] * np.asarray(e.swing, float))
        q[:, i] = (1 - up[:, None]) * q[:, i] + up[:, None] * raised
        down[:, e.paw] &= up < 1e-3
    return soften(q), B, down


EMOTES = {}  # filled in at the end of this file


# ------------------------------------------------------------------- gaits
@dataclass
class Gait:
    """A foot-path gait: each toe moves back at body speed while down, then swings forward."""
    hz: float  # strides a second
    duty: float  # share of the stride a foot is down
    off: tuple  # cycle offset of each foot (stance while (phase + off) % 1 < duty)
    lift: float = 0.016  # m, peak toe height in the swing
    drop: float = 0.004  # m, body carried this much lower than standing
    gain: float = 1.0  # planned speed / commanded speed, for servo lag and slip
    x0: float = 0.0  # m, toe path centre ahead of the hip
    nose: float = 0.0  # rad, body pitch trim
    push: float = 0.0  # m, extra leg length for the two feet that carry a lifted foot's load
    sway: float = 0.0  # m, body surges back and forth twice a stride by this much, which
    sway_ph: float = 0.0  # rad  moves the balance point away from each lifting foot (walk)
    ramp: float = 0.6  # s, stride grows from zero over this time
    yaw_p: float = 2.0  # turn rate asked for per rad of heading error, 1/s
    yaw_max: float = 0.5  # rad/s


LIM_LO = np.radians(np.tile([-13.0, 6.0, 20.0], 4))  # the firmware's soft limits (gait.h)
LIM_HI = np.radians(np.tile([7.0, 46.0, 88.0], 4))
KNEE = np.radians(2.5)


def soften(q):
    """Bend every curve gently into the joint limits instead of cutting it off there: from
    2.5 degrees before a limit on, the angle approaches it exponentially and never crosses."""
    a, b = LIM_HI - KNEE, LIM_LO + KNEE
    q = np.where(q > a, LIM_HI - KNEE * np.exp(-np.maximum(q - a, 0) / KNEE), q)
    return np.where(q < b, LIM_LO + KNEE * np.exp(-np.maximum(b - q, 0) / KNEE), q)


def gait_ref(g, phase, vx, vy, wz, amp, roll_fixed, soft=True):
    """Joint angles (n, 12) and planned contacts (n, 4). phase in cycles, speeds in m/s, rad/s."""
    n = len(phase)
    vx, vy, wz = (np.broadcast_to(np.asarray(v, float) * amp, (n,)) for v in (vx, vy, wz))
    cyc = (phase[:, None] + g["off"]) % 1.0
    duty, hz = g["duty"][:, None], g["hz"][:, None]
    # Speed of the ground under each toe, seen from the body.
    gx = -g["gain"][:, None] * (vx[:, None] - wz[:, None] * FOOT0[:, 1])
    gy = -g["gain"][:, None] * (vy[:, None] + wz[:, None] * FOOT0[:, 0])
    gy = np.where(roll_fixed[:, None], 0.0, gy)
    down = cyc < duty
    b = np.clip((cyc - duty) / (1 - duty), 0, 1)
    ts, tw = duty / hz, (1 - duty) / hz  # stance and swing time
    # Stance: straight line at ground speed. Swing: a cubic that leaves and meets the floor
    # at ground speed, so a landing toe does not scrub.
    m = tw / ts  # end slopes of the swing, in units of the stance travel
    herm = (0.5 * (2 * b ** 3 - 3 * b ** 2 + 1) + m * (b ** 3 - 2 * b ** 2 + b)
            - 0.5 * (-2 * b ** 3 + 3 * b ** 2) + m * (b ** 3 - b ** 2))
    s = np.where(down, cyc / duty - 0.5, herm)
    x, y = gx * ts * s, gy * ts * s
    z = g["lift"][:, None] * amp[:, None] * np.sin(np.pi * b) ** 2 * ~down
    # A lifted foot's load goes to its two neighbours, not to the diagonal foot. Their legs
    # give way a little (servos are springs), so they are planned slightly longer.
    bump = np.sin(np.pi * b) ** 2 * ~down
    load = np.maximum(bump[:, [1, 0, 0, 1]], bump[:, [2, 3, 3, 2]])
    # (1 - bump), not "while down": the extra length must fade, or it jumps as a foot lifts.
    z = z - (g["push"] * amp)[:, None] * load * (1 - bump)
    foot = np.stack([FOOT0[:, 0] + g["x0"][:, None] + x, FOOT0[:, 1] + y, FOOT0[:, 2] + z], -1)
    body = np.zeros((n, 6))
    body[:, 0] = amp * g["sway"] * np.sin(4 * np.pi * phase + g["sway_ph"])
    body[:, 2] = -g["drop"]
    body[:, 4] = g["nose"]
    q = body_ik(body, foot)
    return (soften(q) if soft else q), down


def gait_arrays(gaits):
    """Stack Gait objects, one per robot, into arrays for gait_ref."""
    return {k: np.array([getattr(g, k) for g in gaits], float)
            for k in ("hz", "duty", "off", "lift", "drop", "gain", "x0", "nose", "push", "sway", "sway_ph", "ramp", "yaw_p", "yaw_max")}


# ------------------------------------------------- the motions sarama performs
def sit_down(p, until, **kw):
    """Sit like a dog: hind feet step forward, the body rocks back and down until the folded
    hind knees rest on the floor. Resting there, the hind servos hold almost nothing; hovering
    just above it they would run at their torque limit (README, "Planned motions").

    p: lean (mm forward while the hind feet step), step (mm), dx, dy, dz, nose (the seat),
    up_dx, up_dz, up_nose (a point on the way up), out (lean while stepping back), lift (mm),
    t_up (s from the seat to the point on the way up).
    until: when to start getting up, s.
    """
    u, v = until, until + p["t_up"]
    return Emote(
        body=[(0.2, 0.75, (p["lean"], 0, 0, 0, 0, 0)), (1.05, 2.15, (p["dx"], p["dy"], p["dz"], 0, p["nose"], 0)),
              (u, v, (p["up_dx"], 0, p["up_dz"], 0, p["up_nose"], 0)), (v - 0.2, v + 0.6, (p["out"], 0, 0, 0, 0, 0)),
              (v + 0.95, v + 1.55, (0, 0, 0, 0, 0, 0))],
        steps=[(0.62, 0.87, 3, p["step"], 0), (0.87, 1.12, 2, p["step"], 0),
               (v + 0.5, v + 0.75, 2, 0, 0), (v + 0.75, v + 1.0, 3, 0, 0)],
        step_lift=p["lift"], total=round(v + 2.0, 2), **kw)


# The searches for sit, wave and shake hands ended on nearly the same seat, so they share one.
SEAT = dict(lean=22, step=11, dx=-58, dy=-2.5, dz=-25.5, nose=16.2, up_dx=22, up_dz=-11, up_nose=5, out=19.5, lift=12, t_up=1.43)


def wave(p):  # Petoi's "hi", Unitree's "Hello": sitting, only the raised paw moves, three times
    return sit_down(p, 6.1, paw=1, paw_q=(-3, 9, 84), swing=(0, 3, -23), lift=(2.05, 2.75), drop=(5.35, 5.95),
                    beat=(2.75, 5.35), cycles=3, hold=(2.75, 5.35))


def shake(p):  # Petoi's "hsk": sit, hold the paw out, three small shakes
    return sit_down(p, 5.75, paw=1, paw_q=(-3, 9, 66), swing=(0, 5, -13), lift=(2.05, 2.65), drop=(5.0, 5.6),
                    beat=(2.95, 4.75), cycles=3, hold=(2.75, 4.95))


def seat(p):
    return sit_down(p, 5.0, hold=(2.4, 4.9))


def lie(x):  # down on folded legs, forepaws in front: dx, dz, nose
    # No reachable pose rests fully on the folded hind knees: they stay 1-3 mm up and hold 72%
    # of stall. Switched off, they let the body settle that last millimetre and rest.
    # x: dx, dz, nose, then the way up as in sit_down: dx, dz, nose, time.
    dx, dz, nose, udx, udz, un, t_up = x
    u, v = 4.9, 4.9 + t_up
    return Emote(body=[(0.3, 1.8, (dx, 0, dz, 0, nose, 0)), (u, v, (udx, 0, udz, 0, un, 0)), (v - 0.2, v + 0.9, (0,) * 6)],
                 total=round(v + 1.4, 2), hold=(2.0, 4.8), relax=(2.1, 4.8, (7, 8, 10, 11)))


def bow(x):  # Petoi's "str", Unitree's "Stretch": chest down, rump up. dx, dz, nose
    return Emote(body=[(0.3, 1.6, (x[0], 0, x[1], 0, x[2], 0)), (4.8, 6.1, (0,) * 6)], total=6.8, hold=(1.8, 4.7))


def pee(x):  # Petoi's "pee": weight off the leg, lift it, three small moves. dx, dy, dz, H, K, roll, nose
    return Emote(body=[(0.2, 1.2, (x[0], x[1], x[2], x[5], x[6], 0)), (5.2, 6.2, (0,) * 6)],
                 paw=2, paw_q=(5, x[3], x[4]), swing=(0, 8, -9), lift=(1.1, 1.8), drop=(4.6, 5.3),
                 beat=(2.0, 4.4), cycles=3, total=6.8, hold=(1.9, 4.5))


EMOTES.update(
    wave=wave(SEAT), sit=seat(SEAT), shake=shake(SEAT),
    lie=lie((-57.4, -36.5, 4.7, 9, -15, 3.2, 1.22)), bow=bow((7, -4, -10.5)), pee=pee((18, -4, 2.5, 37, 84, 1.4, -0.8)),
    nod=Emote(
        body=[(0.2, 0.9, (-3, 0, -2.5, 0, 0, 0)), (5.9, 6.6, (0, 0, 0, 0, 0, 0))],
        sway=(0, 0, 0, 0, 9, 0), both=True, beat=(1.0, 5.8), cycles=3, total=7.0, hold=(1.4, 5.4)),
    look=Emote(
        body=[(0.2, 0.9, (0.5, 0, 1.0, 0, 0, 0)), (5.9, 6.5, (0, 0, 0, 0, 0, 0))],
        sway=(0, 0, 0, 0, 0, 9), both=True, beat=(1.0, 5.8), cycles=2, total=7.0, hold=(1.4, 5.4)),
)

def brace(low=0.026 * R.k, wide=0.020 * R.k, front=0.017 * R.k, rear=0.002 * R.k):
    """Joint angles of the stance a dog takes when it expects a shove: low, feet wide apart,
    forefeet ahead. Standing still in it, 192 of 192 randomised robots stayed up through 8 s
    of kicks to 0.6-1.1 m/s, and 99% with weak servos and misfitted horns; at HOME fewer than
    10% do. A higher brace (16 mm down) lost 5%."""
    foot = FOOT0 + np.stack([np.where(FOOT0[:, 0] > 0, front, -rear), np.sign(FOOT0[:, 1]) * wide, np.zeros(4)], 1)
    return body_ik(np.array([0, 0, -low, 0, 0, 0.0]), foot)


BRACE_Z, BRACE_S = -0.026 * R.k, 0.6  # m, and seconds to get into it

# Getting up after a fall, as Petoi's robots do from their rest pose: fold the legs, wait for
# them to get there from wherever they lie, then rise slowly to standing. The hind legs go
# first: the hind knees carry the most, and that leans the weight forward off them. Searched
# on healthy, weak and heavy robots. With no sensors and no learning it gets 90, 61 and 78%
# of them up; all legs together from an even crouch 86, 25 and 52%.
FOLD = np.radians([6.0, 45.0, 87.0] * 2 + [-12.5, 45.5, 74.0] * 2)
FOLD_WAIT, FOLD_RISE, FOLD_LAG = 0.6, 1.65, 0.45  # s; the front legs start FOLD_LAG later


def get_up(t, home):
    """(T, 12) joint angles and (T, 6) body pose for getting up, at times t."""
    u = ease((np.asarray(t)[:, None] - FOLD_WAIT - np.repeat([FOLD_LAG, 0], 6)) / FOLD_RISE)
    q = FOLD + u * (home - FOLD)
    front, rear = (leg_fk(home)[k, 2] - leg_fk(q)[:, k, 2] for k in (0, 2))  # hip heights against standing
    b = np.zeros((len(q), 6))
    b[:, 2], b[:, 4] = (front + rear) / 2, np.arctan2(front - rear, 2 * HIP_X)
    return q, b
_TROT = (0.0, 0.5, 0.5, 0.0)
GAITS = dict(
    walk=Gait(hz=1.25, duty=0.66, off=(0.75, 0.25, 0.0, 0.5), lift=0.0083, drop=0.002, gain=1.2, x0=-0.008,
              nose=-0.0155, push=0.0057, sway=0.003, sway_ph=-0.9, yaw_p=2.4),
    trot=Gait(hz=2.1, duty=0.56, off=_TROT, lift=0.0093, drop=0.0017, gain=1.33, x0=-0.0024, nose=-0.002,
              push=0.0065, yaw_p=2.4),
    back=Gait(hz=1.6, duty=0.644, off=_TROT, lift=0.0094, drop=0.0023, gain=0.95, x0=0.0004, push=0.0069,
              yaw_p=2.8),
    side=Gait(hz=1.86, duty=0.602, off=_TROT, lift=0.0085, drop=0.0039, gain=1.1, x0=-0.0018, nose=-0.001,
              push=0.0068, yaw_p=1.8),
    turn=Gait(hz=1.77, duty=0.567, off=_TROT, lift=0.0086, drop=0.0045, gain=1.05, x0=-0.0023, nose=-0.0073,
              push=0.0066),
)


# ----------------------------------------------------- the MG996R robot's own plans
# Same movements on legs 1.2 times as long with servos about 2.3 times as strong for the
# robot's weight. Found with motion_search.py, which starts from the r0.1 plans scaled up.
if MG996:
    SEAT = dict(lean=19.6, step=27.7, dx=-61, dy=0, dz=-32.8, nose=18.2, up_dx=-3.4, up_dz=-14, up_nose=8.3, out=21.6, lift=12.4, t_up=1.4)
    EMOTES.update(
        wave=wave(SEAT), sit=seat(SEAT), shake=shake(SEAT),
        lie=lie((-73.8, -42.1, 4.1, -18.7, -20.7, 2.35, 1.09)), bow=bow((21, -8, -13.35)),
        pee=pee((20.9, -9.5, 2.5, 38.6, 86, 1.1, -0.7)))
    GAITS.update(
        walk=Gait(hz=0.9, duty=0.613, off=(0.75, 0.25, 0.0, 0.5), lift=0.0096, drop=0.0017, gain=0.99, x0=-0.0082,
                  nose=-0.0157, push=0.0052, sway=0.0059, sway_ph=-0.73, yaw_p=2.16),
        trot=Gait(hz=1.46, duty=0.53, off=_TROT, lift=0.0092, drop=0.0017, gain=0.93, x0=-0.0037, nose=-0.0159,
                  push=0.0013, yaw_p=3.2),
        back=Gait(hz=1.31, duty=0.529, off=_TROT, lift=0.01, drop=0.0058, gain=0.96, x0=0.0101, nose=-0.0078,
                  push=0.0051, yaw_p=2.75),
        side=Gait(hz=1.46, duty=0.532, off=_TROT, lift=0.0094, drop=0.0077, gain=0.96, x0=-0.0022, nose=-0.0027,
                  push=0.0052, yaw_p=1.37),
        turn=Gait(hz=1.38, duty=0.503, off=_TROT, lift=0.0088, drop=0.0067, gain=0.91, x0=-0.0028, nose=-0.0169,
                  push=0.0065),
    )
if CLIP:  # it sits on the printed ends of its thighs, 9 mm further down
    SEAT = dict(lean=18.46, step=21.76, dx=-56.78, dy=-0.13, dz=-20.28, nose=16.96, up_dx=-0.97, up_dz=-15.06, up_nose=8.74, out=17.88, lift=12.57, t_up=1.47)
    EMOTES.update(wave=wave(SEAT), sit=seat(SEAT), shake=shake(SEAT), lie=lie((-71.4, -44.56, 2.12, -18.71, -16.73, 0.41, 1.1)))
