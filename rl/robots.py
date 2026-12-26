# SPDX-License-Identifier: GPL-3.0-only
"""Which sarama the simulation is about. Choose with SARAMA_BODY:

    mg996c    (unset means this one) the clip-on robot of rl/mg996/clip: the joints of the release, its own
              weights (mg996/clip/weights.json) and more play where the parts click together.
    mg996     the screwed robot of the release: twelve MG996R servos, two ESP32-S3-CAM boards.

The release's own files (sim/, cad/, electronics/, models/) are read from this checkout, or from SARAMA_RELEASE.

Units: metres, radians, N m, rad/s.
"""
import os
from pathlib import Path
from types import SimpleNamespace

REPO = Path(__file__).resolve().parent.parent
BODY = os.environ.setdefault("SARAMA_BODY", "mg996c")
assert BODY in ("mg996c", "mg996"), "SARAMA_BODY is mg996c or mg996"
CLIP = BODY == "mg996c"
MG996 = CLIP or BODY == "mg996"
RELEASE = Path(os.environ.get("SARAMA_RELEASE", REPO)) if MG996 else REPO

WEIGHTS = REPO / "rl/mg996/clip/weights.json"  # of the clip-on robot, written by mg996/clip/weigh.py
# Where each robot's 3D model lies (scene, groups), and where robot_export.py puts what its program needs.
MODEL = ((REPO / "rl/mg996/clip/sarama-clip.glb", REPO / "rl/mg996/clip/groups.json") if CLIP else
         (RELEASE / "models/sarama.glb", RELEASE / "cad/groups.json"))
DATA = REPO / ("rl/mg996/clip/robot" if CLIP else "rl/mg996/robot" if MG996 else "rl/robot")
MESH = "sarama-lod" + ("-" + BODY if MG996 else "") + ".bin"  # in rl/viewer

if MG996:
    R = SimpleNamespace(
        name="mg996",
        thigh=0.0744, shin=0.078, side=0.071, stand=0.1395,  # sim/dog.py L, B, O, D
        hip_x=0.106, hip_y=0.030, foot_y=0.059, toe_r=0.010, stand_z=0.1495,
        # MG996R at 6 V. Data sheet: 11 kgf cm stall, 0.14 s per 60 degrees unloaded.
        tau=1.079, speed=7.48, kp=11.9, kd=0.126,
        # From the weakest copy of sim/dog.py rollout() (4.8 V less 20%) to a strong one at 6 V.
        tau_rng=(0.74, 1.27), speed_rng=(5.2, 9.2),
        # Cheap copies and a tired battery: 60 to 90% of the data sheet, all twelve together.
        tau_bad=(0.65, 0.98), tau_weak=(0.62, 0.95),
        # The motor's own inertia seen through its gears, and the friction of the gears. Nobody has published
        # them for the MG996R. The STS3215, a servo of the same size, weight and torque, was measured on a
        # pendulum by Rhoban (github.com/Rhoban/bam, bam/params/feetech_sts3215_7_4V): 0.026 kg m2 through
        # gears of 1:345, friction 0.04-0.05 N m. The MG996R turns faster, so it is geared lower; the same
        # motor through about 1:290 gives 0.018. sim/dog.py uses 0.0003, which makes the servos too quick.
        arm=0.014, arm_rng=(0.008, 0.020), fric=0.04, fric_rng=(0.02, 0.07),
        # The PCA9685 board that makes the pulses counts 4096 steps in 20 ms: 4.88 us, or half a degree.
        tick=0.00852,  # rad
        low=0.072,  # m, torso this low counts as a fall
        steer_more=1.2,  # turning in a curve: how far past yaw_max the plan may ask, per rad/s of turn
        k=1.2,  # leg length against r0.1, for distances in the planned motions
        # Servo arms fitted askew and gears with play (rad, each side): robots that are scored, and the worse ones in training.
        bias=0.025, dead=0.009, bias_bad=0.052, dead_bad=0.016,
        clip=CLIP,
    )
    if CLIP:  # a clicked joint gives a little more than a screwed one
        R.bias, R.dead, R.bias_bad, R.dead_bad = 0.035, 0.014, 0.060, 0.022
else:
    R = SimpleNamespace(
        name=BODY or "r0.1",
        thigh=0.062, shin=0.065, side=0.0422, stand=0.11475,
        hip_x=0.083, hip_y=0.029, foot_y=0.0323, toe_r=0.008, stand_z=0.1235,
        tau=0.145, speed=8.0, kp=1.6, kd=0.017,
        tau_rng=(0.108, 0.17), speed_rng=(6.2, 9.8),
        tau_bad=(0.09, 0.135), tau_weak=(0.085, 0.13),
        arm=None, arm_rng=None, fric=None, fric_rng=None,  # as in sim/dog.py
        tick=0,  # the ESP32 makes the pulses itself, in steps of 0.03 degrees
        low=0.06,
        steer_more=0.0,
        k=1.0,
        bias=0.025, dead=0.009, bias_bad=0.052, dead_bad=0.016,
        clip=False,
    )
