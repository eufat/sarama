# SPDX-License-Identifier: GPL-3.0-only
"""Vectorised sarama training environment: many robots, several skills, one engine.

Every skill is a config object (SKILLS below) — reset distribution, reward
weights, termination rule, joint limits. The engine never branches on a skill
name except through those configs, so adding a skill is one more entry.

Units: metres, radians, seconds. Control runs at 50 Hz (DT) like the firmware;
physics runs 10 substeps of 2 ms with the repo's servo model in between.
Frames: world +X forward, +Z up. Body frame is the repo CAD frame.
"""

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import mujoco as mj
import numpy as np

from robots import R
from model import HOME, JNT_HI, JNT_LO, NQ, NV, JOINTS, build_xml

DT = 0.02
SUBSTEPS = 10
STAND_Z = R.stand_z  # base origin height with feet on the floor at HOME
TOE_R = R.toe_r
CONTACT_EPS = 0.002  # a toe within 2 mm of the floor counts as touching
OBS_DIM = 52
HEADING_COL = OBS_DIM - 2  # observation slot of the heading error (version 5 gaits)

# Servo model, identical in form to sim/dog.py rollout(): PD toward the target
# with a linear torque-speed envelope and hard saturation at tau (MG90S class).
KP, KD = R.kp, R.kd
TAU_NOM, SPEED_NOM = R.tau, R.speed

# Per-joint action scale (A roll, H hip, K knee) chosen so |a|=1 spans roughly
# the mechanical range around HOME. Skills multiply this by their own factor.
ACT_SCALE = np.tile([0.3, 0.5, 0.8], 4)

# Sim-only joint range for the roll-over stunt. The hardware hip stops at 0..1
# rad; a full roll needs the legs to sweep over the back, which the printed
# servo mounts cannot do. Anything trained with this is NOT transferable.
UNLOCKED_LO = np.tile([-1.0, -2.4, 0.05], 4)
UNLOCKED_HI = np.tile([1.0, 2.4, 2.4], 4)

# The firmware's soft limits (firmware/sarama/gait.h lo[], hi[]: abduction -13..7 deg,
# hip 6..46, knee 20..88). Emotes reach the robot as keyframe tables the firmware plays
# (keyframes.py), so from environment version 2 they train inside these limits.
SOFT_LO = np.radians(np.tile([-13.0, 6.0, 20.0], 4))
SOFT_HI = np.radians(np.tile([7.0, 46.0, 88.0], 4))

# Environment versions. Each run records its version in layout.json, so older runs are
# still scored, recorded and exported exactly as they were trained.
#   0 (runs v1 to v3): as 1, but the jump still had servos of the real strength.
#   1 (runs up to v7): the joint target jumps straight to the commanded pose, and every
#     skill uses the full mechanical range.
#   2: joint targets move toward the command at most `slew` rad/s per skill, emotes are
#     clipped to the firmware soft limits, and target jitter and speed cost reward.
#   3: "walk" is a dog's lateral-sequence walk (up to version 2 it was a trot at walking
#     speed, which is now LEGACY["walk"]), and trot, walking backwards and sidestepping
#     are added.
#   4: walk, trot and walking backwards keep each leg's first joint (the roll/abduction
#     servo, A) at its home angle; only the hip and knee servos move.
#   5: walk, trot, walking backwards and sidestepping see their heading error (how far
#     they have turned from the heading they should hold) in the observation, and in
#     training half their episodes start up to 20 degrees off it.
#   6: look around no longer observes its heading, so it has to find a twist that
#     repeats without feedback, as the keyframe table the firmware plays must. (Run v14:
#     it did not learn to track its twist that way.)
#   7: look around sees its heading again, as up to version 5. What stays from v14 is
#     the reward for keeping the feet where they first touched down.
#   8: a planned motion (motions.py) plus a small learned correction, on the sensors the
#     real robot has, with worse servos and sensors in the simulation (env8.py).
#   9: fall recovery no longer assumes the robot knows how its legs lie (its servos cannot
#     tell). It folds the legs, a pose any fallen robot can take, then rises slowly, with a
#     third of the learned correction it had, and is paid for following that plan.
#  10: the gaits also practise curves (up to version 9 they only ever held a straight line,
#     so the phone's steering met policies that had never seen it), and fall recovery starts
#     where the firmware lets it start: with the body level within 25 degrees.
ENV_VERSION = 10


def run_env_version(run_dir, skill=None):
    """The environment version a run was trained with (0 or 1 for runs made before versions).
    A run put together from several runs (assemble.py) records one per skill."""
    p = Path(run_dir) / "layout.json"
    if not p.exists():
        return ENV_VERSION
    lay = json.loads(p.read_text())
    # Runs v1 to v3 predate both the version and the simulation-only labels that came with
    # the jump's stronger servos (v4). Their recorded airtimes match the real strength.
    oldest = 1 if "sim_only" in lay else 0
    return lay.get("env_versions", {}).get(skill, lay.get("env_version", oldest))

# Emotes, sized by a search with the real joint limits and servo model (README):
# - the lowest stable crouch brings the torso 50 mm down (belly 55 mm off the floor;
#   the legs cannot fold far enough for the belly to reach it),
# - the most nose-up stable sit is about 21 deg (front legs straight, rear folded;
#   the rear stays about 65 mm up),
# - shifting the weight left lets the robot stand on three legs and wave the
#   front-right paw 26-41 mm off the floor,
# - the most nose-down stable play bow is about 17 deg (front folded, rear straight),
# - with all four feet planted the body can nod +-10 deg (feet slip past +-12) and
#   twist +-12 deg about vertical (under 3 mm of foot slip),
# - shifting the weight right and forward holds the rear-left paw 35 mm up.
LIE_DROP = 0.045  # m the torso should come down to count as lying (best found: 50 mm)
SIT_PITCH = np.radians(19)  # nose-up target for sitting (best found: 21 deg)
BOW_PITCH = np.radians(-15)  # nose-down target for the play bow (best found: 17 deg)
# Inside the firmware soft limits (version 2) the same search reaches 13 deg nose down
# (lie down 44 mm, sit 25 deg, wave paw 72 mm, leg lift 38 mm: all still clear their
# checks), so the play bow aims for 12 deg and counts from 10.
BOW_PITCH_V2, BOW_MIN_V2 = np.radians(-12), np.radians(-10)
NOD_AMP = np.radians(9)  # nod: body pitch follows NOD_AMP * sin(clock)
LOOK_AMP = np.radians(12)  # look around: body yaw follows LOOK_AMP * sin(clock)
WAVE_MID, WAVE_AMP = 0.034, 0.010  # paw height target: 24-44 mm, once per clock cycle
PAW_HOLD = 0.035  # m, raised paw height for shake hands and the leg lift
HOLD_S = 2.0  # posture skills are scored over the last 2 s of the episode


@dataclass
class Skill:
    name: str
    title: str
    episode_s: float
    reset: str  # "stand" | "drop" — initial-state distribution
    act_scale: float = 1.0
    unlocked: bool = False  # sim-only wide joint range
    torque_scale: float = 1.0  # sim-only servo strength multiplier (1 = real MG90S model)
    sim_only: str = ""  # why this skill cannot transfer to the real robot, shown in the viewer
    terminate_on_fall: bool = True
    push: tuple = None  # (min_interval_s, max_interval_s, min_speed, max_speed)
    cmd: tuple = None  # (low, high) for the commanded quantity
    clock_hz: float = 2.0  # rate of the phase clock the policy observes (trot, wave)
    pose: str = ""  # emote kind (lie, sit, wave, ...): a posture held and scored over the last HOLD_S
    paw: int = -1  # toe raised by the emote (0 FL, 1 FR, 2 RL, 3 RR), -1 for none
    slew: float = 0.0  # version 2: max joint target speed, rad/s (0 = unlimited)
    # Footfall clock: the cycle fraction at which each foot's stance ends counting from
    # the clock (FL, FR, RL, RR; a foot is in stance while (phase + offset) % 1 < duty).
    gait_off: tuple = (0.0, 0.5, 0.5, 0.0)  # trot: diagonal pairs together
    duty: float = 0.6  # share of the cycle each foot spends on the floor
    cmd_sign: bool = False  # command drawn with a random sign (turn left/right, step left/right)
    min_speed: float = 0.0  # gaits: slowest average speed that counts as success, m/s
    fixed_roll: bool = False  # version 4: roll (A) joints held at home, only hips and knees move
    heading_obs: bool = False  # version 5: the heading error is in the observation
    firmware_limits: bool = False  # version 2: targets clipped to the firmware soft limits
    w: dict = field(default_factory=dict)  # reward weights by term name


# Reward weights are per control step (50 Hz). Comments give the intent; the
# term definitions live in BatchEnv._terms so every skill shares one meaning.
SKILLS = {
    s.name: s
    for s in [
        Skill(
            # A dog's walk (environment version 3). Dogs walk with a lateral-sequence
            # footfall pattern (Catavitello et al. 2015, see dogref.py): each hind foot is
            # followed by the front foot on the same side, here a quarter cycle later
            # (left hind, left fore, right hind, right fore). Each foot is down 75% of its
            # cycle, so one foot swings at a time and three are always down, at 1.5 strides a
            # second. The dogs measured walked with 0.58-0.63 at Froude 0.2-0.3, about ten
            # times sarama's relative speed; slower walks keep feet down longer. With 0.6 the
            # robot spent long stretches on two same-side feet, tipped, and drifted back to
            # pairing diagonal feet (limb phase 0.45 by v9 iteration 1000, duty 0.70).
            "walk", "Walk", 8.0, "stand", act_scale=0.6, cmd=(0.06, 0.15), clock_hz=1.5,
            gait_off=(0.75, 0.25, 0.0, 0.5), duty=0.75, min_speed=0.04,
            # The footfall clock pays double here: at 1.5 the first 200 iterations of v9 walked
            # with diagonal pairs (limb phase 0.62, feet on the clock 77% of the time, where
            # standing still already scores 60%). With swing raised to 1.0 as well, the walk
            # marched, lifting its feet 29 mm (trot: 16 mm; the repo's scripted walk peaks at
            # 11-13 mm), so swing is back at 0.6 and lifting a foot above 15 mm costs reward.
            # (v10: gait 3.0 -> 5.0, to even out the timing: v9 ended at limb phase 0.39
            # where an even four-beat walk is 0.25.)
            w=dict(track_vx=1.5, track_vy=0.5, hold_yaw=0.5, gait=5.0, swing=0.6, lift_high=-30.0,
                   tilt=-2.0,
                   height=-150.0, vz=-10.0, ang_xy=-0.02, act_rate=-0.02, torque=-0.004,
                   pose=-0.05, air=1.0, alive=0.2, fall=-5.0, body_contact=-0.5),
        ),
        Skill(
            # The fast gait: diagonal pairs together, 2.5 strides a second (the "walk" of runs
            # v1-v8, faster). A dog's trot keeps each foot down 40-47% of the stride with a
            # moment of flight (Kano et al. 2016); sarama cannot leave the floor (see the jump
            # findings), so its feet share the stride 50/50 instead.
            "trot", "Trot", 8.0, "stand", act_scale=0.6, cmd=(0.15, 0.28), clock_hz=2.5,
            duty=0.5, min_speed=0.12,
            w=dict(track_vx=1.5, track_vy=0.5, hold_yaw=0.5, gait=1.0, swing=0.6, tilt=-2.0,
                   height=-150.0, vz=-10.0, ang_xy=-0.02, act_rate=-0.02, torque=-0.004,
                   pose=-0.05, air=1.0, alive=0.2, fall=-5.0, body_contact=-0.5),
        ),
        Skill(
            # Walking backwards. No study of dogs walking backwards was found, so this keeps
            # the diagonal clock of the trot at walking speed.
            # Commands are 0.04-0.10 m/s, around the repo's scripted reverse gait (sim/dog.py
            # "reverse": 0.062 m/s); 0.06-0.15 was beyond what it could do going straight.
            "back", "Walk backwards", 8.0, "stand", act_scale=0.6, cmd=(-0.10, -0.04),
            min_speed=0.03,
            # Speed tracking pays double. (At 1.5 the v9 policy's net speed fell to zero after
            # iteration 500; the cause turned out to be circling, fixed by the heading term
            # below, not a lack of speed reward.)
            w=dict(track_vx=3.0, track_vy=0.5, hold_yaw=0.5, gait=1.0, swing=0.6, tilt=-2.0,
                   height=-150.0, vz=-10.0, ang_xy=-0.02, act_rate=-0.02, torque=-0.004,
                   pose=-0.05, air=1.0, alive=0.2, fall=-5.0, body_contact=-0.5),
        ),
        Skill(
            # Sidestepping left or right (the firmware's side steps), diagonal clock. The feet
            # move sideways through the abduction joints, whose range is about 30 degrees.
            # The repo's scripted side step (sim/dog.py "sideL") moves 0.029 m/s; commands
            # of 0.03-0.08 were mostly out of reach, so from v9 iteration ~520 they are 0.02-0.05.
            "side", "Sidestep", 8.0, "stand", act_scale=0.6, cmd=(0.02, 0.05), cmd_sign=True,
            min_speed=0.02,
            # (v13: hold_vx 0.5 -> 1.0 with a narrower kernel, plus on_line: v12 crept 6 cm forward
            # or back over its 27 cm, each robot its own way, from its randomised servos.)
            w=dict(track_side=1.5, hold_vx=1.0, on_line=1.0, hold_yaw=0.5, gait=1.0, swing=0.6, tilt=-2.0,
                   height=-150.0, vz=-10.0, ang_xy=-0.02, act_rate=-0.02, torque=-0.004,
                   pose=-0.05, air=1.0, alive=0.2, fall=-5.0, body_contact=-0.5),
        ),
        Skill(
            "turn", "Turn in place", 8.0, "stand", act_scale=0.6, cmd=(0.5, 1.0), cmd_sign=True,
            # (v14: plus on_spot, staying near where it started. Paid for a level body, the
            # turn's centre wandered 6.4 cm in 8 s, against 4.0 cm in v9; with on_spot it ended
            # 5.9 cm off. The centre loops (7-9 cm out at 4 s, back to 4-6 cm at 8 s), as when
            # pivoting near the feet, rather than drifting away. Neither on_spot 3.0 (v16) nor
            # a five times narrower still_xy kernel (v17) changed it, so both are as in v14.)
            w=dict(track_wz=1.5, still_xy=0.5, on_spot=1.0, gait=1.0, swing=0.6, tilt=-2.0, height=-150.0,
                   vz=-10.0, ang_xy=-0.02, act_rate=-0.02, torque=-0.004, pose=-0.05, air=1.0,
                   alive=0.2, fall=-5.0, body_contact=-0.5),
        ),
        Skill(
            # A brute-force search over 2,048 scripted crouch-extend-tuck motions found
            # the real MG90S model leaves the floor at 0.23 m/s at best (~3 mm, matching
            # sim/hop.py's 2.7 mm). A visible jump needs stronger servos, so this skill
            # is simulation-only with 3x torque.
            "jump", "Jump", 4.0, "stand", act_scale=1.0, torque_scale=3.0,
            sim_only="servos 3x stronger than the real MG90S",
            # Paid only for height the torso gains after leaving the floor with upward
            # speed. Snapping the legs up under a falling or tall-standing body earns
            # nothing, because the torso never rises after liftoff.
            # v5 learned to bounce 4 mm about 8 times a second: every liftoff and landing
            # paid, however small. Now takeoff pays only above 0.15 m/s (beyond what the
            # real servos manage), and each landing pays the square of the hop height
            # above 3 mm, so one 15 mm hop is worth more than thirty 4 mm bounces.
            w=dict(takeoff=30.0, hop_land=20.0, land_ok=3.0, tilt=-2.0, drift=-2.0,
                   spin=-0.05, act_rate=-0.003, alive=0.2, fall=-5.0, body_contact=-1.0),
        ),
        Skill(
            "balance", "Balance under pushes", 8.0, "stand", act_scale=0.6,
            push=(1.4, 2.4, 0.6, 1.1),
            w=dict(alive=1.0, tilt=-3.0, height=-150.0, settle=-0.5, ang_xy=-0.02,
                   act_rate=-0.01, torque=-0.004, pose=-0.1, fall=-10.0, body_contact=-0.5),
        ),
        Skill(
            "recover", "Fall recovery", 5.0, "drop", act_scale=1.0, terminate_on_fall=False,
            w=dict(upright=1.0, stand_high=2.0, stand_pose=1.0, rise_progress=10.0,
                   act_rate=-0.005, torque=-0.002, spin=-0.01),
        ),
        Skill(
            "roll", "Roll over", 6.0, "roll_mix", act_scale=1.0,
            unlocked=True, terminate_on_fall=False,
            sim_only="hip travel unlocked beyond the real servo mounts",
            # No reward for merely being part-way round: that paid robots to lie on
            # their backs. After the full turn, spinning on is penalised so they settle.
            w=dict(roll_progress=20.0, roll_bonus=30.0, upright_after=1.0, stand_high=2.0,
                   rise_after=10.0, spin_after=-0.05,
                   stand_pose=1.0, act_rate=-0.005, torque=-0.002),
        ),
        # Jump and roll above are kept so runs v1-v6 can still be replayed and scored,
        # but they are no longer trained by default: the real robot cannot do either
        # (a crouch-then-extend hop with real servos rises 0.4 mm; a roll needs the hips
        # unlocked past the servo mounts). The emotes below use the real joints and servos.
        Skill(
            "wave", "Wave", 6.0, "stand", act_scale=1.0, clock_hz=1.0, pose="wave", paw=1,
            # Shift the weight onto three legs, then wave the front-right paw up and
            # down in time with a 1 Hz clock the policy observes.
            w=dict(paw_up=1.0, paw_wave=1.5, three_down=0.5, tilt=-2.0, alive=0.2,
                   act_rate=-0.01, torque=-0.002, fall=-10.0, body_contact=-0.5),
        ),
        Skill(
            "sit", "Sit", 6.0, "stand", act_scale=1.0, pose="sit",
            # Front legs straight, rear legs folded: nose up about 19 deg, all four feet
            # down, no sideways lean. With feet_down at 0.5 the first test sat and lifted
            # a paw as well (that became "shake"), so keeping the feet down now weighs more.
            w=dict(sit_pitch=2.0, roll_level=-3.0, feet_down=2.0, still=0.5, alive=0.2,
                   act_rate=-0.01, torque=-0.002, fall=-10.0, body_contact=-0.5),
        ),
        Skill(
            "lie", "Lie down", 6.0, "stand", act_scale=1.0, pose="lie",
            # Fold all four legs and bring the torso down level, as far as the joints
            # allow. Knees on the floor are fine here, so body contact is not penalised.
            w=dict(low=2.0, tilt=-3.0, feet_down=0.5, still=0.5, alive=0.2,
                   act_rate=-0.01, torque=-0.002, fall=-10.0),
        ),
        # More emotes from other robot dogs (Petoi Bittle, Yahboom DOGZILLA, Luwu XGO,
        # Unitree Go2, Xiaomi CyberDog), kept to what sarama's joints can do; see
        # rl/EMOTES.md for the survey and the ones that were left out.
        Skill(
            "shake", "Shake hands", 6.0, "stand", act_scale=1.0, pose="shake", paw=1,
            # Sit back a little and hold the front-right paw out at about 35 mm.
            w=dict(sit_pitch=1.0, paw_up=1.0, paw_hold=1.5, three_down=2.0, roll_level=-3.0,
                   still=0.3, alive=0.2, act_rate=-0.01, torque=-0.002, fall=-10.0,
                   body_contact=-0.5),
        ),
        Skill(
            "bow", "Play bow", 6.0, "stand", act_scale=1.0, pose="bow",
            # The stretch / play bow: front legs folded, rear legs straight, nose down.
            w=dict(bow_pitch=2.0, roll_level=-3.0, feet_down=2.0, still=0.5, alive=0.2,
                   act_rate=-0.01, torque=-0.002, fall=-10.0, body_contact=-0.5),
        ),
        Skill(
            "nod", "Nod", 6.0, "stand", act_scale=1.0, clock_hz=1.0, pose="nod",
            # Pitch the body up and down once a second with all four feet planted.
            # (feet_down 1.0 in the first test let feet lift during the nod; now 2.0.)
            w=dict(nod_track=2.0, feet_down=2.0, drift=-2.0, roll_level=-3.0, alive=0.2,
                   act_rate=-0.01, torque=-0.002, fall=-10.0, body_contact=-0.5),
        ),
        Skill(
            "look", "Look around", 6.0, "stand", act_scale=1.0, clock_hz=0.5, pose="look",
            # Twist the body left and right every 2 s with all four feet planted.
            # (v14: and keep them where they were put down. v9's feet slid about 15 mm a
            # cycle, which turned the body 2.3 deg a cycle; with its heading in view the
            # policy corrected that, but the keyframe table the firmware plays cannot.)
            w=dict(look_track=2.0, feet_down=2.0, planted=1.5, drift=-2.0, tilt=-2.0, alive=0.2,
                   act_rate=-0.01, torque=-0.002, fall=-10.0, body_contact=-0.5),
        ),
        Skill(
            "pee", "Leg lift", 6.0, "stand", act_scale=1.0, pose="pee", paw=2,
            # Petoi's and DOGZILLA's "pee": stand on three legs, rear-left paw up.
            w=dict(paw_up=1.0, paw_hold=1.5, three_down=2.0, tilt=-2.0, still=0.3, alive=0.2,
                   act_rate=-0.01, torque=-0.002, fall=-10.0, body_contact=-0.5),
        ),
    ]
}
# Up to environment version 2, "walk" was a trot at walking speed. Runs made then are
# still scored, recorded and exported with this definition.
LEGACY = {
    s.name: s
    for s in [
        Skill(
            "walk", "Walk", 8.0, "stand", act_scale=0.6, cmd=(0.10, 0.22), min_speed=0.07,
            # gait/swing: a trot clock (diagonal pairs half a cycle apart, 60% stance at
            # 2 Hz — the timing of the repo's own walk gait in sim/dog.py). Without it the
            # policy hit the speed target by scrabbling on one foot at ~9 taps a second.
            w=dict(track_vx=1.5, track_vy=0.5, hold_yaw=0.5, gait=1.0, swing=0.6, tilt=-2.0,
                   height=-150.0, vz=-10.0, ang_xy=-0.02, act_rate=-0.02, torque=-0.004,
                   pose=-0.05, air=1.0, alive=0.2, fall=-5.0, body_contact=-0.5),
        ),
    ]
}
DEFAULT_SKILLS = ["walk", "trot", "back", "side", "turn", "balance", "recover", "wave", "sit", "lie",
                  "shake", "bow", "nod", "look", "pee"]

# Smoothness (environment version 2). The v7 policies snapped between joint extremes:
# their targets changed direction almost every 20 ms step (walk: targets moved 3.9 deg a
# step with a 3.9 deg second difference; recover 6.7, nod 4.5). Each skill now has a
# speed limit on its joint targets, about the MG90S's own 6-8 rad/s for moving skills,
# 3 rad/s for the looping emotes and 1.5 rad/s for getting into a pose (a 30 deg fold
# takes about 0.35 s), and pays for jitter: the squared second difference of the
# targets, summed over joints (rad^2), plus a little for target speed.
# Version 3 gaits also hold their starting heading. The speed terms use the body frame, so
# by v9 iteration 1250 walking backwards and sidestepping had learned to circle: 0.11 m/s
# backwards in the robot's own frame while turning 74 deg/s, going nowhere (the scorecard
# measures ground covered, which is how it showed).
for _k in ("walk", "trot", "back", "side"):
    SKILLS[_k].w["heading"] = 1.0
# Version 5: hold the heading closely. Up to version 4 nothing in a gait's observation
# said which way it faced (only the turn rate), so it could not undo a turn once made:
# v11 ended 17-24 deg off its heading after 8 s and 9-32 cm off its line. The heading
# error now comes from the gyro's integrated yaw (the firmware already sums it,
# firmware/sarama/sarama.ino), and a narrow 0.08 rad (4.6 deg) term pays for staying close.
for _k in ("walk", "trot", "back", "side"):
    SKILLS[_k].heading_obs = True
    SKILLS[_k].w["heading_fine"] = 1.0
# Keep the body level and steady while moving (asked for 2026-12-21). v9's walk rocked
# 6.8 deg (std of pitch and roll over time) and walking backwards 9.6 deg, with 3-7 mm
# of bobbing; its trot rocked 0.9 deg. The gaits now earn up to 1.5 for a level body,
# and pitch/roll rates and vertical speed cost about 25 times more than before.
for _k in ("walk", "trot", "back", "side", "turn"):
    SKILLS[_k].w.update(level=1.5, ang_xy=-0.5, vz=-50.0)
# Sidestepping moves the feet with the roll joints, which tips the body a little.
SKILLS["side"].w.update(level=0.5, ang_xy=-0.2)

SMOOTH = dict(  # skill: (slew rad/s, jitter weight, rate weight)
    # Balance pays more for target speed: with -0.2 the first v8 policy stepped about
    # constantly (targets moving 3.6 deg a step, against 0.6 in v7); a dog stands still
    # and steps only when shoved.
    walk=(6.0, -8.0, -0.2), turn=(6.0, -8.0, -0.2), balance=(6.0, -5.0, -5.0),
    trot=(6.0, -8.0, -0.2), back=(6.0, -8.0, -0.2), side=(6.0, -8.0, -0.2),
    recover=(6.0, -3.0, -0.1),
    wave=(3.0, -10.0, -0.5), nod=(3.0, -10.0, -0.5), look=(3.0, -10.0, -0.5),
    sit=(1.5, -10.0, -1.0), lie=(1.5, -10.0, -1.0), shake=(1.5, -10.0, -1.0),
    bow=(1.5, -10.0, -1.0), pee=(1.5, -10.0, -1.0),
)
for _k, (_slew, _jit, _rate) in SMOOTH.items():
    for _table in (SKILLS, LEGACY):
        if _k in _table:
            _table[_k].slew = _slew
            _table[_k].w.update(jitter=_jit, rate=_rate)
for _k in ("wave", "sit", "lie", "shake", "bow", "nod", "look", "pee"):
    SKILLS[_k].firmware_limits = True
# Walking and running move only the hips and knees, the roll servos stay at home (as
# the user asked, 2026-12-21). Sidestepping needs the roll joints (that is how a foot
# moves sideways) and turning on the spot keeps them too.
for _k in ("walk", "trot", "back"):
    SKILLS[_k].fixed_roll = True
ORDER = list(SKILLS)


def quat_to_mat(q):
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.empty((len(q), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z)
    R[:, 0, 1] = 2 * (x * y - w * z)
    R[:, 0, 2] = 2 * (x * z + w * y)
    R[:, 1, 0] = 2 * (x * y + w * z)
    R[:, 1, 1] = 1 - 2 * (x * x + z * z)
    R[:, 1, 2] = 2 * (y * z - w * x)
    R[:, 2, 0] = 2 * (x * z - w * y)
    R[:, 2, 1] = 2 * (y * z + w * x)
    R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def quat_mul(a, b):
    w1, x1, y1, z1 = a.T
    w2, x2, y2, z2 = b.T
    return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], -1)


def euler_quat(roll, pitch, yaw):
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.stack(
        [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
         cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy], -1)


class BatchEnv:
    """n robots in one MuJoCo scene; robot i practises skill skills[i]."""

    def __new__(cls, skills, seed=0, randomize=True, curriculum=True, version=ENV_VERSION):
        if cls is BatchEnv and version >= 8:  # planned motion plus correction: env8.py
            from env8 import RefEnv
            return object.__new__(RefEnv)
        return object.__new__(cls)

    def _configs(self, skills, version):
        return [LEGACY[s] if version < 3 and s in LEGACY else SKILLS[s] for s in skills]

    def _setup(self):
        pass

    def _mj_step(self):
        mj.mj_step(self.m, self.d)

    def __init__(self, skills, seed=0, randomize=True, curriculum=True, version=ENV_VERSION):
        # curriculum=False gives every episode the real task's start (used for scoring
        # and recording); training also mixes in easier starts where a skill has them.
        self.curriculum = curriculum
        self.n = n = len(skills)
        self.rng = np.random.default_rng(seed)
        self.randomize = randomize
        xml, _ = build_xml(n, spacing=1.0)
        self.m = m = mj.MjModel.from_xml_string(xml)
        self.d = d = mj.MjData(m)
        self.qpos = d.qpos.reshape(n, NQ)
        self.qvel = d.qvel.reshape(n, NV)
        self.ctrl = d.ctrl.reshape(n, 12)
        self.warm = d.qacc_warmstart.reshape(n, NV)
        self.cfg = self._configs(skills, version)
        self.groups = {}
        for i, s in enumerate(skills):
            self.groups.setdefault(s, []).append(i)
        self.groups = {k: np.array(v) for k, v in self.groups.items()}
        base_ids = [mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, f"base_{i}") for i in range(n)]
        self.origin = m.body_pos[base_ids].copy()
        self.origin[:, 2] = 0
        self.toe = np.array([[mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, f"{l}toe_{i}")
                              for l in ("FL", "FR", "RL", "RR")] for i in range(n)])
        geom_robot = np.full(m.ngeom, -1)
        root = m.body_rootid[m.geom_bodyid]
        for i, b in enumerate(base_ids):
            geom_robot[root == b] = i
        self.geom_robot = geom_robot
        self.robot_geoms = np.where(geom_robot >= 0)[0]
        # Which robot geoms are feet, and which belong to the torso itself.
        self.is_toe = np.zeros(m.ngeom, bool)
        self.is_toe[self.toe.ravel()] = True
        self.is_base = np.isin(m.geom_bodyid, base_ids)
        jid = np.array([[mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, f"{j}_{i}") for j in JOINTS]
                        for i in range(n)])
        self.lo = np.tile(JNT_LO, (n, 1))
        self.hi = np.tile(JNT_HI, (n, 1))
        self.scale = np.tile(ACT_SCALE, (n, 1)) * np.array([c.act_scale for c in self.cfg])[:, None]
        # Stronger (sim-only) servos get proportionally stiffer PD gains as well.
        self.tscale = np.array([c.torque_scale if version >= 1 else 1.0 for c in self.cfg])[:, None]
        for i, c in enumerate(self.cfg):
            if c.unlocked:
                self.lo[i], self.hi[i] = UNLOCKED_LO, UNLOCKED_HI
                m.jnt_range[jid[i]] = np.stack([UNLOCKED_LO, UNLOCKED_HI], -1)
                self.scale[i] = np.tile([1.0, 2.0, 1.2], 4)
        self.version = version
        self.bow_pitch = BOW_PITCH if version < 2 else BOW_PITCH_V2
        self.bow_min = np.radians(-11) if version < 2 else BOW_MIN_V2
        slew = np.array([c.slew if version >= 2 and c.slew > 0 else np.inf for c in self.cfg])
        self.slew_step = (slew * DT)[:, None]  # rad per control step
        if version >= 2:
            for i, c in enumerate(self.cfg):
                if c.firmware_limits:
                    self.lo[i] = np.maximum(self.lo[i], SOFT_LO)
                    self.hi[i] = np.minimum(self.hi[i], SOFT_HI)
                if version >= 4 and c.fixed_roll:
                    # Clipping the roll targets to [home, home] pins them there; the policy's
                    # roll outputs have no effect.
                    self.lo[i, 0::3] = self.hi[i, 0::3] = HOME[0::3]
        # Fixed per-robot payload variation (the repo's ±15–20% mass spread).
        if randomize:
            k = self.rng.uniform(0.9, 1.15, n)
            m.body_mass[base_ids] *= k
            m.body_inertia[base_ids] *= k[:, None]
            if R.arm:  # every servo has its own motor and gears
                dof = np.arange(n * NV).reshape(n, NV)[:, 6:].ravel()
                m.dof_armature[dof] = self.rng.uniform(*R.arm_rng, len(dof))
                m.dof_frictionloss[dof] = self.rng.uniform(*R.fric_rng, len(dof))
        mj.mj_setConst(m, d)
        self.episode_steps = np.array([round(c.episode_s / DT) for c in self.cfg])
        self.term_on_fall = np.array([c.terminate_on_fall for c in self.cfg])
        # Per-skill reward weight matrix: one row per robot, one column per term.
        self.terms = sorted({t for c in self.cfg for t in c.w})
        self.W = np.array([[c.w.get(t, 0.0) for t in self.terms] for c in self.cfg])
        self.push_cfg = [c.push for c in self.cfg]
        self.has_push = np.array([c.push is not None for c in self.cfg])
        cmd_lo = np.array([c.cmd[0] if c.cmd else 0 for c in self.cfg])
        cmd_hi = np.array([c.cmd[1] if c.cmd else 0 for c in self.cfg])
        self.cmd_range = (cmd_lo, cmd_hi)
        self.turn_like = np.array([c.name == "turn" for c in self.cfg])
        self.heading_obs = np.array([version >= 5 and c.heading_obs for c in self.cfg])
        self.look_heading = np.array([c.pose == "look" and version != 6 for c in self.cfg])
        self.cmd_sign = np.array([c.cmd_sign for c in self.cfg])
        self.gait_off = np.array([c.gait_off for c in self.cfg], float)
        self.duty = np.array([c.duty for c in self.cfg])
        self.drop = np.array([c.reset == "drop" for c in self.cfg])
        self.roll_mix = np.array([c.reset == "roll_mix" for c in self.cfg])
        self.clock_hz = np.array([c.clock_hz for c in self.cfg])
        self.pose_kind = np.array([c.pose for c in self.cfg])
        self.hold_steps = np.array([round(HOLD_S / DT) if c.pose else 0 for c in self.cfg])
        self.paw_idx = np.array([max(c.paw, 0) for c in self.cfg])
        self.not_paw = np.ones((n, 4), bool)
        self.not_paw[np.arange(n), self.paw_idx] = False  # the three supporting feet
        # Episode state.
        z = np.zeros
        self.t = z(n, int)
        self.last_a = z((n, 12))
        self.target = np.tile(HOME, (n, 1))
        self.tg_prev = self.target.copy()  # targets one and two steps back (smoothness)
        self.tg_prev2 = self.target.copy()
        self.phase = z(n)
        self.cmd = z(n)
        self.air = z((n, 4))
        self.roll_cum = z(n)
        self.rolled = z(n, bool)
        self.next_push = z(n)
        self.tau = np.full((n, 12), TAU_NOM) * self.tscale
        self.speed = np.full((n, 12), SPEED_NOM)
        self.bias = z((n, 12))
        self.ep_ret = z(n)
        self.ep_x = z(n)
        self.ep_yaw = z(n)
        self.ep_y = z(n)
        self.ep_clear = z(n)
        self.ep_flight = z(n)
        self.ep_fell = z(n, bool)
        self.flight_run = z(n)
        self.ep_best_flight = z(n)
        self.ep_rise = z(n)
        self.phi_prev = np.full(n, np.nan)  # shaping potential; NaN right after a reset
        self.z_takeoff = z(n)
        self.flight_peak = z(n)
        self.finish_start = z(n, bool)
        self.ep_hop = z(n)
        # Posture skills: steps held, summed metric and paw height range in the final window.
        self.ep_hold = z(n)
        self.ep_metric = z(n)
        self.ep_pmin = np.full(n, np.inf)
        self.ep_pmax = z(n)
        self.yaw0 = z(n)  # heading to hold (gaits) or swing about (look around)
        self.anchor = np.full((n, 4, 2), np.nan)  # where each foot first touched the floor
        self.lying = lying_library() if self.drop.any() else None
        self._setup()
        self.reset(np.arange(n))
        mj.mj_forward(m, d)

    # ---------------------------------------------------------------- resets
    def reset(self, idx):
        if len(idx) == 0:
            return
        r, k = self.rng, len(idx)
        q, v = self.qpos, self.qvel
        v[idx] = 0
        self.warm[idx] = 0
        drop = self.drop[idx]
        yaw = r.uniform(-0.15, 0.15, k)
        # Drops stay within tilts this robot can physically land from; a robot that
        # lands on its back cannot get up with the real 0..57 deg hip range.
        roll = np.where(drop, r.uniform(-0.5, 0.5, k), 0)
        pitch = np.where(drop, r.uniform(-0.4, 0.4, k), 0)
        # Roll-over curriculum: a third start standing, the rest already part-way
        # through a roll (on the side or the back) so the hard second half gets practice.
        rm = self.roll_mix[idx]
        u = r.random(k)
        sgn = r.choice([-1.0, 1.0], k)
        # Reverse curriculum. v5 learned the flip but stalled at ~320 deg, propped on its
        # side with the legs at their limits. 40% of training episodes now start in that
        # last stretch (250-330 deg round, random limbs) so the finish gets practice.
        # Starts on the side or the back with no turn credited were tried in v3/v4 and
        # taught lying still instead; these starts are credited with the turn so far.
        fin = rm & (u < 0.4) & self.curriculum
        part = np.where(fin, sgn * r.uniform(np.radians(250), np.radians(330), k), 0.0)
        roll = np.where(rm, part, roll)
        q[idx, 0:2] = self.origin[idx, :2]
        q[idx, 2] = np.where(drop, r.uniform(0.16, 0.30, k) * R.k, STAND_Z + 0.002)
        q[idx, 2] = np.where(fin, 0.15, q[idx, 2])
        q[idx, 3:7] = euler_quat(roll, pitch, yaw)
        self.yaw0[idx] = yaw
        if self.curriculum and self.heading_obs[idx].any():
            # The heading to hold is yaw0. Half the gait episodes start up to 20 deg off it,
            # so turning back onto it gets practice. (Scoring starts on it.)
            off = np.where(r.random(k) < 0.5, r.uniform(-0.35, 0.35, k), 0.0)
            self.yaw0[idx] += np.where(self.heading_obs[idx], off, 0.0)
        joints = HOME + r.uniform(-0.05, 0.05, (k, 12))
        # Drops start from a random limb configuration, like a real tumble.
        rand_j = r.uniform(self.lo[idx], self.hi[idx])
        joints = np.where((drop | fin)[:, None], rand_j, joints)
        q[idx, 7:] = np.clip(joints, self.lo[idx], self.hi[idx])
        v[idx, 3:6] = np.where(drop[:, None], r.normal(0, 0.5, (k, 3)), 0)
        if self.lying is not None:
            lie = drop & (r.random(k) < 0.6)
            if lie.any():
                li = idx[lie]
                pick = self.lying[r.integers(0, len(self.lying), len(li))]
                q[li, 2:] = pick[:, 2:]
                # Spin the whole lying pose about vertical so robots don't all face +X.
                th = r.uniform(-np.pi, np.pi, len(li))
                qz = np.stack([np.cos(th / 2), 0 * th, 0 * th, np.sin(th / 2)], -1)
                q[li, 3:7] = quat_mul(qz, pick[:, 3:7])
                v[li] = 0
        self.target[idx] = q[idx, 7:]
        self.tg_prev[idx] = q[idx, 7:]
        self.tg_prev2[idx] = q[idx, 7:]
        self.last_a[idx] = 0
        self.t[idx] = 0
        self.phase[idx] = r.uniform(0, 2 * np.pi, k)
        lo, hi = self.cmd_range
        c = r.uniform(lo[idx], hi[idx])
        sign = np.where(self.cmd_sign[idx], r.choice([-1.0, 1.0], k), 1.0)
        self.cmd[idx] = c * sign
        self.air[idx] = 0
        self.roll_cum[idx] = part
        self.finish_start[idx] = fin
        self.rolled[idx] = False
        self.phi_prev[idx] = np.nan
        self.anchor[idx] = np.nan
        self.next_push[idx] = r.uniform(0.8, 1.6, k)
        if self.randomize:
            # Same ranges as sim/dog.py rollout(seed>=0): servo strength, speed,
            # zero offset and foot friction vary per episode.
            self.tau[idx] = r.uniform(0.115, 0.165, (k, 12)) * self.tscale[idx]
            self.speed[idx] = r.uniform(6.2, 9.8, (k, 12))
            self.bias[idx] = r.uniform(-0.02, 0.02, (k, 12))
            gi = self.robot_geoms[np.isin(self.geom_robot[self.robot_geoms], idx)]
            fr = r.uniform(0.5, 1.1, self.n)
            self.m.geom_friction[gi, 0] = fr[self.geom_robot[gi]]
        for a in ("ep_ret", "ep_x", "ep_y", "ep_yaw", "ep_clear", "ep_flight", "flight_run",
                  "ep_best_flight", "ep_rise", "z_takeoff", "ep_hop", "flight_peak",
                  "ep_hold", "ep_metric", "ep_pmax"):
            getattr(self, a)[idx] = 0
        self.ep_pmin[idx] = np.inf
        self.ep_fell[idx] = False

    # ------------------------------------------------------------ state view
    def _state(self):
        q, v = self.qpos, self.qvel
        R = quat_to_mat(q[:, 3:7])
        s = dict(R=R)
        s["g"] = -R[:, 2, :]  # gravity direction in the body frame
        s["vb"] = np.einsum("nji,nj->ni", R, v[:, 0:3])  # body-frame linear velocity
        s["wb"] = v[:, 3:6]  # free-joint angular velocity is already body-frame
        s["z"] = q[:, 2]
        s["up"] = R[:, 2, 2]  # 1 upright, -1 on its back
        s["nose_up"] = np.arcsin(np.clip(R[:, 2, 0], -1, 1))  # pitch, positive nose up
        # Heading change since the episode started, wrapped to +-pi.
        s["yaw_rel"] = (np.arctan2(R[:, 1, 0], R[:, 0, 0]) - self.yaw0 + np.pi) % (2 * np.pi) - np.pi
        s["j"] = q[:, 7:]
        s["jd"] = v[:, 6:]
        toe_z = self.d.geom_xpos[self.toe][:, :, 2] - TOE_R
        s["toe_z"] = toe_z
        s["contact"] = toe_z < CONTACT_EPS
        # Real floor contacts from MuJoCo, per robot. "Airborne" means no geom of
        # the robot touches the floor at all — knees and belly included.
        n, nc = self.n, self.d.ncon
        if nc:
            g = self.d.contact.geom[:nc]
            rg = np.where(self.geom_robot[g[:, 0]] >= 0, g[:, 0], g[:, 1])
            rid = self.geom_robot[rg]
            s["touching"] = np.bincount(rid, minlength=n) > 0
            s["nontoe"] = np.bincount(rid[~self.is_toe[rg]], minlength=n)
            s["base_hit"] = np.bincount(rid[self.is_base[rg]], minlength=n) > 0
        else:
            s["touching"] = np.zeros(n, bool)
            s["nontoe"] = np.zeros(n, int)
            s["base_hit"] = np.zeros(n, bool)
        return s

    def obs(self, s=None):
        s = s or self._state()
        aux = np.zeros((self.n, 6))
        aux[:, 0] = np.sin(self.phase)
        aux[:, 1] = np.cos(self.phase)
        aux[:, 2] = np.where(self.turn_like, 0, self.cmd * 5)
        aux[:, 3] = np.where(self.turn_like, self.cmd, 0)
        # The version 5 gaits (and look around up to version 5) see their heading, which
        # nothing else in the observation gives (HEADING_COL). From version 6 look around
        # (only) sees 0 there.
        aux[:, 4] = np.where(self.look_heading | self.heading_obs, s["yaw_rel"],
                             np.where(self.pose_kind == "look", 0.0, self.roll_cum / (2 * np.pi)))
        aux[:, 5] = self.rolled
        o = np.concatenate(
            [s["g"], s["wb"] * 0.25, s["vb"] * 2, (s["z"] - STAND_Z)[:, None] * 10,
             s["j"] - HOME, s["jd"] * 0.05, self.last_a, aux], 1)
        return o.astype(np.float32)

    # --------------------------------------------------------------- rewards
    def _terms(self, s, a, fell, ev):
        g, vb, wb, z = s["g"], s["vb"], s["wb"], s["z"]
        tilt = g[:, 0] ** 2 + g[:, 1] ** 2
        up = s["up"]
        upright01 = (up + 1) / 2
        high = np.clip((z - 0.03) / (STAND_Z - 0.03), 0, 1) * (up > 0.75)
        posed = np.exp(-np.sum((s["j"] - HOME) ** 2, 1) / 0.3) * (up > 0.85) * (z > 0.09)
        lifted = ~s["touching"]
        min_clear = np.clip(s["toe_z"].min(1), 0, 0.06)
        torque = np.sum((self.ctrl / self.tau) ** 2, 1)
        act_rate = np.sum((a - self.last_a) ** 2, 1)
        dpose = np.sum((s["j"] - HOME) ** 2, 1)
        # Roll progress is a telescoping difference of how far round the robot has
        # turned (capped at one full turn), so rocking back and forth nets zero.
        before = np.minimum(np.abs(self.roll_cum), 2 * np.pi) / (2 * np.pi)
        self.roll_cum += wb[:, 0] * DT
        after = np.minimum(np.abs(self.roll_cum), 2 * np.pi) / (2 * np.pi)
        newly = (~self.rolled) & (after >= 1)
        self.rolled |= newly
        # Trot clock: FL+RR share a phase, FR+RL run half a cycle later; each foot
        # should be on the floor for the first 60% of its cycle (as in sim/dog.py).
        cyc = (self.phase[:, None] / (2 * np.pi) + self.gait_off) % 1.0
        stance = cyc < self.duty[:, None]
        # Potential-based shaping for getting up: reward the change in
        # uprightness + height, which cannot change the best policy, only speed it.
        phi = upright01 + high
        rise = np.where(np.isnan(self.phi_prev), 0, phi - self.phi_prev)
        self.phi_prev = phi
        # Emotes. Paw height for the wave follows the clock: up and down once a cycle.
        paw = s["toe_z"][np.arange(self.n), self.paw_idx]
        paw_goal = WAVE_MID + WAVE_AMP * np.sin(self.phase)
        support = (s["contact"] & self.not_paw).sum(1) / 3
        T = dict(
            low=np.clip((STAND_Z - z) / LIE_DROP, 0, 1) * (up > 0.9),
            sit_pitch=np.exp(-(((s["nose_up"] - SIT_PITCH) / 0.12) ** 2)),
            roll_level=g[:, 1] ** 2,
            feet_down=np.mean(s["contact"], 1),
            still=np.exp(-(vb[:, 0] ** 2 + vb[:, 1] ** 2) / 0.003) * np.exp(-np.sum(wb ** 2, 1) / 0.5),
            paw_up=np.clip(paw / 0.025, 0, 1) * (up > 0.85),
            paw_wave=np.exp(-(((paw - paw_goal) / 0.008) ** 2)),
            three_down=support,
            paw_hold=np.exp(-(((paw - PAW_HOLD) / 0.01) ** 2)),
            bow_pitch=np.exp(-(((s["nose_up"] - self.bow_pitch) / 0.12) ** 2)),
            nod_track=np.exp(-(((s["nose_up"] - NOD_AMP * np.sin(self.phase)) / 0.07) ** 2)),
            look_track=np.exp(-(((s["yaw_rel"] - LOOK_AMP * np.sin(self.phase)) / 0.08) ** 2)),
            track_vx=np.exp(-((vb[:, 0] - self.cmd) ** 2) / 0.003),
            track_vy=np.exp(-(vb[:, 1] ** 2) / 0.003),
            hold_yaw=np.exp(-(wb[:, 2] ** 2) / 0.2),
            track_wz=np.exp(-((wb[:, 2] - self.cmd) ** 2) / 0.12),
            # Sidestep commands are only 0.02-0.05 m/s, so its kernel is narrower: with the
            # walk's 0.003, standing still earned two thirds of the tracking reward and
            # v11 stopped moving once the level-body reward was added.
            track_side=np.exp(-((vb[:, 1] - self.cmd) ** 2) / 0.0005),
            # Sidestep: no forward or backward speed (kernel 0.0005, as for its sideways speed;
            # with 0.003 a robot creeping 0.01 m/s still earned 88%), and stay on the line it
            # started on: forward distance from the start along the heading to hold.
            hold_vx=np.exp(-(vb[:, 0] ** 2) / 0.0005),
            # Turn in place: 1 on the start spot, 0.37 at 3 cm from it.
            on_spot=np.exp(-np.sum((self.qpos[:, 0:2] - self.origin[:, :2]) ** 2, 1) / 0.03 ** 2),
            on_line=np.exp(-(((self.qpos[:, 0] - self.origin[:, 0]) * np.cos(self.yaw0)
                              + (self.qpos[:, 1] - self.origin[:, 1]) * np.sin(self.yaw0)) / 0.03) ** 2),
            lift_high=np.sum(np.clip(s["toe_z"] - 0.015, 0, None), 1),  # m of toe height above 15 mm
            # Keep the heading the episode started with (0.25 rad scale).
            heading=np.exp(-((s["yaw_rel"] / 0.25) ** 2)),
            heading_fine=np.exp(-((s["yaw_rel"] / 0.08) ** 2)),
            # Body level: 1 when flat, 0.37 at 3 degrees of tilt.
            level=np.exp(-tilt / 0.0027),
            still_xy=np.exp(-(vb[:, 0] ** 2 + vb[:, 1] ** 2) / 0.003),
            tilt=tilt,
            height=np.minimum((z - STAND_Z + 0.008) ** 2, 0.01),
            vz=vb[:, 2] ** 2,
            ang_xy=wb[:, 0] ** 2 + wb[:, 1] ** 2,
            act_rate=act_rate,
            torque=torque,
            pose=dpose,
            air=ev["touchdown"],
            alive=np.ones(self.n),
            fall=fell.astype(float),
            flight=lifted.astype(float),
            clearance=min_clear * lifted,
            takeoff=ev["takeoff"],
            hop_land=ev["hop_land"],
            land_ok=ev["land_ok"],
            rise_progress=rise,
            gait=np.mean(s["contact"] == stance, 1),
            swing=np.sum(np.clip(s["toe_z"] / 0.02, 0, 1) * ~stance, 1) / np.maximum(np.sum(~stance, 1), 1),
            spin_after=(wb[:, 0] ** 2 + wb[:, 1] ** 2) * self.rolled,
            # Getting up counts from the moment the robot is past its back.
            rise_after=rise * (np.abs(self.roll_cum) >= 1.5 * np.pi),
            body_contact=np.minimum(s["nontoe"], 4),
            drift=vb[:, 0] ** 2 + vb[:, 1] ** 2,
            # 1 with the feet where they were put down, 0.37 at 15 mm of slide.
            planted=np.exp(-ev["slide"] / 0.015 ** 2),
            spin=wb[:, 0] ** 2 + wb[:, 1] ** 2 + wb[:, 2] ** 2,
            settle=vb[:, 0] ** 2 + vb[:, 1] ** 2,
            upright=upright01,
            stand_high=high,
            stand_pose=posed,
            roll_progress=after - before,
            roll_hold=after,
            roll_bonus=newly.astype(float),
            upright_after=upright01 * self.rolled,
        )
        # Roll-over: standing terms only count once the full turn is done, so the
        # policy cannot farm them by never leaving its feet.
        roll_gate = np.array([c.name == "roll" for c in self.cfg])
        for k in ("stand_high", "stand_pose"):
            T[k] = np.where(roll_gate, T[k] * self.rolled, T[k])
        d1 = self.target - self.tg_prev
        T["rate"] = np.sum(d1 ** 2, 1)
        T["jitter"] = np.sum((d1 - (self.tg_prev - self.tg_prev2)) ** 2, 1)
        M = np.stack([T[t] for t in self.terms], 1)
        return np.sum(M * self.W, 1)

    # ------------------------------------------------------------------ step
    def step(self, a):
        a = np.clip(a, -1.5, 1.5)
        cmd = np.clip(HOME + self.scale * a, self.lo, self.hi)
        # Version 2: the target moves toward the command at most slew_step per step
        # (version 1: slew_step is infinite, so the target is the command).
        if self.version < 2:
            target = cmd  # bit-for-bit what runs up to v7 trained with
        else:
            target = self.target + np.clip(cmd - self.target, -self.slew_step, self.slew_step)
        self.tg_prev2 = self.tg_prev
        self.tg_prev = self.target
        self.target = target
        # Pushes: an instantaneous horizontal velocity change, like a shove.
        if self.has_push.any():
            tsec = self.t * DT
            hit = self.has_push & (tsec >= self.next_push)
            if hit.any():
                idx = np.where(hit)[0]
                ang = self.rng.uniform(0, 2 * np.pi, len(idx))
                sp = np.array([self.rng.uniform(self.push_cfg[i][2], self.push_cfg[i][3]) for i in idx])
                self.qvel[idx, 0] += sp * np.cos(ang)
                self.qvel[idx, 1] += sp * np.sin(ang)
                gap = np.array([self.rng.uniform(self.push_cfg[i][0], self.push_cfg[i][1]) for i in idx])
                self.next_push[idx] = tsec[idx] + gap
        tgt = target + self.bias
        for _ in range(SUBSTEPS):
            vv = self.qvel[:, 6:]
            req = self.tscale * (KP * (tgt - self.qpos[:, 7:]) - KD * vv)
            self.ctrl[:] = np.clip(np.clip(req, self.tau * (-1 - vv / self.speed),
                                           self.tau * (1 - vv / self.speed)), -self.tau, self.tau)
            mj.mj_step(self.m, self.d)
        self.t += 1
        self.phase = (self.phase + 2 * np.pi * self.clock_hz * DT) % (2 * np.pi)
        s = self._state()
        # Feet air time (legged_gym style): reward each touchdown by how long the
        # foot was in the air, minus a target so shuffling earns nothing.
        first = s["contact"] & (self.air > 0)
        touchdown = np.sum((self.air - 0.12) * first, 1)
        moving = np.abs(self.cmd) > 0.01
        touchdown = touchdown * moving
        self.air = np.where(s["contact"], 0, self.air + DT)
        # Torso on the floor counts as a fall for the upright skills.
        fell = (s["up"] < 0.6) | (s["z"] < R.low) | s["base_hit"]
        fell_term = fell & self.term_on_fall
        # A jump only counts while the whole robot is off the floor. On touchdown the
        # policy is paid for the whole flight, minus 20 ms so foot chatter is worth 0.
        lifted = ~s["touching"]
        was_air = self.flight_run > 0
        ev = dict(
            touchdown=touchdown,
            takeoff=(lifted & ~was_air) * np.maximum(self.qvel[:, 2] - 0.15, 0),
        )
        # Height the torso gains after liftoff, only while airborne.
        self.z_takeoff = np.where(lifted & ~was_air, s["z"], self.z_takeoff)
        gain = np.where(lifted, np.clip(s["z"] - self.z_takeoff, 0, 0.08), 0)
        self.ep_hop = np.maximum(self.ep_hop, gain)
        self.flight_peak = np.where(lifted, np.maximum(self.flight_peak, gain), self.flight_peak)
        landing = (~lifted) & was_air
        ev["hop_land"] = landing * (np.maximum(self.flight_peak - 0.003, 0) / 0.01) ** 2
        ev["land_ok"] = (landing & (self.flight_peak >= 0.005) & (s["up"] > 0.8)
                         & (s["nontoe"] == 0)).astype(float)
        self.flight_peak = np.where(lifted, self.flight_peak, 0)
        self.flight_run = np.where(lifted, self.flight_run + DT, 0)
        self.ep_best_flight = np.maximum(self.ep_best_flight, self.flight_run)
        self.ep_rise = np.maximum(self.ep_rise, (s["z"] - STAND_Z) * lifted)
        # Planted feet: how far each foot is from where it first touched the floor this
        # episode, mean squared, m^2. A foot is never re-anchored: re-anchoring on landing
        # paid v14's look around for lifting its feet (four down only 65% of the time).
        toe_xy = self.d.geom_xpos[self.toe][:, :, :2]
        first = np.isnan(self.anchor) & s["contact"][..., None]
        self.anchor = np.where(first, toe_xy, self.anchor)
        ev["slide"] = np.mean(np.nan_to_num(np.sum((toe_xy - self.anchor) ** 2, 2)), 1)
        r = self._terms(s, a, fell_term, ev)
        # Version 2 observes the target actually applied (after the slew limit).
        self.last_a = a if self.version < 2 else (self.target - HOME) / self.scale
        # Posture skills are judged only over the last HOLD_S of the episode, so the
        # robot has to get into the pose and then stay there.
        win = (self.hold_steps > 0) & (self.t > self.episode_steps - self.hold_steps)
        if win.any():
            held, val = self._pose_check(s)
            self.ep_hold += win * held
            self.ep_metric += win * val
            pz = self._swing_value(s)
            self.ep_pmin = np.where(win, np.minimum(self.ep_pmin, pz), self.ep_pmin)
            self.ep_pmax = np.where(win, np.maximum(self.ep_pmax, pz), self.ep_pmax)
        # Episode statistics for the dashboard.
        self.ep_ret += r
        self.ep_x = (self.qpos[:, 0] - self.origin[:, 0])
        self.ep_y = (self.qpos[:, 1] - self.origin[:, 1])
        self.ep_yaw += s["wb"][:, 2] * DT
        self.ep_clear = np.maximum(self.ep_clear, s["toe_z"].min(1) * lifted)
        self.ep_flight += lifted * DT
        self.ep_fell |= fell
        timeout = self.t >= self.episode_steps
        done = fell_term | timeout
        info = []
        if done.any():
            idx = np.where(done)[0]
            for i in idx:
                if not self.finish_start[i]:
                    info.append(self._episode_summary(i, s, fell_term[i]))
            self.reset(idx)
            s = self._state()
        return self.obs(s), r.astype(np.float32), done, timeout & ~fell_term, info

    def _swing_value(self, s):
        """The quantity whose range (max - min) over the final window shows the emote moving:
        paw height for the wave, body pitch for the nod, heading for look around."""
        k = self.pose_kind
        paw = s["toe_z"][np.arange(self.n), self.paw_idx]
        return np.select([k == "nod", k == "look"], [s["nose_up"], s["yaw_rel"]], paw)

    def _pose_check(self, s):
        """Per robot: is it in its skill's pose right now, and that pose's headline number."""
        k = self.pose_kind
        lowered = STAND_Z - s["z"]
        nose = s["nose_up"]
        paw = s["toe_z"][np.arange(self.n), self.paw_idx]
        three = (s["contact"] | ~self.not_paw).all(1)  # the three non-paw feet are down
        four = s["contact"].all(1)
        level = np.abs(s["g"][:, 1]) < 0.15  # no sideways lean
        held = np.select(
            [k == "lie", k == "sit", k == "wave", k == "shake", k == "bow", k == "nod", k == "look",
             k == "pee"],
            [(lowered >= 0.035) & (s["up"] > 0.95),
             (nose >= np.radians(15)) & four & level,
             (paw > 0.015) & three & (s["up"] > 0.9),
             (nose >= np.radians(10)) & (paw > 0.02) & three & level,
             (nose <= self.bow_min) & four & level,
             (np.abs(nose - NOD_AMP * np.sin(self.phase)) < np.radians(5)) & four,
             (np.abs(s["yaw_rel"] - LOOK_AMP * np.sin(self.phase)) < np.radians(6)) & four,
             (paw > 0.02) & three & (s["up"] > 0.9)],
            False)
        val = np.select(
            [k == "lie", k == "sit", k == "bow", np.isin(k, ["wave", "shake", "pee"])],
            [lowered * 1000, np.degrees(nose), -np.degrees(nose), paw * 1000], 0.0)
        return held, val

    def _episode_summary(self, i, s, fell):
        c = self.cfg[i]
        dur = self.t[i] * DT
        standing = bool(s["up"][i] > 0.9 and s["z"][i] > 0.095)
        hs = max(self.hold_steps[i], 1)
        hold = self.ep_hold[i] / hs  # share of the final window spent in the pose
        pose_avg = self.ep_metric[i] / hs
        swing = self.ep_pmax[i] - self.ep_pmin[i] if np.isfinite(self.ep_pmin[i]) else 0.0
        # One headline number per skill, in physical units.
        metric = {
            "walk": self.ep_x[i] / max(dur, 1e-6),  # m/s forward
            "trot": self.ep_x[i] / max(dur, 1e-6),  # m/s forward
            "back": -self.ep_x[i] / max(dur, 1e-6),  # m/s backwards
            "side": abs(self.ep_y[i]) / max(dur, 1e-6),  # m/s sideways
            "turn": abs(self.ep_yaw[i]) / max(dur, 1e-6),  # rad/s
            "jump": self.ep_hop[i] * 1000,  # mm the torso rose after liftoff
            "balance": dur,  # seconds survived
            "recover": float(standing),
            "roll": float(self.rolled[i] and standing),
            "wave": pose_avg,  # mm, mean paw height over the final window
            "sit": pose_avg,  # deg nose up
            "lie": pose_avg,  # mm the torso came down
            "shake": pose_avg,  # mm paw height
            "bow": pose_avg,  # deg nose down
            "nod": np.degrees(swing),  # deg of pitch swing
            "look": np.degrees(swing),  # deg of heading swing
            "pee": pose_avg,  # mm paw height
        }[c.name]
        success = {
            "walk": (not fell) and metric > c.min_speed,
            "trot": (not fell) and metric > c.min_speed,
            "back": (not fell) and metric > c.min_speed,
            "side": (not fell) and metric > c.min_speed,
            "turn": (not fell) and metric > 0.4,
            "jump": (not fell) and metric >= 10,
            "balance": not fell,
            "recover": standing,
            "roll": bool(self.rolled[i] and standing),
            # In the pose for 80% of the last 2 s; a wave must also move the paw 10 mm.
            "wave": (not fell) and hold >= 0.8 and swing >= 0.010,
            "sit": (not fell) and hold >= 0.8,
            "lie": (not fell) and hold >= 0.8,
            "shake": (not fell) and hold >= 0.8,
            "bow": (not fell) and hold >= 0.8,
            # Following the clock for 80% of the window, and really swinging.
            "nod": (not fell) and hold >= 0.8 and swing >= np.radians(12),
            "look": (not fell) and hold >= 0.8 and swing >= np.radians(15),
            "pee": (not fell) and hold >= 0.8,
        }[c.name]
        # swing: paw range in mm (wave), pitch/heading range in deg (nod, look).
        sw = swing * 1000 if c.pose in ("wave", "shake", "pee") else np.degrees(swing)
        extra = {"clear_mm": float(self.ep_clear[i] * 1000), "flight_ms": float(self.ep_best_flight[i] * 1000),
                 "hold": float(hold), "swing": float(sw)}
        return (c.name, float(self.ep_ret[i]), float(dur), float(metric), bool(success), extra)


CACHE = Path(__file__).resolve().parent / "cache"


def lying_library(count=384, seed=7):
    """Knocked-down poses for fall recovery, generated once and cached.

    Robots are tipped and dropped with limp servos (2% torque) so they collapse
    the way an unpowered or overpowered robot does, then settle for 1.5 s. Poses
    that end on the back are dropped: with the hardware hip range (0..57 deg) the
    legs cannot reach the floor from there, so no policy could recover them.
    """
    path = CACHE / ("lying-mg996c.npy" if R.clip else "lying-mg996.npy" if R.name == "mg996" else "lying.npy")
    if path.exists():
        return np.load(path)
    env = BatchEnv(["walk"] * count, seed=seed, randomize=False, version=7)
    env.episode_steps[:] = 10**9
    env.term_on_fall[:] = False
    r = env.rng
    q = env.qpos
    q[:, 2] = r.uniform(0.10, 0.18, count) * R.k
    q[:, 3:7] = euler_quat(r.uniform(-1.1, 1.1, count), r.uniform(-0.6, 0.6, count), 0 * q[:, 0])
    q[:, 7:] = r.uniform(env.lo, env.hi)
    env.tau[:] = TAU_NOM * 0.02
    a = (r.uniform(env.lo, env.hi) - HOME) / env.scale
    for _ in range(75):
        env.step(a)
    s = env._state()
    keep = (s["up"] > 0.35) & (np.abs(env.qvel).max(1) < 0.5) & ~((s["up"] > 0.9) & (s["z"] > 0.095 * R.k))
    out = env.qpos[keep].copy()
    out[:, :2] -= env.origin[keep, :2]
    CACHE.mkdir(exist_ok=True)
    np.save(path, out)
    return out
