# SPDX-License-Identifier: GPL-3.0-only
"""Real-dog reference values for the scorecard, with their sources.

Animals of different size move alike at equal Froude number, Fr = v^2 / (g L), with L
the leg length from the hip to the ground (Alexander & Jayes 1983, as summarised in
[D97] and used for dogs in [A23]). sarama's L is the standing hip-to-toe depth of
sim/dog.py (114.75 mm). Where no study gives a number (turning in place, push
recovery, how high a dog lifts its paw), the scorecard says so instead of inventing one.
"""

import numpy as np

from robots import MG996, R

G = 9.81
LEG = R.stand  # m, sarama's hip-to-toe depth standing (sim/dog.py D)

SOURCES = {
    "K16": "Kano et al. 2016, Kinetic and temporospatial gait parameters in a heterogeneous group of dogs, "
           "BMC Vet Res 12:2, https://pmc.ncbi.nlm.nih.gov/articles/PMC5015230/",
    "A23": "Andrada et al. 2023, Positioning of pivot points in quadrupedal locomotion: limbs global dynamics "
           "in four different dog breeds, Front Bioeng Biotechnol 11:1193177, https://pmc.ncbi.nlm.nih.gov/articles/PMC10360120/",
    "L24": "Lazard et al. 2024, ethogram in Animal Welfare 33:e46, https://pmc.ncbi.nlm.nih.gov/articles/PMC11589071/",
    "C15": "Catavitello, Ivanenko & Lacquaniti 2015, Planar covariation of hindlimb and forelimb elevation angles "
           "during terrestrial and aquatic locomotion of dogs, PLOS ONE 10:e0133936, "
           "https://journals.plos.org/plosone/article?id=10.1371/journal.pone.0133936",
    "D97": "Donelan & Kram 1997, J Exp Biol 200:3193 (dynamic similarity criteria of Alexander & Jayes 1983)",
    "PUP": "Stanford Pupper paper (arXiv 2110.00736), https://ar5iv.labs.arxiv.org/html/2110.00736, with the "
           "Pupper course's gait defaults, https://pupper-independent-study.readthedocs.io/en/latest/course-material/lab-7-spr22.html",
    "WTW": "Margolis & Agrawal 2022, Walk These Ways (Unitree Go1), CoRL, https://ar5iv.labs.arxiv.org/html/2212.03238",
    "SPOT": "Boston Dynamics, Spot specifications, https://support.bostondynamics.com/articles/Knowledge/Spot-Specifications-49916",
    "GO2": "Unitree Go2 product page, https://www.unitree.com/go2",
    "BIT": "Petoi Bittle specifications, https://www.petoi.com/pages/bittle-robot-dog-specifications",
    "B": "Bekoff's play-bow descriptions, via Scientific American, "
         "https://www.scientificamerican.com/blog/thoughtful-animal/monday-pets-are-those-dogs-playing-or-fighting/",
}

# [A23]: dogs walk at low speed and trot from Fr 0.5 up to Fr 3 (citing Jayes & Alexander
# 1978 and Bryce & Williams 2017). Their beagles (leg length about 0.34 m) walked at
# 1.0 m/s and trotted at 2.2 m/s on a treadmill.
FR_TROT = (0.5, 3.0)
BEAGLE = dict(leg=0.34, walk=1.0, trot=2.2)
# [K16], pressure walkway at 0.9-1.1 m/s: walking dogs (about 22 kg) duty factor 0.63
# fore / 0.60 hind; trotting small dogs (about 6.5 kg) 0.47 fore / 0.40 hind, stride
# 0.44 s (2.3 strides/s) and 0.45 m. Both groups carried about 60% of their weight
# on the forelimbs.
DUTY_WALK = (0.58, 0.63)  # [C15]: walking stance 58% of the cycle (retrievers); [K16]: 0.60-0.63
DUTY_TROT = (0.40, 0.47)
FRONT_LOAD = 0.60
# [L24] ethogram: sitting = front pads on the floor, front legs straight and the rump
# directly on the floor; lying ventral = belly and legs in contact with the ground.
# [B] play bow: the front end lowered onto the forelimbs while the hind legs stay
# extended, rump up.

# Other robot dogs, for a "robot dog standard". Sizes differ by 20 times, so they are
# compared in size-free terms: speed in body lengths a second and as a Froude number,
# step rate times sqrt(L/g), foot lift as a share of leg length.
BODY_LEN = 0.288 if MG996 else 0.234  # m, sarama nose to tail (models/sarama.glb)
TROT_REF = 0.203  # m/s, sarama's trot in run v9: its forward speed for the backwards/sideways ratios
ROBOTS = dict(
    # [PUP]: 2.1 kg, feet 0.14 m below the body (default_z_ref); 0.8 m/s forward and
    # backwards, 0.4 m/s sideways, 2.5 rad/s turning; default trot: swing 0.15 s, all four
    # feet down 0.05 s twice a cycle, so a 0.40 s cycle (2.5 Hz) with each foot down 62.5%.
    pupper=dict(leg=0.14, fwd=0.8, back=0.8, side=0.4, turn=2.5, step_hz=2.5, trot_duty=0.625),
    # [SPOT]: 1.6 m/s, 0.61 m default walking height, 1.1 m long.
    spot=dict(leg=0.61, fwd=1.6, length=1.1),
    # [GO2]: 0.70 m long standing; Air 2.5 m/s (Pro 3.5, Edu 3.7).
    go2=dict(fwd=2.5, length=0.70),
    # [BIT]: 0.20 m long, about two body lengths a second.
    bittle=dict(bl_per_s=2.0, length=0.20),
)
# [WTW] on a Unitree Go1: step rates 1.5-4 Hz, foot lift 0.03-0.25 m (legs 2 x 0.213 m in the
# common Go1 model), and a penalty on the second difference of actions, which is the jitter
# the scorecard measures. None of these sources reports measured body tilt or bobbing.
WTW_HZ = (1.5, 4.0)
WTW_LIFT_REL = (0.03 / 0.426, 0.25 / 0.426)
TROT_FR = ROBOTS["pupper"]["fwd"] ** 2 / (9.81 * ROBOTS["pupper"]["leg"])  # 0.47
SPOT_FR = ROBOTS["spot"]["fwd"] ** 2 / (9.81 * ROBOTS["spot"]["leg"])  # 0.43
TOP_BL = (ROBOTS["spot"]["fwd"] / ROBOTS["spot"]["length"], ROBOTS["go2"]["fwd"] / ROBOTS["go2"]["length"])


def robot_line(skill, r):
    """One 'robot dogs' comparison line for a gait row (r: evaluate.score result)."""
    pup = ROBOTS["pupper"]
    if skill in ("walk", "trot", "back", "side"):
        v = r["metric"]
        hz = r.get("steps_per_s", float("nan"))
        lift = r.get("swing_mm", float("nan")) / 1000 / LEG
        head = (f"robot dogs: top speed {TOP_BL[0]:.1f}-{TOP_BL[1]:.1f} body lengths/s (Spot, Go2), Bittle about "
                f"{ROBOTS['bittle']['bl_per_s']:.0f}; sarama {v / BODY_LEN:.2f}. ")
        if skill in ("walk", "trot"):
            return (head + f"Froude {froude(v):.3f} (Pupper's top trot {TROT_FR:.2f}, Spot {SPOT_FR:.2f}). Step rate x "
                    f"sqrt(L/g) {hz * np.sqrt(LEG / G):.2f} (Pupper {pup['step_hz'] * np.sqrt(pup['leg'] / G):.2f}; "
                    f"Go1 {WTW_HZ[0]}-{WTW_HZ[1]} Hz). Foot lift {lift:.2f} of leg length (Go1 {WTW_LIFT_REL[0]:.2f}-"
                    f"{WTW_LIFT_REL[1]:.2f}). Trot duty: Pupper {pup['trot_duty']}.")
        if skill == "back":
            return head + f"Backwards at {v / TROT_REF:.0%} of sarama's trot speed; Pupper goes backwards as fast as forwards."
        return head + (f"Sideways at {v / TROT_REF:.0%} of sarama's trot speed; Pupper sidesteps at "
                       f"{pup['side'] / pup['fwd']:.0%} of its forward speed.")
    if skill == "turn":
        return (f"robot dogs: Pupper turns up to {pup['turn']} rad/s, x sqrt(L/g) = {pup['turn'] * np.sqrt(pup['leg'] / G):.2f}; "
                f"sarama {r['metric'] * np.sqrt(LEG / G):.2f}.")
    return ""


# Points on the underside of sarama's torso box (body frame, m: half length 0.062,
# bottom face at -0.016), whose heights above the floor are compared with a dog's.
UNDERSIDE = dict(rump=(-0.062, 0, -0.016), belly=(0.0, 0, -0.016), chest=(0.062, 0, -0.016))


def froude(v, leg=LEG):
    return v * v / (G * leg)


def same_froude_speed(fr, leg):
    return float(np.sqrt(fr * G * leg))


def front_load_share():
    """Share of sarama's weight on its front feet standing still (statics of the nominal model)."""
    import sys
    from pathlib import Path
    import mujoco as mj
    here = Path(__file__).resolve().parent
    sys.path.insert(0, str(here))
    from envs import STAND_Z
    from model import HOME, build_xml
    xml, _ = build_xml(1)
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    d.qpos[2] = STAND_Z
    d.qpos[3:7] = [1, 0, 0, 0]
    d.qpos[7:] = HOME
    mj.mj_forward(m, d)
    base = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "base_0")
    toe = [mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, f"{f}toe_0") for f in ("FL", "FR", "RL", "RR")]
    x = d.geom_xpos[toe][:, 0]
    return float((d.subtree_com[base][0] - x[2:].mean()) / (x[:2].mean() - x[2:].mean()))


def footfall(lp):
    """Name the footfall pattern from Hildebrand's limb phase."""
    if not np.isfinite(lp):
        return "no regular footfall"
    if 0.1 <= lp <= 0.4:
        return "a lateral-sequence walk"
    if 0.4 < lp < 0.6:
        return "diagonal pairs together (a trot)"
    if 0.6 <= lp <= 0.9:
        return "a diagonal-sequence walk"
    return "same-side pairs together (a pace)"


def line(skill, r, front_share):
    """One 'real dog' comparison line for a scorecard row (r: evaluate.score result)."""
    lp = r.get("limb_phase", float("nan"))
    if skill == "walk" and 0.4 < lp < 0.6:  # the trot-clock walk of runs up to v8
        skill = "walk_trot"
    if skill == "walk":
        fr = froude(r["metric"])
        return (f"real dog: walks with a lateral sequence, each hind foot followed by the front foot on the same "
                f"side [C15], limb phase between 0 and 0.5 (0.25 = even four-beat); sarama: limb phase {lp:.2f}, "
                f"{footfall(lp)}. Duty factor {r.get('duty', float('nan')):.2f}: dogs walking {DUTY_WALK[0]}-"
                f"{DUTY_WALK[1]} [C15, K16]. Froude {fr:.3f}: dogs walk below {FR_TROT[0]} [A23]. Front legs carry "
                f"{front_share:.0%} of sarama's weight, {FRONT_LOAD:.0%} of a dog's [K16].")
    if skill == "trot":
        fr = froude(r["metric"])
        return (f"real dog: trots with diagonal pairs together [C15] (limb phase 0.5), each foot down "
                f"{DUTY_TROT[0]}-{DUTY_TROT[1]} of the stride with a moment of flight [K16], from Froude "
                f"{FR_TROT[0]} up [A23]; sarama: limb phase {lp:.2f}, duty {r.get('duty', float('nan')):.2f} "
                f"(it cannot leave the floor), Froude {fr:.3f} (a dog's slowest trot would be "
                f"{same_froude_speed(FR_TROT[0], LEG):.2f} m/s at sarama's size).")
    if skill == "back":
        return "real dog: no published measurements of dogs walking backwards were found."
    if skill == "side":
        return "real dog: no published measurements of dogs sidestepping were found."
    if skill == "walk_trot":
        fr = froude(r["metric"])
        gait = "walk" if fr < FR_TROT[0] else "trot"
        duty = r.get("duty", float("nan"))
        return (f"real dog: this walk (runs up to v8) moves diagonal pairs together, a trot (limb phase {lp:.2f}); "
                f"at sarama's relative speed (Froude {fr:.3f}) a dog would {gait} [A23: walk below "
                f"{FR_TROT[0]}, trot {FR_TROT[0]}-{FR_TROT[1]}]; a beagle at the same Froude goes "
                f"{same_froude_speed(fr, BEAGLE['leg']):.2f} m/s, and sarama would need "
                f"{same_froude_speed(FR_TROT[0], LEG):.2f} m/s to reach a dog's slowest trot. "
                f"Duty factor {duty:.2f}: dogs walking {DUTY_WALK[0]}-{DUTY_WALK[1]}, trotting "
                f"{DUTY_TROT[0]}-{DUTY_TROT[1]} [K16]. Front legs carry {front_share:.0%} of sarama's weight, "
                f"{FRONT_LOAD:.0%} of a dog's [K16].")
    if skill == "turn":
        return "real dog: no published measurements of dogs turning on the spot were found."
    if skill in ("balance", "recover"):
        return "real dog: no published dog numbers for this test were found."
    if skill == "sit":
        return (f"real dog: rump directly on the floor, front legs straight [L24]; sarama's rump stays "
                f"{r['rump_mm']:.0f} mm up (its rear legs cannot fold further).")
    if skill == "lie":
        return (f"real dog: belly and legs on the floor [L24]; sarama's belly stays {r['belly_mm']:.0f} mm up.")
    if skill == "bow":
        return (f"real dog: front end down on the forelimbs, hind legs straight, rump high [B]; sarama's chest is "
                f"{r['chest_mm']:.0f} mm and rump {r['rump_mm']:.0f} mm off the floor.")
    if skill in ("wave", "shake"):
        return "real dog: lifts one forepaw (no published paw heights were found)."
    if skill == "pee":
        return "real dog: lifts one hind leg (no published heights were found)."
    if skill in ("nod", "look"):
        return "real dog: moves its head and neck; sarama has neither, so the whole body pitches or twists."
    return ""
