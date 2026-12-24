# SPDX-License-Identifier: GPL-3.0-only
"""README images from the released meshes: exploded view, wiring view and one walk loop."""

import json, sys
import drawing, fitz
from drawing import *
from render import basis
from PIL import ImageDraw

sys.path.extend(["cad", "sim"])
from dog import rollout
from pose import legs, tags, transforms

group_of = json.load(open("cad/groups.json"))
X, Y, Z = np.eye(3)
THIN = (0.4, 0.24, 0.14)  # outline, part and crease weights in points

# Exploded view ------------------------------------------------------------------------------
# The canvas is 400 × 280 points, so callouts stay readable at README width.
drawing.W, drawing.H = 400, 280
c = drawing.c = canvas.Canvas("build/exploded.pdf", pagesize=(400, 280))
S = group("Keel", col="#8FA6B5") | group("Battery", 44 * Z, pack) | group("Hood", 176 * Z, new)
S |= group("UBEC", 62 * Z, chip) | group([n for n in G if n.startswith("BoardA_")], 88 * X)
S |= group([n for n in G if n.startswith(("Main_", "tail_"))], 112 * Z)
S |= group("FrontShell", 42 * X, new) | group("FrontInsert", 122 * X, mot)
S |= group([n for n in G if n.startswith("Nose_")], 146 * X)
S |= group("RearShell", -42 * X, new) | group("RearInsert", -70 * X, mot)
S |= group("FrontBlade", (0, 40, 6), new) | group("RearBlade", (0, -46, -3), new)
shades = dict(Carrier=new, Thigh=new, Cowl=new, Shin=new, Sole=rubber, Servo=mot, Horn=arm, Hub=hub)
# Travel of each front-right part from its fitted place.
stage = dict(
    FRAServo=(40, -30, -56),
    FRAHorn=(62, -30, -56),
    FRCarrier=(82, -30, -58),
    FRHServo=(82, -76, -62),
    FRHHorn=(82, -104, -62),
    FRThigh=(82, -130, -64),
    FRCowl=(82, -170, -44),
    FRKServo=(82, -156, -70),
    FRKHorn=(82, -186, -70),
    FRShin=(82, -212, -72),
    FRSole=(82, -212, -90),
)
for n, g in group_of.items():
    if n[:2] not in legs:
        continue
    kind = re.sub(r"^..[AHK]?|-?1$", "", n)
    col = shades.get(kind, bolt)
    if n[:2] == "FR":
        if n in stage:
            S |= group(n, stage[n], col)
    else:
        side = 1 if n[1] == "L" else -1
        end = 1 if n[0] == "F" else -1
        S |= group(n, (end * 34, side * 34, -26), col)
labels = {
    "Hood": "08 Hood",
    "Main_FR4": "Main PCB",
    "Main_S3CAM": "Control board B",
    "UBEC": "6 V servo converter",
    "BoardA_PCB": "Camera board A",
    "RearInsert": "12 Tail",
    "Battery": "3S battery pack",
    "Keel": "01 Keel",
    "FrontShell": "10 End shells ×2",
    "RearBlade": "09 Side blades ×2",
    "FrontInsert": "11 Sensor mount",
    "Nose_FR4": "Nose PCB + ToF",
    "FRAServo": "A roll servo ×4",
    "FRHServo": "H hip servo ×4",
    "FRCarrier": "04 Carrier",
    "FRThigh": "05 Thigh ×4",
    "FRCowl": "06 Cowl ×4",
    "FRKServo": "K knee servo ×4",
    "FRShin": "07R Shin + tread",
}
left = ("12 Tail", "6 V servo converter", "3S battery pack", "01 Keel", "09 Side blades ×2", "K knee servo ×4")
left += ("07R Shin + tread", "06 Cowl ×4", "05 Thigh ×4")
render(S, 8, 8, 384, 264, (0.62, -1, 0.5), labels, pad=62, pixels=5, left=left, line=THIN)
c.save()


def export(name):
    page = fitz.open("build/" + name + ".pdf")[0]
    pix = page.get_pixmap(matrix=fitz.Matrix(10, 10))
    img = Image.frombytes("RGB", (pix.width, pix.height), pix.samples)
    img.quantize(256, dither=Image.Dither.NONE).save("docs/sarama-" + name + ".png", optimize=True)


export("exploded")

# Wiring view --------------------------------------------------------------------------------
# Fitted places. Board B is lifted off its sockets and part 11 moved forward to show the IMU,
# board A and the two front leads.
c = drawing.c = canvas.Canvas("build/wiring.pdf", pagesize=(400, 280))
S = group("Keel Battery UBEC", col=GHOST) | group(deck + screws) | group(DEV, 46 * Z)
S |= group(imu, col="#2F7FD1") | group(CAM) | group(LEADS)
S |= group("FrontInsert", 40 * X, mot) | group(N, 62 * X)
labels = {
    "Main_S3CAM": "Control board B",
    "Main_GY521": "GY-521 IMU on J3",
    "Main_FR4": "Main PCB",
    "Main_J2": "J2 nose, 4-way",
    "Main_J5": "J5 camera, 5-way",
    "BoardA_PCB": "Camera board A",
    "lead_nose": "Nose lead",
    "FrontInsert": "11 Sensor mount",
    "Nose_FR4": "Nose PCB + ToF",
}
left = ("Control board B", "GY-521 IMU on J3", "Main PCB")
render(S, 8, 8, 384, 264, (0.75, -1, 0.95), labels, pad=70, pixels=5, left=left, line=THIN)
c.save()
export("wiring")

# Walk loop ----------------------------------------------------------------------------------
# Same rollout and joint transforms as the viewer replay, tracked in the ground plane.
WIDE, TALL, PERIOD = 960, 600, 26
EYE = (0.62, -1, 0.5)
trace = []
rollout(np.load("sim/policy.npy"), trace=trace, mode="walk")
trace = np.array(trace)
state = np.column_stack([trace[:, 3], trace[:, 4:8], trace[:, 8:20]])
# Start where the pose one gait period later matches best.
begin = min(
    range(40, 150 - PERIOD), key=lambda i: np.abs(state[i + PERIOD] - state[i]).max()
)
travel = (trace[begin + PERIOD, 1] - trace[begin, 1]) * 1000
grid = travel / round(travel / 20)
# One fixed camera for the whole loop, with room for the stride.
corner = np.array([[a, b, h] for a in (-140, 140) for b in (-98, 98) for h in (0, 212)])
corner = corner @ basis(EYE)
fit = corner.min(0), corner.max(0)
sun = np.array([0.35, -0.3, 1.0])
frames = []
for k in range(begin, begin + PERIOD):
    row = trace[k]
    mat = tr.transformations.quaternion_matrix(row[4:8])
    mat[:3, 3] = np.array([0, 0, row[3]]) * 1000
    pose = [mat] + [mat @ t for i in range(4) for t in transforms(i, row[8 + 3 * i : 11 + 3 * i])]
    S = {n: (pose[tags.index(g)], None) for n, g in group_of.items() if n in G}
    img, ids, project, _ = view(S, WIDE, TALL, EYE, 1, fit=fit, line=(1.1, 0.7, 0.45))
    # Moving floor. Its pitch divides the travel per cycle, so the loop closes.
    floor = Image.new("RGB", (WIDE * 2, TALL * 2), "#FFFFFF")
    pen = ImageDraw.Draw(floor)
    shift = (row[1] - trace[begin, 1]) * 1000 % grid
    for i in range(-40, 41):
        for a, b in (
            ((i * grid - shift, -800, 0), (i * grid - shift, 800, 0)),
            ((-800, i * grid, 0), (800, i * grid, 0)),
        ):
            pen.line([tuple(2 * project(q)) for q in (a, b)], "#DCDCDC", 2)
    flat = np.eye(4)
    flat[:3, 2] = -sun / sun[2] + Z
    flat[2] = [0, 0, 0.0001, 0]
    shadow = view(
        {n: (flat @ m, col) for n, (m, col) in S.items()}, WIDE, TALL, EYE, 1, fit=fit
    )[1]
    floor = np.asarray(floor, float)
    floor[shadow > 0] *= 0.86
    half = lambda a: a.reshape(TALL, 2, WIDE, 2, -1).mean((1, 3))
    cover = half((ids > 0).astype(float))
    out = img * (half(floor) * (1 - cover) + 255 * cover) / 255
    frames.append(Image.fromarray(out.round().astype(np.uint8)))
strip = Image.new("RGB", (WIDE, TALL * 3))
for i in range(3):
    strip.paste(frames[i * PERIOD // 3], (0, i * TALL))
colours = strip.quantize(128, dither=Image.Dither.NONE)
frames = [f.quantize(palette=colours, dither=Image.Dither.NONE) for f in frames]
frames[0].save(
    "docs/sarama-walk.gif",
    save_all=True,
    append_images=frames[1:],
    duration=20,
    loop=0,
    optimize=True,
)
print(f"walk loop {PERIOD} frames, {travel:.1f} mm, floor pitch {grid:.1f} mm, from {begin / 50:.2f} s")
