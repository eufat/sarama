# SPDX-License-Identifier: GPL-3.0-only
"""Sixteen A4 sheets. Panels are numbered per page, so {12.3} means page 12, panel 3."""

from pathlib import Path
import drawing
from drawing import *

# Exploded travel. MG996R cases are 1.5 times as deep as the parts the views were laid out for.
X, Y = 1.45 * X, 1.45 * Y

FULL = R - L
HALF = (FULL - 6) / 2
RIGHT = L + HALF + 6
fields = []


def field(x, y, w, h, key, label, check=False):
    """forms.py turns these records into live PDF widgets."""
    fields.append(dict(page=drawing.pg, rect=[x, y, x + w, y + h], key=key, label=label, check=check))


TOC = [
    "Parts map",
    "Gather parts and tools",
    "Print the parts",
    "Order and check the boards",
    "Build the Main PCB",
    "Build the Nose PCB, fit headers",
    "Wire power, test the rails",
    "Flash both boards, label leads",
    "Centre servos, sort screws",
    "Drill for horns, fit roll servos",
    "Build shoulder and thigh",
    "Fit the shin, set the leg angle",
    "Fit pack, converter, Main, IMU",
    "Fit the ends, calibrate 12 joints",
    "First stand, first walk, covers",
    "Learn, commands, faults",
]

# 1 ------------------------------------------------------------------------------------------
start(1, "sarama  /  assembly manual", "PARTS MAP")
robot = group([k for k in G if not k.startswith(("00_", "plate"))])
frame(L, T, 332, 216, ink, 1)
render(
    robot,
    L + 8,
    T + 8,
    316,
    200,
    (0.69, -1, 0.44),
    {
        "BoardA_Lens": "Camera",
        "Hood": "08",
        "FRThigh": "FR thigh",
        "RRShin": "RR shin",
        "RearBlade": "09",
        "FRCowl": "06",
    },
    pad=34,
)
frame(L + 338, T, FULL - 338, 216, ink, 1)
for i, t in enumerate(TOC):
    y = T + 5 + i * 13
    if i % 2 == 0:
        box(L + 341, y, FULL - 344, 12.6, light)
    box(L + 344, y + 1.3, 15, 10, ink, 1)
    mid(L + 351.5, y + 9.2, f"{i + 1:02}", 8, white)
    txt(L + 365, y + 9.2, t, 8.2, "B")
    goto(L + 341, y, FULL - 344, 12.6, i + 1)
P = Panel(L, T + 222, FULL, 246, 1, "Body", "LEFT AND RIGHT FOLLOW THE ROBOT FACING FORWARD")
base = (
    group("Keel", col="#8FA6B5")
    | group("Hood", 118 * Z, new)
    | group(M, 74 * Z)
    | group("Battery", 38 * Z, pack)
    | group("UBEC", 46 * Z, chip)
    | group("FrontShell", 22 * X, new)
    | group(CAM, 54 * X)
    | group("FrontInsert", 72 * X, mot)
    | group(N, 90 * X)
    | group("RearShell", -22 * X, new)
    | group("RearInsert", -45 * X, mot)
    | group("FrontBlade", (0, 39, 9), new)
    | group("RearBlade", (0, -48, -5), new)
)
render(
    base,
    P.l,
    P.top + 22,
    P.w - 14,
    190,
    (0.45, -1, 0.59),
    {
        "Keel": "01 keel",
        "Hood": "08 hood",
        "Main_FR4": "Main PCB",
        "RearBlade": "09 blade ×2",
        "FrontShell": "10 end ×2",
        "FrontInsert": "11 front",
        "RearInsert": "12 tail",
        "Nose_FR4": "Nose PCB, ToF",
        "Battery": "3S pack",
        "UBEC": "6 V converter",
        "Main_WROOM": "Board B",
        "BoardA_PCB": "Camera board A",
    },
    pad=64,
)
P.at(P.top + 224).say(
    "Main bolts onto four keel posts. Control board B sits on it, over the IMU and the PCA9685 servo driver. "
    "Camera board A stands in the front shell. The converter feeds one 6 V input per leg."
)
P = Panel(L, T + 474, FULL, 190, 2, "One leg in assembly order", "FR = FRONT RIGHT")
chain = (
    motor("A", -X * 34)
    | group("FRAHorn", -X * 14, arm)
    | group("FRCarrier", col=new)
    | motor("H", Y * 34)
    | group("FRHHorn", Y * 62, arm)
    | group("FRThigh", Y * 84, new)
    | motor("K", Y * 116)
    | group("FRKHorn", Y * 142, arm)
    | group("FRShin", Y * 164, new)
    | group("FRCowl", Y * 112 + Z * 34, new)
    | group("FRSole", Y * 164 - Z * 15, rubber)
)
render(
    chain,
    P.l,
    P.top + 22,
    P.w - 172,
    162,
    (1, -0.42, 0.24),
    {
        "FRAServo": "A roll",
        "FRHServo": "H hip",
        "FRKServo": "K knee",
        "FRThigh": "05 thigh",
        "FRCarrier": "04 carrier",
        "FRCowl": "06 cowl",
        "FRShin": "07R shin",
        "FRSole": "Tread",
    },
    pad=58,
)
P.at(P.top + 34).table(
    [0, 0.36, 0.68],
    [
        ["CORNER", "CARRIER", "SHIN"],
        ["FL", "03", "07L"],
        ["FR", "04", "07R"],
        ["RL", "04", "07L"],
        ["RR", "03", "07R"],
    ],
    P.r - 142,
    142,
    15,
    8.2,
)
P.say("Only the carrier hand, shin hand and lead key change between corners.", P.r - 142, 142)
y = T + 670
frame(L, y, FULL, B - y, ink, 1)
for i, col in enumerate((new, GHOST)):
    render(group("FRCarrier", col=col), L + 8, y + 5 + 19 * i, 22, 18, (0.55, -1, 0.4), pad=0)
txt(L + 36, y + 18, "Colour: fit now", 8, "B")
txt(L + 36, y + 36, "Grey: already fitted", 8, "B")
arrow((L + 128, y + 15), (L + 156, y + 15))
txt(L + 162, y + 18, "Insert here", 8, "B")
para(L + 128, y + 36, "{12.3} Page 12, panel 3. Tap to open.", 170, bold=True)
for i, k in enumerate(("off", "usb", "bench", "pack", "open", "fit")):
    u, v = L + 8 + [0, 86, 156][i % 3], y + 45 + 17 * (i // 3)
    icon(k, u, v)
    txt(u + 17, v + 9.4, STATES[k], 7, "B")
stroke(L + 296, y + 6, L + 296, B - 6, line)
warn(L + 304, y + 17, "Prototype. No unit has been load-tested.", 240, 8.5)
para(
    L + 304,
    y + 32,
    "First prove one servo, one rail and one front-right leg. Keep jumping disabled. "
    "Dimensions are in mm. Only {4.1} and {12.3} are full-size templates.",
    240,
    8.5,
)
end()

# 2 ------------------------------------------------------------------------------------------
start(2, "Gather parts and tools", "BILL OF MATERIALS")
P = Panel(L, T, FULL, 272, 1, "Modules and hardware", "CHECK ONE SET BEFORE BUYING MULTIPLES")
for i, (S, t) in enumerate(
    [
        (motor("A", bolts=False) | group("FRAHorn", X * 9, arm), "MG996R  ×12"),
        (group(CAM), "ESP32-S3-CAM  ×2"),
        (group("Battery", col=pack) | group("UBEC", 14 * Z, chip), "Pack, 6 V converter"),
        (group("Main_GY521 Main_IMUspacer"), "GY-521  ×1"),
    ]
):
    render(S, P.l + i * 136, P.top + 24, 128, 64, (0.77, -1, 0.76), pad=2)
    mid(P.l + 64 + 136 * i, P.top + 99, t, 8.4)
P.at(P.top + 107).table(
    [0, 0.2, 0.29],
    [
        ["ITEM", "QTY", "MUST FIT OR MEET"],
        [
            "MG996R positional servo",
            "12",
            "180° all-metal gear, 6 V supply. Confirm 3.3 V signal. Supplied single arm, hub screw.",
        ],
        ["ESP32-S3-CAM N16R8", "2", "Freenove S3 pin map, 2 × 20 pins, 25.4 rows. One OV2640, on board A only."],
        ["GY-521 / MPU6050", "1", "3.3 V compatible. About 21 × 16, one 8-pin row, VCC first."],
        [
            "3S LiPo, XT60",
            "1",
            "2200 mAh, up to 106 × 34 × 24. 2S only if the converter still holds 6 V at 6.6 V.",
        ],
        [
            "Servo converter",
            "1",
            "6 V, 30 A continuous, up to 70 × 41 × 20. Check its lowest input voltage.",
        ],
        [
            "Power accessories",
            "1 set",
            "Balance charger, cell alarm, DC disconnect. Fuses 25 A, 2 A, 4 × 7.5 A.",
        ],
        [
            "Servo hardware",
            "1 set",
            "Screws in {9.3} {9.4} {9.5}. Include 48 washers, 48 nuts, four PCB screws.",
        ],
        ["Main and Nose boards", "1 each", "Order from {4.3}. Add the hand-soldered parts below."],
        ["Retention", "1 set", "Two 10 mm straps, insulation sheet, pack pads, tread."],
        ["Tape and adhesive", "1 set", "0.25 / 0.30 / 0.50 / 2.0 / 2.5 thick. Test on PETG first."],
    ],
    h=13.4,
)


def bom(n):
    rows = [["QTY", "VALUE", "PACKAGE", "MANUFACTURER PART"]]
    names = {
        "AP63205WU-7": "5 V fixed",
        "PCA9685PW": "PWM driver",
        "39k": "39 kΩ",
        "4k7": "4.7 kΩ",
        "VL53L0CXV0DH/1": "VL53L0X",
        "330": "330 Ω",
        "10k": "10 kΩ",
        "2k2": "2.2 kΩ",
        "4.7uH": "4.7 µH",
        "4u7 16V": "4.7 µF 16 V",
        "100n 25V": "100 nF ≥25 V",
        "100n 16V": "100 nF ≥16 V",
        "22u 16V": "22 µF 16 V",
        "10u 25V": "10 µF 25 V",
    }
    for v in csvs("assembly/" + n + "/SMT-BOM"):
        rows.append(
            [v["Quantity"], names.get(v["Value"], v["Value"]), v["Package"], v["MPN"]]
        )
    return rows


y = T + 278
P = Panel(L, y, HALF, 164, 2, "Main PCB", "42 SMT, TOP ONLY")
P.at(y + 24).table([0, 0.11, 0.37, 0.59], bom("Main"), h=10.6, size=7.4)
P = Panel(RIGHT, y, HALF, 164, 3, "Nose PCB", "6 SMT, TOP ONLY")
P.at(y + 24).table([0, 0.11, 0.37, 0.59], bom("Nose"), h=14.4, size=7.8)
P.say(
    "Check capacitor voltage against the listed parts. Main R1 and R2 depend on the total pull-up, see {5.3}. "
    "Both 10 kΩ on Nose are always fitted. Designators are in assembly/."
)
y += 170
P = Panel(L, y, FULL, 118, 4, "Solder by hand", "BUY SEPARATELY")
P.at(y + 24).table(
    [0, 0.2, 0.36],
    [
        ["ITEM", "QTY", "SPECIFICATION"],
        ["A1 sockets", "2 × 1-by-20", "2.54 pitch, 8.5 housing height"],
        ["Servo blocks", "4 × 3-by-3", "Straight male, 2.54 pitch. One block takes three plugs"],
        ["C10, C20, C30, C40", "4", "470 µF 16 V low ESR, Ø8, 3.5 pitch"],
        ["JP1, J4", "1 each", "1-by-2 header. ≥1 A shunt for JP1, normally open button for J4"],
        ["J1, J6–J9 on Main", "1 + 4 pairs", "20 AWG logic pair, 18 AWG 6 V leg pairs, fused as {7.1}"],
        ["J2 / J5", "1 each", "JST XH 2.5, vertical, 4 / 5 way. Keyed 200 long leads, 4 crimped single sockets"],
    ],
    h=12.8,
)
y += 124
P = Panel(L, y, FULL, B - y, 5, "Bench checklist")
for i, t in enumerate(
    [
        "Hardened 0.4 nozzle, slicer",
        "Calipers, deburring tool, file",
        "Pin vice, Ø2.7 bit, scrap backing",
        "M2, M2.5, M3 drivers, pliers",
        "Solder station, flux, magnifier",
        "Fume extraction, eye protection",
        "Cutters, stripper, heat-shrink",
        "Reflow access or assembled boards",
        "Multimeter, oscilloscope, test loads",
        "Isolated current-limited DC supply",
        "USB data cable, PlatformIO Core",
        "Support stand and slack tether",
    ]
):
    tick(P.l + 180 * (i % 3), y + 35 + 16 * (i // 3), t, 175)
P.at(y + 106).warn(
    "Leave the battery disconnected at the bench. Charge it away from the robot with a balance charger. "
    "Never charge a damaged or swollen pack. Never leave charging unattended."
)
txt(P.l, y + 153, "Data", 8.4, "B")
urls = [
    (
        "ESP32-S3-CAM",
        "https://github.com/Freenove/Freenove_ESP32_S3_WROOM_Board",
    ),
    ("AP63205", "https://www.diodes.com/datasheet/download/AP63200-AP63201-AP63203-AP63205.pdf"),
    ("PCA9685", "https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf"),
    ("PlatformIO", "https://docs.platformio.org/en/latest/core/installation/index.html"),
    ("I²C timing", "https://www.nxp.com/docs/en/user-guide/UM10204.pdf"),
]
for i, (a, u) in enumerate(urls):
    x = P.l + 28 + i * 102
    frame(x, y + 142, 97, 16, ink, 0.8, 2)
    mid(x + 48, y + 153, a, 8.4)
    c.linkURL(u, (x, H - y - 158, x + 97, H - y - 142), relative=0)
end()

# 3 ------------------------------------------------------------------------------------------
start(3, "Print the parts", "PETG AND PETG-CF   /   0.4 NOZZLE   /   100% SCALE")
for k in ("00_fit_frame", "00_fit_arm"):
    G[k] = tr.load_mesh("print/" + k + ".stl")
h = 250
P = Panel(L, T, HALF, h, 1, "Coupon: servo window", "PLATE A FIRST")
render(group("00_fit_frame", col=new), P.l, P.top + 24, 118, 92, (0.23, -0.54, 1), pad=2)
x, y, s = P.l + 192, P.top + 80, 2.0
box(x - 32 * s, y - 16 * s, 64 * s, 32 * s, prev, 6)
frame(x - 32 * s, y - 16 * s, 64 * s, 32 * s, ink, 0.8, 6)
box(x - 20.75 * s, y - 10.25 * s, 41.5 * s, 20.5 * s, white)
frame(x - 20.75 * s, y - 10.25 * s, 41.5 * s, 20.5 * s, ink, 0.8)
for f, g in [(-1, -1), (-1, 1), (1, -1), (1, 1)]:
    dot(x + f * 24.75 * s, y + g * 5 * s, 1.7 * s, white, ink)
dim((x - 24.75 * s, y - 40), (x + 24.75 * s, y - 40), "49.5 centres")
mid(x, y + 3, "41.5 × 20.5", 8.4)
mid(x, y + 45, "4 × Ø3.4 through, 10 across", 7.6)
P.at(P.top + 146).steps(
    [
        "Measure the case below the ears. Target 40.7 × 19.7. Feed the cable through first.",
        "Seat the ears flat. Four M3 screws must slide through without bending the tabs.",
    ]
)
P.warn(
    "Stop on a mismatch. Change that one fit parameter in cad/build.py and recheck the assembly. "
    "Scaling the whole model changes every screw pitch."
)
P = Panel(RIGHT, T, HALF, h, 2, "Coupon: horn and spline", "PLATE A FIRST")
render(group("00_fit_arm", col=new), P.l, P.top + 28, 98, 76, (0.6, -0.33, 0.95), pad=2)
mid(P.l + 49, P.top + 116, "Ø10 hub access", 7.6)
x, y, s = P.l + 108, P.top + 42, 0.54
for a, b, w_, h_, col in [
    (0, 13, 89, 104, mot),
    (89, 0, 15, 130, prev),
    (104, 38, 34, 42, steel),
    (131, 46, 28, 26, dark),
    (152, 6, 13, 66, dark),
    (165, -2, 23, 46, prev),
    (165, 76, 23, 20, prev),
]:
    box(x + a * s, y + b * s, w_ * s, h_ * s, col, 1)
    frame(x + a * s, y + b * s, w_ * s, h_ * s, ink, 0.7, 1)
dim((x + 89 * s, y + 90), (x + 165 * s, y + 90), "21.0", -4)
for yy, xx in [(130 * s, 89 * s), (72 * s, 165 * s)]:
    stroke(x + xx, y + yy, x + xx, y + 93, dark, 0.5, (2, 1.5))
call(P.r, y - 10, x + 96 * s, y + 5, "Ear plane", "right")
call(P.r, y + 30, x + 160 * s, y + 30, "Horn face", "right")
call(P.r, y + 86 * s, x + 176 * s, y + 86 * s, "Coupon", "right")
P.at(P.top + 146).steps(
    [
        "Shaft offset is 10 from the case centre. Seat the supplied horn on the spline.",
        "Measure from the ear bearing plane to the outer horn face. Target 21.0. This varies between makers.",
        "Try the hole transfer {10.1} and screw bite {9.5} on this coupon before you drill a leg.",
    ]
)
P.say("**Layers** 0.16–0.20. Print plate A flat, then test one servo before the other plates.")
y = T + h + 6
P = Panel(L, y, FULL, B - y, 3, "Seven plates", "KEEP THE SUPPLIED ORIENTATION")
for i, f in enumerate(sorted(Path("print").glob("*.3mf"))):
    w_ = (P.w - 14) / 4
    x, yy = P.l + (i % 4) * w_, y + 24 + i // 4 * 166
    sc = tr.load_scene(f)
    S = {}
    for j, m in enumerate(sc.dump()):
        k = f"plate{i}_{j}"
        G[k] = m
        S.update(group(k, col=[new, new, new, new, new, mot, new][i]))
    frame(x + 1, yy, w_ - 4, 162, line, 0.7)
    txt(x + 7, yy + 11, f.name, 8.2, "B")
    txt(x + w_ - 9, yy + 11, f"{len(S)} pcs", 7.4, "B", dark, "right")
    render(S, x + 8, yy + 16, w_ - 18, 112, (0.3, -1, 1) if i == 2 else (0, -0.55, 1.5), pad=2)
    mid(
        x + w_ / 2,
        yy + 141,
        [
            "00 frame + arm",
            "01 keel",
            "03 ×2    04 ×2",
            "05 ×4   07L ×2   07R ×2",
            "06 ×4    08    09 ×2",
            "11 front    12 rear",
            "10 ×2",
        ][i],
        8,
    )
    mid(
        x + w_ / 2,
        yy + 153,
        [
            "Both flat.",
            "Floor down. Support window roofs.",
            "Broad pad down. Support windows.",
            "Flat backs down. Foot bosses up.",
            "Broad faces down.",
            "Broad flat backs down.",
            "Distal end faces down.",
        ][i],
        7.4,
        ink,
        "R",
    )
P.at(y + 364).table(
    [0, 0.2, 0.32, 0.44, 0.56],
    [
        ["PART", "WALLS", "SKINS", "INFILL", "THEN"],
        ["01 keel", "8", "4", "40%", "Walls must fill the servo frames."],
        ["03, 04, 05", "8", "5", "40%", "PETG-CF. Deburr holes and slots."],
        ["07L, 07R", "4", "4", "40%", "Deburr holes and gussets."],
        ["06, 08–12", "3", "3", "15%", "Dry-fit covers before bonding."],
    ],
    P.l,
    352,
    14.6,
    8,
    (0, 1, 2, 3),
)
P.at(y + 375).say(
    "**24 installed prints + 2 coupons.** Inspect first layers, bridges and supports. Split plates if needed. "
    "Reject layer separation, warped posts and cracked ears.",
    P.l + 362,
)
P.at(y + 447).say(
    "**Print 03, 04 and 05 in PETG-CF.** Plain PETG legs can break in the rapid gaits. Break-test one spare carrier. "
    "Strength is calculated, not tested, see reports/strength.md.",
)
end()

# 4 ------------------------------------------------------------------------------------------
start(4, "Order and check the boards", "1:1 TEMPLATE   /   A4")
P = Panel(L, T, FULL, 326, 1, "Compare at actual size", "PRINT AT 100%, NOT “FIT TO PAGE”")
x, y = P.l + 172, P.top + 140
placement("Main", x, y, MM, True)
mid(x, P.top + 32, "MAIN  76 × 61   /   NOSE END →", 8.4)
dim((x - 18.3 * MM, y + 108), (x + 18.3 * MM, y + 108), "36.6 post centres", 11)
dim((P.l + 33, y - 27.3 * MM), (P.l + 33, y + 27.3 * MM), "54.6")
u = P.l + 392
placement("Nose", u, y - 20, MM, True)
mid(u, y - 62, "NOSE  14 × 22", 8.4)
mid(u, y + 24, "2.00 lead pitch", 7.6)
dim((P.r - 42, y - 25 * MM), (P.r - 42, y + 25 * MM), "50 mm")
scale(P.l + 330, y + 108)
P.at(P.top + 298).warn(
    "Measure both 50 mm bars before you compare real parts. This is a gauge only. Keep the Ø1.70 pilot bores in "
    "the keel, the larger Ø2.50 holes belong to the PCB."
)
y = T + 332
P = Panel(L, y, FULL, 104, 2, "Dry-fit the bought modules", power="off")
for i, t in enumerate(
    [
        "All four Ø2.50 holes meet the keel pilots. The board lies flat without force.",
        "Two 20-pin sockets fit board B. Rows 25.40 apart, pitch 2.54.",
        "GY-521 fits 16 × 22 between the sockets, axes as in {13.3}.",
        "Three servo plugs fit side by side at 2.54 pitch, see {8.3}.",
        "Board B: antenna to the left side, both USB ports to the right.",
    ]
):
    tick(P.l + (i % 2) * 272, y + 34 + 25 * (i // 2), t, 262)
y += 110
P = Panel(L, y, FULL, 158, 3, "Order as two separate designs", "electronics/fab/")
P.at(y + 24).table(
    [0, 0.2, 0.6],
    [
        ["QUOTE FIELD", "MAIN", "NOSE"],
        ["Fabrication ZIP", "sarama-r0.1-Main-PCBWay.zip", "sarama-r0.1-Nose-PCBWay.zip"],
        ["Construction", "FR-4, 2 layers, 1.6 thick", "FR-4, 2 layers, 1.6 thick"],
        ["Copper, finish", "1 oz*, lead-free HASL", "1 oz, ENIG preferred"],
        ["Mask, legend", "Green, white, routed profile", "Green, white, routed profile"],
        ["Drills, e-test", "Plated + four Ø2.5 unplated, e-test", "Plated only, e-test"],
        ["Standard process", "6/6 mil, 0.35 smallest drill", "6/6 mil, 0.35 smallest drill"],
    ],
    h=17,
    size=8.5,
)
y += 164
P = Panel(L, y, FULL, B - y, 4, "Before you pay")
w_ = (P.w - 34) / 3
for i, (t, s) in enumerate(
    [
        (
            "Bare boards",
            "Check outline and holes in the fabricator preview. Order one first article if offered. "
            "The two ZIPs alone buy empty boards.",
        ),
        (
            "Assembled boards",
            "Also send the matching SMT-BOM, SMT-Centroids-mm and front paste file from assembly/Main or "
            "assembly/Nose. Read assembly/Fabricator-notes.txt. Leave through-holes empty. Approve the pin 1 "
            "images and any substitution first.",
        ),
        (
            "* Copper weight",
            "The 1 oz estimate at 2.5 A per servo loses about 46 mW per leg. For more margin ask for a 2 oz Main quote and a DFM review.",
        ),
    ]
):
    x = P.l + i * (w_ + 10)
    txt(x, y + 34, t, 8.6, "B")
    P.at(y + 47).say(s, x, w_)
    if i:
        stroke(x - 5, y + 26, x - 5, B - 8, line)
end()

# 5 ------------------------------------------------------------------------------------------
start(5, "Build the Main PCB", "MAIN   /   SURFACE PARTS")
P = Panel(L, T, FULL, 390, 1, "Place surface parts before headers", "TOP VIEW, USB END DOWN")
placement("Main", W / 2, P.top + 196, 5.6)
dot(P.l + 4, P.top + 380, 2.4, white, ink, 0.7)
txt(P.l + 11, P.top + 383, "Pin 1", 8, "B")
for i, (k, t) in enumerate([("U", "Chip"), ("L", "Inductor"), ("C", "Capacitor"), ("R", "Resistor")]):
    x = P.l + 306 + 60 * i
    box(x, P.top + 375, 11, 9, BODY[k][2], 1)
    frame(x, P.top + 375, 11, 9, ink, 0.6, 1)
    txt(x + 14, P.top + 382.6, t, 7.6, "B")
y = T + 396
P = Panel(L, y, 322, 176, 2, "What goes where", "J6–J9 FEED LEGS FL, FR, RL, RR")
P.at(y + 24).table(
    [0, 0.21, 0.47, 0.75],
    [
        ["GROUP", "REFERENCE", "PART", "PACKAGE"],
        ["Servo driver", "U1", "PCA9685PW", "TSSOP28"],
        ["Driver bypass", "C1, C2 / C3", "100 nF / 10 µF", "0603 / 1206"],
        ["Logic 5 V", "U5, L5", "AP63205, 4.7 µH", "TSOT26, 5040"],
        ["Its capacitors", "C51–C55", "10 µ / 100 n / 22 µ", "1206, 0603"],
        ["Pack sense", "R5 / R6 / C4", "39 k / 10 k / 100 n", "0603"],
        ["Servo signals", "R10–21 / R30–41", "330 Ω / 10 kΩ", "0603"],
        ["Host logic", "R1, R2 / R3 / R4", "2.2 k / 10 k / 4.7 k", "0603"],
    ],
    h=15.4,
)
P.say("R4 keeps the servo outputs off until board B starts. Full part numbers in {2.2}.")
P = Panel(L + 328, y, FULL - 328, 176, 3, "Inspect", "42 PLACEMENTS")
P.steps(
    [
        "Match U5 to AP63205WU-7. AP63200 is adjustable and has different feedback.",
        "U1 pin 1 faces the USB end, on the right. Check all 28 leads for bridges.",
        "U1 and its parts sit under board B. Finish them first. Leave A1 empty until {8.1}.",
        "R1, R2 pull up SCL, SDA. Count pull-ups already on the GY-521 before fitting. Target 1.5–2.2 kΩ combined "
        "per line to 3.3 V. Check timing once connected.",
    ],
    size=8.2,
)
y += 182
P = Panel(L, y, FULL, B - y, 4, "Check the four patterns", "PARTS FILTERED FOR CLARITY")
w_ = (P.w - 14) / 4
for i, (ctr, a, b, s, refs) in enumerate(
    [
        (
            (-3.2, -9.0),
            "Servo driver, U1",
            "Under board B, fit first",
            4.6,
            "U1 C1 C2 C3",
        ),
        (
            (27.6, -13.0),
            "One leg, R10–12, R30–32",
            "10 kΩ row nearer the headers",
            7.2,
            "R10 R11 R12 R30 R31 R32",
        ),
        (
            (-28.6, 2.0),
            "Logic supply, pack sense",
            "U5 pin 1 at the lower left",
            7.4,
            "U5 L5 C51 C52 C53 C54 C55 R5 R6",
        ),
        ((0, 9.4), "Host resistors", "R3 sits under the IMU, fit it first", 4.2, "R1 R2 R3 R4"),
    ]
):
    x = P.l + i * w_
    c.saveState()
    q = c.beginPath()
    q.rect(x + 1, H - y - 132, w_ - 5, 108)
    c.clipPath(q, stroke=0)
    placement("Main", x + w_ / 2 - ctr[0] * s, y + 78 - ctr[1] * s, s, subset=refs.split())
    c.restoreState()
    frame(x + 1, y + 24, w_ - 5, 108, ink, 0.8)
    mid(x + w_ / 2 - 1, y + 146, a, 8.6)
    mid(x + w_ / 2 - 1, y + 158, b, 8, ink, "R")
end()

# 6 ------------------------------------------------------------------------------------------
start(6, "Build the Nose PCB, fit headers", "NOSE   /   MAIN THROUGH-HOLE")
P = Panel(L, T, FULL, 270, 1, "Nose PCB", "CONTACTS SIT UNDER U1: REFLOW IT OR BUY IT ASSEMBLED")
placement("Nose", P.l + 76, P.top + 141, 9.7)
x, y = P.l + 222, P.top + 86
mid(x, y - 46, "U1 pads from the top", 8.2)
for i, (u, v, n, *_) in enumerate(data("Nose")["parts"]["U1"]["pads"]):
    a, b = x + u * 30, y + v * 30
    on = i in (0, 7)
    box(a - 8, b - 8, 16, 16, white if i == 7 else ink if i == 0 else prev, 1)
    frame(a - 8, b - 8, 16, 16, ink, 0.8, 1)
    mid(a, b + 3, str(i + 1), 8.4, white if i == 0 else ink)
mid(x, y + 50, "1 = AVDDVCSEL", 7.8)
mid(x, y + 61, "8 = leave open", 7.8)
P.at(P.top + 34).steps(
    [
        "Align pin 1 to the upper-left land. Use ST VL53L0CXV0DH/1.",
        "C1 and C3 are 100 nF, C2 is 4.7 µF, both resistors 10 kΩ.",
        "Follow the ST dry reflow profile. Keep the optical liner on. No washing.",
        "Inspect the hidden joints. Keep glue and flux off both windows.",
    ],
    P.l + 310,
)
S = group("FrontShell", -X * 24, new) | group("FrontInsert", X * 8, mot) | group(N, X * 36)
render(
    S,
    P.l + 162,
    P.top + 160,
    176,
    94,
    (0.85, -1, 0.41),
    {"FrontShell": "10", "FrontInsert": "11", "Nose_FR4": "PCB"},
    [],
    22,
)
stroke(P.l + 162, P.top + 154, P.r, P.top + 154, line)
txt(P.l + 344, P.top + 168, "Thread the cable before soldering", 8.4, "B")
P.at(P.top + 182).steps(
    [
        "Pass the bare end of a 200 long XH 4-way lead out through 11 from behind.",
        "Enter Nose J1 from the rear, solder on the front. Wire order as {7.2}.",
    ],
    P.l + 344,
)
P.say(
    "“SARAMA” stays above the optics. Nose pitch is 2.00, Main is 2.54. Peel the liner before optical tests.",
    P.l + 344,
)
y = T + 276
P = Panel(L, y, FULL, 316, 2, "Sockets and servo headers on Main", "BODIES ON TOP, SOLDER BELOW")
F = overview(
    W / 2, y + 162, 4.2, ["A1", "JP1", "J2", "J4", "J5"] + ["C%d0" % i for i in (1, 2, 3, 4)] + ["J%d" % i for i in range(10, 22)]
)
for u in (-12.7, 12.7):
    a, b = F(u, 2.86)
    frame(a - 6, b - 107, 12, 214, ink, 1.3)
for u, v in [(31.6, -20), (31.6, 20), (-31.6, -20), (-31.6, 20)]:
    a, b = F(u, v)
    frame(a - 16.5, b - 16.5, 33, 33, ink, 1.3)
call(P.l, y + 40, *F(-12.7, -21.27), "3V3, square pad")
call(P.l, y + 190, *F(-12.7, 9), "A1 sockets ×2")
call(P.l, y + 110, *F(-32.54, -7), "JP1")
call(P.l, y + 150, *F(-23, -3.4), "J4 button")
call(P.r, y + 60, *F(35.4, -20), "3 × 3 block ×4", "right")
call(P.r, y + 150, *F(33.6, 0), "J5 camera, 5-way", "right")
call(P.r, y + 192, *F(25.6, 3.75), "J2 nose, 4-way", "right")
call(P.r, y + 290, *F(20.65, 13), "470 µF ×4, + is square", "right")
mid(W / 2, y + 304, "USB ↓", 8)
y += 322
P = Panel(L, y, FULL, B - y, 3, "Tack one pin, check square, finish the row", power="off")
for i, (t, lab) in enumerate(
    [
        ("A1: two 1 × 20 sockets", "25.40 between rows"),
        ("J10–J21: 4 blocks", "Three plugs per 3 × 3"),
        ("JP1, J4: male", "Leave the shunt off"),
    ]
):
    x, yy = P.l + 100 * i, y + 26
    box(x + 6, yy + 40, 84, 6, dark)
    for j in range([5, 3, 2][i]):
        u = x + 48 + (j - [2, 1, 0.5][i]) * 14
        box(u - 1.5, yy + (28 if i == 0 else 8), 3, 28 if i == 0 else 48, steel)
        if i == 0:
            box(u - 6.4, yy + 4, 12.8, 36, ink)
            box(u - 2.4, yy + 4, 4.8, 5, white)
        else:
            box(u - 6.4, yy + 30, 12.8, 10, ink)
        wire([(u - 4, yy + 46), (u, yy + 53), (u + 4, yy + 46)], steel, 2.4)
    mid(x + 48, yy + 70, t, 8)
    mid(x + 48, yy + 81, lab, 7.4, ink, "R")
P.at(y + 34).steps(
    [
        "Keep the controller and shunt out. Match the pin 1 square on J2 and J5 to pin 1 of each XH socket.",
        "Trim tails to ≤1.5 below the board. Fit C10–C40 last, stripe away from the square pad.",
        "Look for bent pins, bridges and bare wire. Three plugs must fit one block without force.",
    ],
    P.l + 312,
)
mid(P.l + 150, y + 122, "Solder below the board", 7.6, dark)
end()

# 7 ------------------------------------------------------------------------------------------
start(7, "Wire power, test the rails", "MAIN   /   HARNESS AND BENCH")
P = Panel(L, T, FULL, 166, 1, "Fused power harness", "TWO CONVERTERS, ONE COMMON RETURN", "off")
x, y = P.l, P.top + 28
tile(x, y + 18, 46, 40, "3S LiPo", "XT60", size=8)
tile(x + 58, y + 18, 40, 28, "25 A", "fuse", white, 8)
frame(x + 58, y + 18, 40, 28, ink, 1, 2)
tile(x + 110, y + 18, 40, 28, "Switch", "rated DC", white, 8)
frame(x + 110, y + 18, 40, 28, ink, 1, 2)
tile(x + 176, y, 40, 24, "2 A", "fuse", white, 8)
frame(x + 176, y, 40, 24, ink, 1, 2)
tile(x + 248, y, 76, 24, "J1.1  VBAT", "5 V logic buck", size=8)
tile(x + 176, y + 42, 46, 32, "6 V", "30 A", size=8.6)
tile(x + 234, y + 42, 38, 32, "4 × 7.5 A", "fuses", white, 7)
frame(x + 234, y + 42, 38, 32, ink, 1, 2)
tile(x + 284, y + 42, 40, 32, "J6–J9", "pin 1", size=8)
for a, b in [((46, 32), (58, 32)), ((98, 32), (110, 32)), ((150, 32), (163, 32)), ((163, 12), (163, 58))]:
    wire([(x + a[0], y + a[1]), (x + b[0], y + b[1])], ink, 2.2)
for a, b, v in [(163, 176, 12), (216, 248, 12), (163, 176, 58), (222, 234, 58), (272, 284, 58)]:
    wire([(x + a, y + v), (x + b, y + v)], ink, 2.2)
dot(x + 163, y + 32, 2.8)
wire([(x + 23, y + 58), (x + 23, y + 90), (x + 304, y + 90), (x + 304, y + 74)], steel, 2.2)
wire([(x + 199, y + 74), (x + 199, y + 90)], steel, 2.2)
dot(x + 199, y + 90, 2.8, steel)
mid(x + 111, y + 86, "GND to J1.2 and J6–J9 pin 2", 7.4, ink, "R")
P.at(P.top + 34).steps(
    [
        "Fuse every positive lead at its source. Verify XT60 and converter polarity with a meter.",
        "Set the converter to 6.0 V before it meets the board. Join all returns at its input. Anchor the cables.",
        "Main runs 14 AWG, legs 18 AWG. Size wire for its fuse.",
    ],
    P.l + 336,
)
P.at(P.top + 137).warn(
    "Main has no reverse-polarity protection, no cell cutoff and no charger. Twelve stalled MG996R can draw about 30 A. "
    "J1 takes the pack, J6–J9 take 6 V only. First pack connection is {15.2}."
)
y = T + 172
P = Panel(L, y, 352, 186, 2, "Solder the IMU, check the sensor bus", "3V3 ONLY", "off")
for i, t in enumerate(["3V3", "GND", "SCL", "SDA"]):
    yy = y + 52 + i * 19
    wire([(P.l + 40, yy), (P.l + 300, yy)], [ink, ink, steel, steel][i], 1.8)
    for j in range(4):
        xx = P.l + 40 + j * 86.6
        box(xx - 19, yy - 7.5, 38, 15, white if i > 1 else ink, 2)
        frame(xx - 19, yy - 7.5, 38, 15, ink, 1, 2)
        mid(xx, yy + 3, t, 8, white if i < 2 else ink)
for j, t in enumerate(["Nose J1", "Main J2", "Main J3", "GY-521"]):
    mid(P.l + 40 + j * 86.6, y + 38, t, 8.4)
P.at(y + 130).say(
    "Solder an 8-pin header to the GY-521, chip side up. Seat it on J3 with VCC on the square pad and the free edge on a "
    "2.5 insulating strip. Solder it flat, trim the tips to 1.5. X must point to the nose. No jumper wires: the board "
    "ties AD0 low. Check each nose wire from J1 to its J2 plug contact with a meter before power."
)
P = Panel(L + 358, y, FULL - 358, 186, 3, "Rear button", "J4", "off")
x = P.l
tile(x, y + 36, 58, 26, "GPIO21", "BTN")
tile(P.r - 48, y + 36, 48, 26, "GND")
stroke(x + 58, y + 49, x + 78, y + 49, ink, 2)
stroke(x + 110, y + 49, P.r - 48, y + 49, ink, 2)
stroke(x + 78, y + 49, x + 107, y + 36, ink, 2)
dot(x + 78, y + 49, 3)
dot(x + 110, y + 49, 3)
P.at(y + 86).say(
    "Normally open, momentary. It mounts outside at the rear, clear of moving parts. "
    "Its 2-way plug fits J4 either way round."
)
y += 192
P = Panel(L, y, FULL, B - y, 4, "Measure every rail", "NO ESP32, NO SERVOS", "open bench")
s = 4.2
cx = P.l + 189
F = overview(cx, y + 158, s, ["J1", "JP1"] + ["J" + str(j) for j in range(10, 22)])
for i, (r, n) in enumerate(
    [("J10", "V1"), ("J13", "V2"), ("J16", "V3"), ("J19", "V4"), ("JP1", "5V"), ("J1", "VB")]
):
    u, v = padat(r, 1 if n[0] == "V" and n != "VB" else 0)
    a, b = F(u, v)
    dot(a, b, 3.4, ink, white)
    ex = cx - 38 * s - 11 if u < 0 else cx + 38 * s + 11
    yy = b
    dot(ex, yy, 8.4, white, ink, 1)
    mid(ex, yy + 2.9, n, 7.4)
    e = ex + (8.4 if u < 0 else -8.4)
    stroke(e, yy, a, b, white, 2.4)
    stroke(e, yy, a, b, ink, 0.8)
    dot(a, b, 3.4, ink, white)
frame(cx - 46, y + 132, 92, 50, ink, 1.4, 3)
box(cx - 45, y + 133, 90, 48, white, 3)
mid(cx, y + 147, "5V  4.85–5.15", 9.4)
mid(cx, y + 160, "V1–V4  5.8–6.2", 9.4)
mid(cx, y + 173, "DC, to J1 GND", 7.6, ink, "R")
g, v = F(*padat("J1", 1)), F(*padat("J1"))
call(P.l + 2, y + 311, *g, "Black probe, J1 GND")
P.at(y + 34).steps(
    [
        "USB, battery and servos out. Check VBAT to ground, each rail to ground and rail to rail for persistent shorts.",
        "Feed J1 from a fused, current-limited 11.1 V bench source. Start low. Check 5V on the square side of JP1.",
        "Set the servo converter to 6.0 V off the board, then feed J6–J9 one at a time. Probe the centre pins.",
        "Write each voltage below.",
        "Load one leg feed at a time. Check droop and heat. Remove the supply before changing connections.",
    ],
    P.l + 392,
    gap=3.5,
)
P.at(y + 268).warn("Stop on a short, excess current, ripple, heat or any unloaded rail out of range.", P.l + 392)
for i, name in enumerate(("6 V", "VB", "5V", "V1", "V2", "V3", "V4")):
    x = P.l + i * 78
    yy = y + 340
    txt(x, yy, name, 7.6, "B")
    frame(x + 16, yy - 13, 54, 18, ink, 0.8)
    field(x + 17, yy - 12, 52, 16, f"rail_{i + 1}", f"No-load voltage {name} in volts")
P.at(B - 9).warn("Never put more than 6.2 V on J6–J9. Never join the positive leads of two legs on the board.")
end()

# 8 ------------------------------------------------------------------------------------------
start(8, "Flash both boards, label leads", "BENCH   /   CONTROLLER")
P = Panel(L, T, FULL, 214, 1, "Seat control board B", "NO CAMERA, SERVO PLUGS OUT, J1 UNPOWERED", "open")
S = (
    group(deck, col=GHOST)
    | group("Main_FR4", col=GHOST)
    | group(DEV, Z * 27)
    | group("Main_socket-1 Main_socket1", col=dark)
)
render(
    S,
    P.l,
    P.top + 24,
    350,
    184,
    (0.34, -1, 0.94),
    {
        "Main_WROOM": "Antenna",
        "Main_USB-1": "USB ×2",
        "Main_socket-1": "A1 socket",
        "Main_JP1": "JP1 open",
    },
    [((a, -28, 66), (a, -28, 47)) for a in [-12.7, 12.7]],
    40,
)
P.at(P.top + 36).steps(
    [
        "3V3 meets the square pad. Antenna to the left side, USB to the right side.",
        "Seat both 20-pin rows evenly. Pull the camera off board B, its pins are used here.",
        "Plug the nose lead into J2 and rest Nose on insulation. Keep Main level and still. Uncover the nose optics without "
        "touching the windows.",
        "Leave CALIBRATED and TINY_HOP false.",
    ],
    P.l + 358,
)
y = T + 220
P = Panel(L, y, FULL, 190, 2, "Flash both boards, read the sensors", "IN firmware/", "usb open")
for i, (cmd, t) in enumerate(
    [
        ("pio run -t upload", "Board B, control"),
        ("pio run -d vision -t upload", "Board A, camera"),
        ("pio device monitor -b 115200", "Serial monitor"),
    ]
):
    yy = y + 28 + i * 19
    txt(P.l, yy + 10, t, 8.2, "B")
    frame(P.l + 74, yy, 192, 15, ink, 0.8, 2)
    txt(P.l + 80, yy + 10.4, cmd, 8, "M")
box(P.l, y + 88, 266, 28, ink, 2)
txt(P.l + 7, y + 99.5, "PWM 1 IMU 1 ToF 1 calibrated 0.", 8, "M", white)
txt(P.l + 7, y + 110.5, "x off. ? status.", 8, "M", white)
P.at(y + 34).steps(
    [
        "One board on USB at a time, J5 unplugged. Press RST if you missed the boot line. Board B should match the black box.",
        "Send **?** to read roll, pitch and range.",
        "IMU answers at 0x68, Nose at 0x29. Move a matte target in front, the range should change.",
        "A flag at zero: check 3.3 V and wiring, then {16.4}.",
    ],
    P.l + 282,
)
P.at(y + 134).warn(
    "USB powers the board here. Remove JP1 and J5 before USB goes in. Unplug USB before JP1 goes on. Never feed a board "
    "from USB and external 5 V together."
)
stroke(P.l, y + 157, P.r, y + 157, line)
for i, (a, ks) in enumerate([("Flash, sensor test", "usb open"), ("Servo test", "usb bench open"), ("Untethered", "pack fit")]):
    x = P.l + [0, 172, 384][i]
    txt(x, y + 169, a, 7.6, "B")
    e = x + sum(23 + wide(STATES[k], "B", 6.6) for k in ks.split())
    chips(e - 7, y + 172, ks)
y += 196
P = Panel(L, y, FULL, B - y, 3, "Label every servo lead at both ends", "TOP VIEW")
s = 3.4
cx, cy = P.l + 158, y + 158
F = overview(cx, cy, s, ["J" + str(i) for i in range(10, 22)], True)
for side in [-1, 1]:
    for i, lab in enumerate(["S", "+", "G"]):
        u, v = F(*padat("J11" if side == 1 else "J16", i))
        tx = cx + side * 146
        ty = cy - (i - 1) * 24 - 68
        stroke(u, v, tx, ty, white, 2.2)
        stroke(u, v, tx, ty, ink, 0.8)
        dot(tx, ty, 7, ink if i != 1 else white, ink, 1)
        mid(tx, ty + 3, lab, 8.4, white if i != 1 else ink)
for u, v, t in [(-30, -34, "RL"), (30, -34, "FL"), (-30, 33, "RR"), (30, 33, "FR")]:
    mid(cx + u * s, cy + v * s + 3, t, 10)
mid(cx, cy - 20, "LEFT SIDE", 7.6)
mid(cx, cy + 28, "RIGHT SIDE", 7.6)
mid(cx, cy + 4, "NOSE →", 9)
P.at(y + 24).table(
    [0, 0.15, 0.31, 0.44, 0.59, 0.72, 0.85],
    [["PORT", "JOINT", "KEY", "PWM", "FEED", "SIGN*", "S END"]]
    + [
        [
            f"J{10 + i}",
            r["corner"] + " " + r["axis"],
            r["key"],
            r["channel"],
            "V" + r["rail"],
            "+" if r["assumed_sign"] == "1" else "−",
            "Inner",
        ]
        for i, r in enumerate(sv)
    ],
    P.l + 324,
    None,
    16.4,
    8,
    (0, 1, 2),
)
P.say(
    "Square pad **S** = signal, centre **+** = 6 V, **G** = ground. Signal pins face the board centre on all four blocks. "
    "Match pins, not wire colours.",
    P.l + 324,
)
P.at(y + 298).say(
    "Write joint and key on each label. Keys A and B are uppercase. Joint A means shoulder roll. "
    "* Starting firmware sign, verify it per servo in {14.3}."
)
end()
# 9 ------------------------------------------------------------------------------------------
start(9, "Centre servos, sort screws", "BENCH   /   JOG MODE")
P = Panel(L, T, FULL, 180, 1, "One motor on the bench", "START WITH FR ROLL: J13, KEY 3", "usb bench open")
x, y = P.l, P.top + 32
tile(x, y, 74, 32, "USB", "data + logic")
tile(x + 112, y, 74, 32, "Board B", "+ PCA9685")
arrow((x + 76, y + 16), (x + 110, y + 16), None, 1.4)
tile(x + 232, y, 74, 32, "JP1", "open", white)
frame(x + 232, y, 74, 32, ink, 1, 2)
stroke(x + 186, y + 16, x + 203, y + 16, ink, 1.4)
stroke(x + 215, y + 16, x + 232, y + 16, ink, 1.4)
for d_ in (-1, 1):
    stroke(x + 204, y + 16 - 5 * d_, x + 214, y + 16 + 5 * d_, ink, 1.8)
tile(x, y + 62, 74, 32, "Bench 6 V", "fused, into J7", size=8)
tile(x + 112, y + 62, 74, 32, "V2", "FR feed")
tile(x + 232, y + 62, 74, 32, "One servo", "S  /  +6 V  /  G")
arrow((x + 76, y + 78), (x + 110, y + 78), None, 1.4)
arrow((x + 188, y + 78), (x + 230, y + 78), None, 1.4)
wire([(x + 149, y + 32), (x + 149, y + 46), (x + 269, y + 46), (x + 269, y + 53)], ink, 1.4)
head(x + 269, y + 60, 0, 1)
mid(x + 209, y + 43, "PWM", 7.6)
P.at(P.top + 38).steps(
    [
        "Leave the output shaft bare. Secure the case.",
        "Use an isolated, current-limited supply, no battery. USB is the only logic power. Leave J1 empty and JP1 open. "
        "The supplies share ground.",
        "Boot board B first, then enable the 6 V feed. Select the servo from PWM off. Selecting it starts pulses.",
    ],
    P.l + 326,
)
P.at(P.top + 146).warn(
    "Jog drives a motor even while CALIBRATED is false. Stopped PWM does not isolate power. Keep hands clear. "
    "Disconnect all power before changing plugs, JP1 or horns. Power states are in {8.2}."
)
y = T + 186
P = Panel(L, y, FULL, 118, 2, "Send single keys", "115200 BAUD, JOG TIMES OUT AFTER 8 s", "usb bench open")
keys(
    P.l + 4,
    y + 30,
    [("x", "Off"), ("3", "Select FR A"), ("=", "Centre"), ("+", "+2°"), ("−", "Back 2°"), ("x", "Off")],
    40,
    12,
    22,
)
P.at(y + 34).steps(
    [
        "The step-back key is the ordinary minus (-). **=** returns to centre.",
        "Repeat with the matching key for each lead, see {8.3}.",
    ],
    P.l + 326,
)
P.at(y + 88).steps(
    [
        "Send **x**. Turn off the 6 V feed, unplug USB and check that power is gone before fitting or removing any arm. "
        "Then keep the centred shaft still.",
    ],
    first=3,
)
y += 124


def screw(x, y, s, l, head=1.8, r=1.0, wide=1.9):
    box(x - head * s, y - wide * s, head * s, 2 * wide * s, ink, 1.5)
    box(x, y - r * s, s * l, 2 * r * s, steel)
    for i in np.arange(0.28, l - 0.24, 0.45):
        stroke(x + i * s, y - r * s, x + (i + 0.28) * s, y + r * s, ink, 0.45)


def slab(x, y, w, h, g, col):
    for n in (-1, 1):
        box(x, y + n * (g + h) / 2 - h / 2, w, h, col)
        frame(x, y + n * (g + h) / 2 - h / 2, w, h, ink, 0.6)


w_ = (FULL - 12) / 3
P = Panel(L, y, w_, B - y - 48, 3, "Servo ears", "48 SETS")
txt(P.l, y + 33, "M3 × 12 + washer + nut", 9, "B")
x, yy, s = P.l + 36, y + 122, 10.5
for a, b, h_, g, col in [
    (0, 2.5, 28, 3.4, dark),
    (2.5, 5, 40, 3.4, prev),
    (7.5, 0.5, 22, 3.2, ink),
    (8, 2.4, 14, 3, steel),
]:
    slab(x + a * s, yy, b * s, h_, g * s, col)
screw(x, yy, s, 12, 3, 1.5, 2.75)
for a, t in [(1.25, "Ear"), (5, "Print"), (9.4, "Nut")]:
    mid(x + a * s, yy - 66, t, 9)
dim((x, yy + 77), (x + 12 * s, yy + 77), "12.0")
dim((x + 2.5 * s, yy + 95), (x + 7.5 * s, yy + 95), "5.0")
P.at(y + 236).steps(
    [
        "Head against the servo ear, through Ø3.4 in the print.",
        "Ø7 washer inside, then nut.",
        "Hold the nut with fine tweezers or pliers. The case leaves no room for a nut driver. Do not crush the ear.",
        "Check the 1.6 nominal tip and the wires around it.",
    ]
)
P = Panel(L + w_ + 6, y, w_, B - y - 48, 4, "Main board", "4 SCREWS")
txt(P.l, y + 33, "M2 × 8, head ≤ Ø3.8", 9, "B")
x, yy, s = P.l + 25, y + 122, 12
slab(x, yy, 1.6 * s, 36, 2.5 * s, dark)
slab(x + 1.6 * s, yy, 9.5 * s, 41, 1.7 * s, prev)
box(x + 11.1 * s, yy - 51.2, 9, 102.4, prev)
frame(x + 11.1 * s, yy - 51.2, 9, 102.4, ink, 0.6)
box(x + 11.1 * s - 0.7, yy - 9.9, 1.6, 19.8, ink)
screw(x, yy, s, 8)
mid(x + 0.8 * s, yy - 66, "PCB", 9)
mid(x + 6.4 * s, yy - 66, "Pilot Ø1.70 × 9.5 deep", 9)
dim((x + 1.6 * s, yy + 70), (x + 8 * s, yy + 70), "6.4 engagement")
P.at(y + 236).steps(
    [
        "Ø2.50 clearance in the PCB. No nut. Try the pilot on matching scrap PETG.",
        "Start square. Tighten just enough to seat the board.",
        "If resistance jumps, back out and inspect the pilot.",
    ]
)
P = Panel(L + 2 * w_ + 12, y, w_, B - y - 48, 5, "Horns", "24 SHORT SCREWS")
txt(P.l, y + 33, "24 × M2.5 × 8, head ≤ Ø5", 9, "B")
x, yy, s = P.l + 40, y + 122, 15
slab(x, yy, 5 * s, 32, 2.7 * s, prev)
box(x + 5 * s, yy - 44, 2.2 * s, 88, dark)
frame(x + 5 * s, yy - 44, 2.2 * s, 88, ink, 0.6)
screw(x, yy, s, 7, 1.6, 1.25, 2.2)
mid(x + 2.3 * s, yy - 66, "Print", 9)
mid(x + 6.2 * s, yy - 66, "Nylon", 9)
dim((x, yy + 70), (x + 5 * s, yy + 70), "5.0, shin 6.0")
dim((x + 5 * s, yy + 90), (x + 7 * s, yy + 90), "≈2 bite")
P.at(y + 236).steps(
    [
        "Thread-forming. Cut A and H screws to about 7, keep 8 at the shin. Match the real stack.",
        "No tip may emerge on the servo side. The arm must sit flat.",
        "Keep the 12 supplied centre screws for the splines.",
    ]
)
frame(L, B - 42, FULL, 42, ink, 1)
warn(
    L + 7,
    B - 24,
    "Measure length from under the head. Test the bought screws in the coupons first. Never swap an ear bolt, a "
    "centre screw and a horn screw.",
    FULL - 14,
    8.5,
)
end()

# 10 -----------------------------------------------------------------------------------------
start(10, "Drill for horns, fit roll servos", "HORNS   /   KEEL 01")
h = 256
P = Panel(L, T, 250, h, 1, "Mark the real arm", "PRACTISE ON THE COUPON")
s = 4.4
x, y = P.l + 41, P.top + 160
box(x - 9 * s, y - 27 * s, 18 * s, 36 * s, prev, 9 * s)
frame(x - 9 * s, y - 27 * s, 18 * s, 36 * s, ink, 1, 9 * s)
box(x - 3 * s, y - 19.5 * s, 6 * s, 20.5 * s, dark, 3 * s)
dot(x, y, 5 * s, white, ink, 1)
dot(x, y, 3 * s, steel, ink, 0.8)
for r_ in [9.5, 16.7]:
    yy = y - r_ * s
    dot(x, yy, 5, white, ink, 1)
    stroke(x - 8, yy, x + 8, yy, ink, 0.7)
    stroke(x, yy - 8, x, yy + 8, ink, 0.7)
    stroke(x + 10, yy, x + (52 if r_ < 10 else 72), yy, dark, 0.5)
stroke(x + 5 * s, y, x + 72, y, dark, 0.5)
dim((x + 50, y), (x + 50, y - 9.5 * s), "≈9.5", 9)
dim((x + 70, y), (x + 70, y - 16.7 * s), "≈16.7", 9)
mid(x + 6, y + 56, "Ø10 hub opening", 8)
P.at(P.top + 34).steps(
    [
        "Centre the nylon hub in the opening. The socket faces the servo.",
        "Mark two real holes 8.8–17.3 from the hub centre, as far apart as the arm allows.",
        "Remove the horn. Back the print with scrap. Drill Ø2.7 through the print only.",
        "Deburr both faces. Drive two short screws from outside into the nylon.",
    ],
    P.l + 127,
)
P = Panel(L + 256, T, FULL - 256, h, 2, "One horn inside each part", "4 OF EACH")
w_ = (P.w - 14) / 3
for j, (t, part, name, eye, axis, k) in enumerate(
    [
        ("A", "Carrier", "03 / 04, arm up", (0.7, -1, 0.55), X, 8),
        ("H", "Thigh", "05, arm to knee", (0.83, -0.6, 0.22), Y, 8),
        ("K", "Shin", "07, arm to toe", (0.85, -0.6, 0.22), Y, 8),
    ]
):
    x = P.l + w_ * j
    S = (
        group("FR" + part, col=new)
        | group("FR" + t + "Horn", -axis * 24, arm)
        | heads(t, axis * 18)
    )
    p = render(S, x, P.top + 24, w_ - 4, 150, eye, pad=2)
    q = [A, U, K][j]
    arrow(p(q - 20 * axis), p(q - 4 * axis))
    mid(x + w_ / 2 - 2, P.top + 186, name, 8.4)
    mid(x + w_ / 2 - 2, P.top + 198, f"2 × M2.5 × {k}", 8)
P.at(P.top + 215).say("**Heads outside. Horn socket toward the motor. Centre hole open.**")
P.warn(
    "9.5 and 16.7 are examples, use real nylon holes in the {10.1} range. Never drill on an installed servo. Leave the spline centre "
    "screw out until the angle is set."
)
y = T + h + 6
h = 214
P = Panel(L, y, FULL, h, 3, "Slide a roll servo in at each end", "4 × MG996R", "off")
S = group("Keel", col=GHOST)
for i, l in enumerate(legs):
    S.update(motor("A", X * (38 if i < 2 else -38), l))
render(
    S,
    P.l,
    y + 22,
    372,
    h - 28,
    (0.5, -1, 0.75),
    {l + "AServo": f"{l} A, key {'0369'[i]}" for i, l in enumerate(legs)},
    [((f * 98, a * 30, 10), (f * 76, a * 30, 10)) for f in (1, -1) for a in (1, -1)],
    50,
)
P.at(y + 38).steps(
    [
        "Rest the wired PCB and nose beside the keel. Feed each cable inside first.",
        "Front splines face forward, rear splines face back. All shafts sit low.",
        "Seat the tabs against the outer end walls. Keep the rectangular centre windows clear for wiring.",
    ],
    P.l + 382,
)
y += h + 6
P = Panel(L, y, FULL, B - y, 4, "Clamp all four ear holes", "FR SHOWN, 16 SETS IN TOTAL", "off")
S = group("Keel", col=GHOST) | motor("A", O, "FL", GHOST) | motor("A", O, "FR", mot, False)
for nm, off, col in [("Bolt", 23, bolt), ("W", -20, arm), ("Nut", -30, pack)]:
    S.update(group(["FRA" + nm + i for i in ["1", "-1", "2", "-2"]], X * off, col))
render(
    S,
    P.l,
    y + 22,
    372,
    P.h - 28,
    (0.95, -0.48, 0.44),
    {
        "FRAServo": "FR A",
        "FRABolt1": "Upper pair",
        "FRABolt-1": "Lower pair",
        "Keel": "01 keel",
    },
    [((96, -30, z), (72, -30, z)) for z in [-14.7, 34.7]],
    50,
)
P.at(y + 38).steps(
    [
        "Stack each ear as {9.3}. Washer and nut go inside the wall.",
        "Hold the nuts and snug the screws evenly. The ears must sit flush.",
        "Check all sixteen tips before the pack goes in. All four arm sockets stay accessible.",
    ],
    P.l + 382,
)
P.warn("Never glue horns, servo tabs or splines.", P.l + 382)
end()

# 11 -----------------------------------------------------------------------------------------
start(11, "Build shoulder and thigh", "FRONT-RIGHT LEG   /   A, H, K")
h = (B - T - 6) / 2
VIEW = 226
P = Panel(L, T, HALF, h, 1, "Lock the carrier, arm up", "FR, KEY 3", "off")
S = (
    motor("A", col=GHOST)
    | group("FRAHorn", X * 9, arm)
    | group("FRCarrier", X * 21, new)
    | heads("A", X * 21)
    | group("FRAHub", X * 47, hub)
)
render(
    S,
    P.l,
    P.top + 24,
    P.w - 14,
    VIEW,
    (0.55, -1, 0.31),
    {
        "FRAServo": "A servo",
        "FRCarrier": "04",
        "FRAHub": "Hub screw",
        "FRAHorn": "Arm up",
    },
    [(A + X * 19, A + X * 11), (A + X * 43, A + X * 28)],
    46,
)
P.at(P.top + VIEW + 36).steps(
    [
        "Carrier 04 goes on FR and RL, 03 on FL and RR.",
        "With A centred, take the nearest spline tooth. The top leans about 5° out, the foot moves in. "
        "The H window faces outward.",
        "Drive the stock hub screw through the Ø10 opening and seat it **now**.",
    ]
)
P.warn("H blocks a straight driver later. For service remove H first.")
P = Panel(RIGHT, T, HALF, h, 2, "Seat hip servo from outside", "FR, KEY 4", "off")
S = (
    group("FRCarrier", col=GHOST)
    | motor("H", Y * 34, bolts=False)
    | group("FRHBolt-1 FRHBolt1 FRHBolt-2 FRHBolt2", Y * 49, bolt)
)
render(
    S,
    P.l,
    P.top + 24,
    P.w - 14,
    VIEW,
    (0.99, -0.63, 0.55),
    {
        "FRCarrier": "04",
        "FRHServo": "H servo",
        "FRHBolt-1": "Lower ear",
        "FRHBolt1": "Upper ear",
    },
    [(U + Y * 14, U - Y * 6)],
    46,
)
P.at(P.top + VIEW + 36).steps(
    [
        "Thread the lead toward the torso. The spline sits low and faces outward.",
        "Clamp both ears as {9.3}, four sets.",
        "Leave a free cable loop where the carrier rotates. Keep it clear of both horns.",
    ]
)
y = T + h + 6
P = Panel(L, y, HALF, h, 3, "Bolt K into the loose thigh", "FR, KEY 5", "off")
S = (
    group("FRThigh", col=new)
    | motor("K", Y * 39, bolts=False)
    | group("FRKBolt1 FRKBolt-1 FRKBolt2 FRKBolt-2", Y * 55, bolt)
)
render(
    S,
    P.l,
    P.top + 24,
    P.w - 14,
    VIEW,
    (0.88, -0.67, 0.31),
    {
        "FRThigh": "05",
        "FRKServo": "K servo",
        "FRKBolt1": "Upper ear",
        "FRKBolt-1": "Lower ear",
    },
    [(K + Y * 22, K - Y * 4)],
    46,
)
P.at(P.top + VIEW + 36).steps(
    [
        "The round hip opening is at the top, rails outside. Keep cowl 06 off.",
        "Shaft near the foot, facing outward. Bolt both tabs to 05 as {9.3}.",
        "Run the knee cable up the inner face. Tie it loosely through the paired slots, clear of the moving joint.",
    ]
)
P = Panel(RIGHT, y, HALF, h, 4, "Hang the thigh on H", "29.36° BACK", "off")
S = (
    group("FRCarrier", col=GHOST)
    | motor("H", col=GHOST)
    | group("FRHHorn", Y * 42, arm)
    | group("FRThigh", Y * 42, new)
    | heads("H", Y * 42)
    | motor("K", Y * 42)
    | group("FRHHub", Y * 65, hub)
)
p = render(
    S,
    P.l,
    P.top + 24,
    P.w - 14,
    VIEW,
    (0.94, -0.6, 0.21),
    {
        "FRHServo": "H servo",
        "FRHHorn": "H arm",
        "FRThigh": "05",
        "FRKServo": "K fitted",
        "FRHHub": "Hub screw",
    },
    [(U + Y * 60, U + Y * 48), (U + Y * 35, U + Y * 4)],
    46,
)
P.at(P.top + VIEW + 36).steps(
    [
        "With H centred, seat the arm fixed behind 05. The knee points to the tail, 36.5 behind the hip.",
        "Check {12.3}, then tighten the original centre screw.",
    ]
)
P.warn("Leave a slack loop above H. The cable must not pull tight, fold into 04 or touch a screw tip.")
end()

# 12 -----------------------------------------------------------------------------------------
start(12, "Fit the shin, set the leg angle", "1:1 TEMPLATE   /   A4")
lw = 296
P = Panel(L, T, lw, 306, 1, "Fold the shin forward", "K 57.24° TO THIGH", "off")
S = (
    group("FRThigh", col=GHOST)
    | motor("K", col=GHOST)
    | group("FRKHorn", Y * 42, arm)
    | group("FRShin", Y * 42, new)
    | heads("K", Y * 42)
    | group("FRKHub", Y * 68, hub)
)
render(
    S,
    P.l,
    P.top + 24,
    P.w - 14,
    194,
    (0.92, -0.73, 0.14),
    {
        "FRThigh": "05",
        "FRKServo": "K servo",
        "FRKHorn": "K arm",
        "FRShin": "07R",
        "FRKHub": "Hub screw",
    },
    [(K + Y * 63, K + Y * 49), (K + Y * 36, K + Y * 3)],
    42,
)
P.at(P.top + 232).steps(
    [
        "07R on both right legs, 07L on both left legs. The foot boss faces outward.",
        "Seat the drilled shin and arm on the centred K spline. From the side the foot centre is below H.",
        "Match {12.3}, then tighten the supplied hub screw.",
    ]
)
y = T + 312
P = Panel(L, y, lw, 240, 2, "Bond the tread", "4 × 10 WIDE, 2 THICK")
render(
    group("FRShin", col=new) | group("FRSole", -Z * 14, rubber),
    P.l,
    y + 24,
    118,
    120,
    (0.42, -1, 0.22),
    pad=2,
)
x, yy = P.l + 206, y + 80
dot(x, yy, 28, new, ink, 1)
c.setStrokeColor(HexColor(ink))
c.setLineWidth(5)
c.arc(x - 31, H - yy - 31, x + 31, H - yy + 31, 208, 124)
dim((x - 28, yy - 36), (x + 28, yy - 36), "Ø16")
dim((x - 32, yy + 46), (x + 32, yy + 46), "Ø20 overall", 10)
P.at(y + 160).steps(
    [
        "Test the adhesive on PETG and rubber offcuts.",
        "Clean the arc. Bond the rubber to the underside only.",
        "Cure fully. All four feet must sit at equal height.",
    ]
)
P.say("**Prove this corner, then repeat for FL, RL, RR.** All four knees bend toward the tail.")
P = Panel(L + lw + 6, T, FULL - lw - 6, 552, 3, "Match the leg at 1:1", "PRINT AT 100%")
p = np.array([P.l + 166.0, P.top + 82.0])
q = p + MM * np.array([-36.48, math.sqrt(74.4**2 - 36.48**2)])
r_ = q + MM * np.array([36.48, math.sqrt(78**2 - 36.48**2)])
for a, b, w_ in [(p, q, 30), (q, r_, 14)]:
    stroke(*a, *b, prev, w_ * MM)
    dot(*a, w_ * MM / 2, prev)
    dot(*b, w_ * MM / 2, prev)
for a, b in [(p, q), (q, r_)]:
    stroke(*a, *b, ink, 1.1)
stroke(*p, *r_, ink, 0.8, (4, 3))
dot(*r_, 10 * MM, white, ink, 1)
for pos in (p, q, r_):
    dot(*pos, 6, white, ink, 1.2)
    stroke(*(pos - [9, 0]), *(pos + [9, 0]), ink, 0.7)
    stroke(*(pos - [0, 9]), *(pos + [0, 9]), ink, 0.7)
for pos, n, dx in [(p, "H", 26), (q, "K", -24), (r_, "Foot", 48)]:
    mid(pos[0] + dx, pos[1] + 4, n, 11)
dim((q[0], P.top + 36), (p[0], P.top + 36), "36.48")
dim((P.l + 8, p[1]), (P.l + 8, q[1]), "64.84")
mid((p[0] + q[0]) / 2 + 17, (p[1] + q[1]) / 2 + 12, "74.4", 10)
mid((q[0] + r_[0]) / 2 + 16, (q[1] + r_[1]) / 2 - 2, "78", 10)
txt(P.r, P.top + 34, "NOSE →", 8, "B", ink, "right")
scale(P.l + 48, P.top + 499)
P.at(P.top + 533).say("Check the 50 mm bar first. Compare joint centres, not the grey widths.")
y = T + 558
P = Panel(L, y, FULL, B - y, 4, "Neutral pose and travel", "HOLD THE ROBOT ON A SUPPORT")
x, yy = P.l + 46, y + 74
stroke(x, y + 32, x, B - 34, steel, 0.8, (3, 3))
stroke(x + 5, y + 34, x - 11, B - 34, ink, 4)
dot(x, yy, 8, white, ink, 1.6)
dot(x, yy, 2.2)
arrow((x + 14, y + 36), (x + 42, y + 36), None, 1.2)
txt(x + 46, y + 39, "Out", 8, "B")
arrow((x - 18, B - 42), (x - 42, B - 42), None, 1.2)
mid(x - 34, B - 49, "In", 8)
txt(x + 14, yy + 4, "5.03°", 11, "B")
txt(P.l, B - 21, "Left leg from the front", 7.8)
txt(P.l, B - 9, "Toes 212 long × ≈178 wide", 7.8, "B")
P.at(y + 24).table(
    [0, 0.18, 0.38, 0.64],
    [
        ["AXIS", "HOME", "LIMITS", "POSITIVE JOG"],
        ["A roll", "−5.03°", "−13° to +7°", "Toe moves outward"],
        ["H hip", "+29.36°", "6° to 46°", "Knee moves back"],
        ["K knee", "+57.24°", "20° to 88°", "Toe folds forward"],
    ],
    P.l + 132,
    None,
    18,
    9,
)
P.say(
    "Set the nearest horn tooth with power disconnected. Trim the small error left over in {14.3}. "
    "Only the carrier hand, shin hand and lead keys change between corners. Never mirror the bend on the rear legs.",
    P.l + 132,
)
P.warn("Never push a geared joint through its travel by hand. Stop if it binds.", P.l + 132)
end()

# 13 -----------------------------------------------------------------------------------------
start(13, "Fit pack, converter, Main, IMU", "INSTALLATION   /   KEEL")
h = 212
built = group("Keel", col=GHOST)
for l in legs:
    built.update(motor("A", q=l, col=GHOST))
P = Panel(L, T, FULL, h, 1, "Strap the pack and converter", "TWO 10 mm STRAPS", "off")
S = (
    built
    | group("Battery", Z * 50, pack)
    | group("pad", Z * 33, arm)
    | group("UBEC", Z * 66, chip)
    | group("strap1 strap-1", Z * 80, rubber)
)
render(
    S,
    P.l,
    P.top + 24,
    318,
    184,
    (0.31, -1, 0.91),
    {
        "Battery": "3S pack",
        "UBEC": "6 V converter",
        "pad": "Soft pad",
        "strap-1": "Rear strap",
        "strap1": "Front strap",
    },
    [((i, 0, 30), (i, 0, 4)) for i in (-40, 40)],
    46,
)
P.at(P.top + 38).steps(
    [
        "Thread one strap through each pair of floor slots, across the keel.",
        "2.5 pad under the pack, thin pad on it, then the converter. Leads point to the tail. Secure both without squeezing.",
        "Insulate sharp edges. Give the converter free air and check its heat under load.",
    ],
    P.l + 328,
)
P.warn(
    "Do not connect the pack. Its plugs, fuse and balance lead must be reachable without pulling on the board.",
    P.l + 328,
)
P = Panel(L, T + h + 6, FULL, h, 2, "Lower Main onto four posts", "4 × M2 × 8", "off")
S = (
    built
    | group("Battery UBEC", col=GHOST)
    | group(deck, Z * 42)
    | group("Main_FR4", Z * 42, pcb)
    | group(screws, Z * 67, hub)
)
render(
    S,
    P.l,
    P.top + 24,
    318,
    184,
    (0.36, -1, 0.77),
    {
        "Main_FR4": "Main",
        "Main_screw0": "Rear screw",
        "Main_screw2": "Front screw",
        "UBEC": "Converter",
    },
    [((a, b, 72), (a, b, 42)) for a in [-18.3, 18.3] for b in [-27.3, 27.3]],
    46,
)
P.at(P.top + 38).steps(
    [
        "Take off board B and the JP1 shunt. Unplug the nose lead. J2 and J5 face the nose, J1 and JP1 the tail.",
        "Lay leads clear of the posts. Start all four {9.4} loosely, then tighten diagonally until the board sits flat.",
        "Solder tails must clear the converter and servos. Check cable slack before the final turn.",
    ],
    P.l + 328,
)
y = T + 2 * h + 12
h = B - y
P = Panel(L, y, HALF, h, 3, "Check IMU, plan front leads", "", "off")
S = (
    group("Keel Battery UBEC FrontShell", col=GHOST)
    | group(deck + screws, col=GHOST)
    | group(CAM, col=chip)
    | group(LEADS, col=hub)
    | group(imu, col=arm)
    | group("Main_J2 Main_J5", col=dark)
)
render(
    S,
    P.l,
    P.top + 22,
    184,
    158,
    (0.55, -0.75, 1.15),
    {"BoardA_PCB": "Board A", "Main_J5": "J5", "Main_J2": "J2", "Main_GY521": "IMU"},
    [],
    26,
    left=("J5", "J2", "IMU", "Board A"),
)
x, yy = P.l + 203, y + 114
box(x - 21, yy - 29, 42, 58, prev, 2)
frame(x - 21, yy - 29, 42, 58, ink, 1, 2)
arrow((x, yy), (x + 46, yy), None, 1.6)
arrow((x, yy), (x, yy - 52), None, 1.6)
dot(x, yy, 5.5, white, ink, 1.2)
dot(x, yy, 1.8)
txt(P.r, yy - 7, "+X nose", 8, "B", ink, "right")
mid(x + 2, yy - 57, "+Y left", 8)
mid(x, yy + 42, "+Z out of page", 8)
P.at(y + 188).steps(
    [
        "IMU arrows: X to the nose, Y to the left side, chip up. Refit board B as {8.1}. Nothing may touch its underside.",
        "Both front leads run through the front window of keel 01, over the pack and up the front edge of Main.",
        "Nose lead to J2, 4-way. Camera lead to J5, 5-way. Neither plug fits the wrong socket. Plug them in {14.1}.",
    ]
)
P.warn("IMU parts must stay below 8 above Main. If the module cannot sit flat, fix that before powering legs.")
P = Panel(RIGHT, y, HALF, h, 4, "Plug in the legs", "NOSE →", "off")
for i, (lab, ports, axis) in enumerate(
    [
        ("Rear left", "16 17 18", "RL"),
        ("Front left", "10 11 12", "FL"),
        ("Rear right", "19 20 21", "RR"),
        ("Front right", "13 14 15", "FR"),
    ]
):
    x = P.l + 132 * (i % 2)
    yy = y + 38 + 66 * (i // 2)
    txt(x, yy, lab, 9, "B")
    for j, k in enumerate(ports.split()):
        tile(x + j * 42, yy + 8, 38, 34, "J" + k, axis + " " + "AHK"[j], [ink, dark, white][j], 10)
        frame(x + j * 42, yy + 8, 38, 34, ink, 1, 2)
P.at(y + 182).steps(
    [
        "Match port and signal end to {8.3}.",
        "Group leads by corner. Leave a free loop at roll, hip and knee. Tie only the fixed spans.",
        "Keep I²C and servo wires apart.",
        "Before jogging, on USB only, tilt the body and send **?** each time.",
    ]
)
stroke(P.l, P.y - 4, P.r, P.y - 4, line)
P.y += 9
for a, b in [("Left side raised", "roll goes positive"), ("Nose raised", "pitch goes negative")]:
    txt(P.l, P.y, a, 8.6, "B")
    arrow((P.l + 78, P.y - 3), (P.l + 98, P.y - 3), None, 1.2)
    txt(P.l + 104, P.y, b, 8.6)
    P.y += 14
end()

# 14 -----------------------------------------------------------------------------------------
start(14, "Fit the ends, calibrate 12 joints", "ENDS   /   COMMISSIONING")
P = Panel(L, T, FULL, 200, 1, "Camera board A and range sensor", "10 + 11 + NOSE", "off")
S = (
    group("Keel", col=GHOST)
    | group("FrontShell", X * 18, new)
    | group(CAM, X * 45)
    | group("FrontInsert", X * 62, mot)
    | group(N, X * 80)
)
render(
    S,
    P.l,
    P.top + 22,
    316,
    174,
    (0.68, -1, 0.47),
    {
        "Keel": "01",
        "FrontShell": "10",
        "BoardA_PCB": "Board A",
        "FrontInsert": "11",
        "Nose_FR4": "Nose",
    },
    [],
    30,
)
P.at(P.top + 36).steps(
    [
        "Fix the camera to its shield with 1.0 foam tape, ribbon folded up. Stick 0.5 foam on the four posts of 11 and "
        "2.5 foam on the bar of 10.",
        "Push the four single sockets onto board A: **J5.1** 5V, **J5.2** GND, **J5.3** GPIO42, **J5.4** GPIO1. J5.5 stays "
        "empty. Tape each socket.",
        "Lay the nose lead over the right top corner of board A. Slide both into 10, plugs first. Tie both leads to the bar.",
        "Close 11 on 10 with thin film. Its posts press the USB shells and the module shield. No tie on board A.",
        "Feed both plugs through the keel window, then into J2 and J5. Hold Nose with 0.25 tape.",
    ],
    P.l + 326,
)
y = T + 206
P = Panel(L, y, FULL, 140, 2, "Tape solid faces only", "FRONT VIEWS")
for i, (t, u) in enumerate([("10 to keel", "2.0 perimeter pads"), ("PCB back to 11", "0.25 strips"), ("Rear 10 and 12", "Thin bond film")]):
    x = P.l + 104 * i
    if i == 0:
        box(x + 18, y + 25, 56, 82, prev, 13)
        frame(x + 18, y + 25, 56, 82, ink, 1, 13)
        box(x + 24, y + 31, 44, 70, white, 10)
        frame(x + 24, y + 31, 44, 70, ink, 0.6, 10)
        for v in [25.5, 101]:
            box(x + 33, y + v, 26, 5.4)
        for v in [40, 80]:
            for a in [18.5, 68]:
                box(x + a, y + v, 5.4, 12)
        mid(x + 46, y + 69, "OPEN", 8)
    if i == 1:
        box(x + 18, y + 25, 56, 82, light, 3)
        frame(x + 18, y + 25, 56, 82, ink, 1, 3)
        for v in [31, 94]:
            box(x + 23, y + v, 46, 6.5)
        for j in range(4):
            dot(x + 34 + j * 8, y + 84, 2.2, white, ink)
        mid(x + 46, y + 65, "BACK", 8)
    if i == 2:
        render(
            group("RearShell", col=new) | group("RearInsert", -X * 24, mot),
            x + 2,
            y + 24,
            92,
            84,
            (-0.81, 1, 0.55),
            pad=1,
        )
    mid(x + 46, y + 120, t, 8.4)
    mid(x + 46, y + 131, u, 7.8, ink, "R")
P.at(y + 34).steps(
    [
        "Black marks are tape zones. Check real contact with the keel. Leave the wire opening clear.",
        "Fit rear insert 12. Run the button leads through the rear opening before attaching the switch, or fix the "
        "button outside.",
        "Cell alarm and XT60 stay reachable. Cure before moving.",
    ],
    P.l + 326,
)
y += 146
P = Panel(L, y, FULL, B - y, 3, "Calibrate on a stand", "LEVEL BODY, LINKS SUPPORTED, SETUP AS 9.1", "usb bench open")
rows = [["PORT", "JOINT", "KEY", "SIGN*", "FINAL ±", "MID µs", "µs / °", "OK"]]
for i, r0 in enumerate(sv):
    rows.append(
        [
            f"J{i + 10}",
            r0["corner"] + " " + r0["axis"],
            r0["key"],
            "+" if r0["assumed_sign"] == "1" else "−",
            "",
            "",
            "",
            "",
        ]
    )
cols = [0, 0.12, 0.25, 0.35, 0.46, 0.62, 0.78, 0.93]
tw, th = 312, 27
P.at(y + 26).table(cols, rows, P.l, tw, th, 9, (0, 1, 2))
for i in range(12):
    yy = y + 26 + th * (i + 1)
    for k, (key, label) in enumerate(
        [
            ("sign", "Final sign (+ or -)"),
            ("mid", "Midpoint in microseconds"),
            ("scale", "Microseconds per degree"),
            ("passed", "Calibration checked"),
        ]
    ):
        x = P.l + tw * cols[4 + k]
        if k < 3:
            box(x + 2, yy + 3, tw * 0.16 - 6, th - 6, white)
            frame(x + 2, yy + 3, tw * 0.16 - 6, th - 6, steel, 0.6)
            field(x + 3, yy + 3.6, tw * 0.16 - 8, th - 7, f"J{i + 10}_{key}", f"J{i + 10} {label}")
        else:
            box(x + 4, yy + 8, 11, 11, white)
            frame(x + 4, yy + 8, 11, 11, ink, 0.9)
            field(x + 4.5, yy + 8.5, 10, 10, f"J{i + 10}_{key}", f"J{i + 10} {label}", True)
x = P.l + tw + 10
keys(x, y + 27, [("x", "Off"), ("Key", "Select"), ("=", "Centre"), ("+", "+2°"), ("−", "−2°"), ("x", "Off")], 27, 11, 20)
P.at(y + 76).steps(
    [
        "One key at a time. Check **+** against {12.4}. If reversed, change that signum entry.",
        "Power off, index the horn to the nearest tooth, inspect the hardware.",
        "Adjust mid in small steps until the leg matches {12.3}.",
        "New scaleUS = old scaleUS × commanded ÷ measured travel. A 6° jog that measures 5° gives "
        "10 × 6/5 = 12 µs/°.",
        "Check both limits: mid + signum × (limit − home) × scaleUS. Stay inside 1000–2000 µs and the real free travel.",
        "Reflash after edits and repeat the checks.",
    ],
    x,
)
P.say(
    "* Starting signum. Start with mid = 1500 µs, scaleUS = 10 µs/°. Arrays run J10 to J21. Edit "
    "firmware/sarama/sarama.ino.",
    x,
)
P.warn(
    "No battery. Servo supply off while flashing. Keep both flags false. Never trim a joint past a hard stop. "
    "Support the body before **x**.",
    x,
)
end()

# 15 -----------------------------------------------------------------------------------------
start(15, "First stand, first walk, covers", "COMMISSIONING   /   ENCLOSURE")
P = Panel(L, T, FULL, 232, 1, "Stand and walk in the air", "SETUP AS 9.1", "usb bench open")
S = group(
    [k for k in robot if k != "Hood" and not k.endswith(("Cowl", "Blade"))]
)
p = render(S, P.l + 4, P.top + 26, 250, 132, (0.12, -1, 0.16), pad=2)
a, b = p((0, -38, -14))
floor = P.top + 172
box(a - 30, b + 2, 60, 6)
box(a - 14, b + 8, 28, floor - b - 12, prev)
frame(a - 14, b + 8, 28, floor - b - 12, ink, 0.8)
box(a - 40, floor - 5, 80, 5)
stroke(P.l, floor, P.l + 258, floor, ink, 1)
call(P.l, floor - 8, a - 13, floor - 14, "Rigid stand")
call(P.l + 256, floor - 8, *p((83, -61, -121)), "Feet free", "right")
keys(
    P.l + 2,
    P.top + 184,
    [("x", "Off"), ("s", "Stand"), ("1 s", "Wait"), ("p", "Body orbit"), ("3 s", "Back to stand"), ("x", "Off")],
    34,
    10.5,
    20,
)
P.at(P.top + 36).steps(
    [
        "All 12 checks passed? Set CALIBRATED=true. Leave TINY_HOP=false. Reflash on USB only, JP1 off.",
        "Support the body, all legs free. Enable the fused bench supply.",
        "Send **s** only when clear. All joints drive straight to home. Check symmetry and rail voltage.",
        "Wait at least 1 s in stand. Send **p** to test body motion. Repeat with **w**.",
        "Check current, ripple, cables, IMU, heat and any resets.",
    ],
    P.l + 270,
)
P.warn("Stop at once if a joint binds. Stand times out after 15 s. The body can fall when PWM stops.", P.l + 270)
y = T + 238
P = Panel(L, y, FULL, 118, 2, "Walk on a level mat, slack tether", "KEEP 1.5 m CLEAR", "pack fit")
P.steps(
    [
        "Bench run passed? Remove USB and bench power. Fit JP1. Check polarity, all fuses and cell alarm.",
        "Switch off, connect the 3S pack, switch on. Boot level and still.",
        "Tap and release J4 to stand. Wait 1 s. Tap again for the best slow preset. A press during motion stops pulses.",
    ],
    P.l,
    262,
)
P.at(y + 31).steps(
    [
        "Support the body before disconnecting. Disconnect before fitting covers, then check motion again.",
        "Use fast modes only after repeated stable slow trials and load measurements.",
    ],
    P.l + 276,
    first=4,
)
P.warn(
    "A press while standing can start motion. Keep the fused disconnect within reach. Never rely on software alone.",
    P.l + 276,
)
y += 124
P = Panel(L, y, FULL, B - y, 3, "Fit covers, check clearance", "REMOVABLE BONDING", "off")
S = (
    group(list(robot), col=GHOST)
    | group("Hood", Z * 60, new)
    | group("RearBlade", (0, -62, 0), new)
    | group("FrontBlade", (0, 62, 0), new)
)
for f in legs:
    S.update(group(f + "Cowl", (0, 66 if f[1] == "L" else -66, 0), new))
render(
    S,
    P.l,
    y + 22,
    312,
    282,
    (0.52, -1, 0.5),
    {
        "Hood": "08",
        "RearBlade": "09",
        "FRCowl": "06",
        "RRCowl": "06",
    },
    [(Z * 110, Z * 62)],
    18,
)
for i, (name, thick, qty, s_) in enumerate(
    [
        ("06 cowl", "0.5 foam on both rails", "×4", "Clear of screws and slots."),
        ("08 hood", "0.5 tape on the two rail lips", "×1", "Vents, antenna, USB stay open."),
        ("09 blade", "0.30 tape on the lower side walls", "×2", "Clear of wires and openings."),
    ]
):
    x, yy = P.l + 326, y + 34 + 66 * i
    box(x, yy, 74, 9, new, 3)
    frame(x, yy, 74, 9, ink, 0.8, 3)
    box(x, yy + 24, 74, 10, light)
    frame(x, yy + 24, 74, 10, ink, 0.8)
    if i == 0:
        for j in (12, 50):
            box(x + j, yy + 15, 12, 9, light)
            frame(x + j, yy + 15, 12, 9, ink, 0.8)
            box(x + j, yy + 9, 12, 6)
    else:
        for j in (8, 50):
            box(x + j, yy + 9, 16, 15)
    callout(x + 84, yy + 4, name, "left")
    txt(P.r, yy + 7, qty, 9, "B", ink, "right")
    txt(x + 84, yy + 21, thick, 8, "B")
    txt(x + 84, yy + 32, s_, 8)
    if i:
        stroke(x, yy - 16, P.r, yy - 16, line)
P.at(y + 244).say(
    "Let adhesive cure fully. Repeat the suspended clearance check, then a slow walk. Recheck every screw after the "
    "first run and the first hour. The roll ear and horn screws and the lower hip and knee ear screws sit behind the next link, so take it off to reach them. White lines at the carrier corners or keel servo screws mean a crack: stop.",
    P.l + 326,
)
P.at(y + 326).warn(
    "No glue on service screws, joints, battery, electronics or optical windows. Take the hood off for service. Before "
    "each closure inspect IMU, antenna and plug clearance. Keep inspection and charging access."
)
end()

# 16 -----------------------------------------------------------------------------------------
start(16, "Learn, commands, faults", "OPERATION   /   SERVICE")
P = Panel(L, T, FULL, 200, 1, "Set up a floor-learning lane", "SIX SLOW PRESETS SCORED ON DISTANCE, TILT, YAW")
x, y = P.l, P.top + 26
frame(x, y, P.w - 14, 88, ink, 0.8)
render(robot, x + 14, y + 12, 118, 64, (0, 0, 1), pad=0, pixels=4.2)
wall = P.r - 22
box(wall, y + 4, 9, 80)
stroke(x + 130, y + 6, x + 130, y + 82, ink, 1.2, (4, 2))
dim((x + 130, y + 20), (wall, y + 20), "750–1,150 from the optics", -4, 8.6)
arrow((x + 142, y + 46), (x + 270, y + 46), None, 2)
mid(x + 330, y + 49, "Start near 950 mm", 10)
mid(x + 130, y + 99, "Start mark", 8)
mid(wall - 6, y + 99, "Matte wall", 8)
P.at(P.top + 140).steps(
    [
        "Straight, level lane with a clear retreat. Verify the range with a ruler. Same surface, light and sensor "
        "height every time.",
        "Start square to the wall. It needs five fresh readings within 38 mm. Tether slack, disconnect within reach.",
    ],
    P.l,
    262,
)
P.at(P.top + 140).warn(
    "Use a broad matte target. Glass and dark objects can read wrong. Watch the robot throughout. The range sensor "
    "cannot guarantee a stop.",
    P.l + 278,
)
P.say("Board B does the scoring. Run one supervised trial at a time.", P.l + 278)
y = T + 206
P = Panel(L, y, FULL, 140, 2, "Run one trial with J4", "ABOUT 4 s", "pack fit")
for i, (a, b) in enumerate(
    [
        ("Tap", "stand"),
        ("Wait", "1 second"),
        ("Hold ≥0.9 s", "release to learn"),
        ("Walk", "3 seconds"),
        ("Settle", "≈1 second"),
    ]
):
    xx = P.l + i * 110
    tile(xx, y + 26, 96, 30, a, b, ink if i == 2 else white, 9.4)
    frame(xx, y + 26, 96, 30, ink, 1, 2)
    if i:
        arrow((xx - 13, y + 41), (xx - 1, y + 41), None, 1.3)
P.at(y + 74).steps(
    [
        "In stand a short tap runs the best preset so far. During motion a press stops PWM.",
        "Disconnect before repositioning the robot. Repeat from the same mark with cooling breaks.",
        "Compare the best preset after 18–30 accepted trials.",
    ],
    P.l,
    262,
)
P.at(y + 74).steps(
    [
        "Read saved counts with **?** on USB only.",
        "A stale or invalid range, too much yaw or an interrupted trial can block an update.",
        "**~** clears the history. Send it only to reset scores on purpose.",
    ],
    P.l + 276,
    first=4,
)
y += 146
P = Panel(L, y, FULL, 162, 3, "Serial keys", "115200 BAUD, CASE-SENSITIVE, SETUP AS 9.1")
P.at(y + 24).table(
    [0, 0.13, 0.5, 0.63],
    [
        ["KEY", "ACTION", "KEY", "ACTION"],
        ["x  or  !", "Stop pulses", "?", "Read sensors and scores"],
        ["s", "Stand at neutral", "p", "Body orbit and squat"],
        ["w  /  b", "Walk forward / reverse", "l  /  r", "Turn left / right"],
        ["j  /  k", "Step left / right", "q  /  e", "Lean left / right"],
        ["f  /  v", "Fast trot / moving slalom", "a  /  u", "Train once / use best"],
        ["0–9, A, B", "Jog channel, from off", "+  /  -  /  =", "Step up / down / centre"],
        ["g", "Turn to face a person, ≤3 s", "h", "Disabled. Leave it off."],
        ["~", "Erase learning, while off", "", ""],
    ],
    h=12.1,
    size=8.3,
    bold=(0, 2),
)
P.y -= 1
P.say(
    "Start from PWM off. For a gait send **s**, wait 1 s, then the key. It runs about 3 s, wait for stand before the "
    "next. Fast modes return to stand near 12° of sensed tilt. Support the robot before PWM stops.",
    size=8,
)
y += 168
P = Panel(L, y, FULL, B - y, 4, "If a check fails", "REMOVE POWER BEFORE REWIRING")
P.at(y + 24).table(
    [0, 0.21, 0.8],
    [
        ["SYMPTOM", "CHECK FIRST", "SEE"],
        ["No serial output", "USB data cable, correct port, 115200 baud, RST.", "{8.2}"],
        ["IMU 0 or tilt fault", "Level boot, J3 joints, 0x68, X arrow to the nose.", "{7.2} {13.3}"],
        ["ToF 0 or range −1", "J2 plug, wire order, 0x29, liner, five stable samples.", "{6.1} {16.1}"],
        [
            "Jitter, sensor errors",
            "I²C rise time ≤300 ns at 400 kHz. Move motor leads away.",
            "{5.3} {13.4}",
        ],
        ["No movement", "6 V feed, PWM flag, calibration lock, key.", "{7.4} {8.3} {9.1}"],
        ["Wrong motion", "Corner, plug orientation, signum.", "{8.3} {14.3}"],
        ["Buzzing or binding", "Unplug. Horn index, screws, cable loops.", "{9.3} {10.1} {12.3}"],
        ["No camera link", "J5 plug, GPIO42 and GPIO1 swapped, board A running, JP1.", "{8.2} {14.1}"],
        ["Brownout or hot part", "Remove load. Converter, grounds, fuses, pack.", "{7.1} {7.4}"],
        ["Scores do not persist", "Trial validity, serial flash-save warnings.", "{16.2}"],
    ],
    h=15,
    size=8.5,
)
P.y += 1
P.warn(
    "Stop for heat, odour, a swollen cell, damage or a voltage alarm. Never defeat a fuse. Disconnect and inspect "
    "before restarting."
)
end()
c.save()
json.dump(fields, open("build/fields.json", "w"))
