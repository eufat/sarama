# SPDX-License-Identifier: GPL-3.0-only
from drawing import *
import drawing as d

start(
    1,
    "sarama",
    "ASSEMBLY INDEX",
    "Assembly manual   /   All dimensions in millimetres. Only pp. 7 and 23 are full-size templates.",
)
render(
    group(G),
    30,
    89,
    535,
    295,
    (0.69, -1, 0.44),
    {
        "Nose_FR4": "Front / ToF",
        "Hood": "08 hood",
        "FRThigh": "FR thigh",
        "RRShin": "RR shin",
        "RearBlade": "09 blade",
        "FRCowl": "06 cowl",
    },
    pad=72,
)
sub(395, "Build sequence", "SELECT A ROW TO OPEN")
toc = [
    (2, 3, "Identify parts and tools"),
    (4, 5, "Test one servo and print"),
    (6, 7, "Order PCBs and check fit"),
    (8, 10, "Place surface components"),
    (11, 12, "Solder connectors and leads"),
    (13, 14, "Test power and flash ESP32"),
    (15, 16, "Map and centre servos"),
    (17, 18, "Fit screws and drill horns"),
    (19, 20, "Build the shoulders"),
    (21, 23, "Build and align the legs"),
    (24, 26, "Mount boards and route wires"),
    (27, 28, "Calibrate and test movement"),
    (29, 29, "Attach the covers"),
    (30, 30, "Run floor learning trials"),
    (31, 31, "Find a fault"),
    (32, 32, "Order electronic components"),
]
for i, (a, b, t) in enumerate(toc):
    x = 30 + 272 * (i // 8)
    y = 428 + 36 * (i % 8)
    box(x, y, 263, 32, mist if i % 2 == 0 else white)
    txt(x + 8, y + 20, f"{a:02}–{b:02}" if a != b else f"{a:02}", 10, "B", sea)
    txt(x + 61, y + 20, t, 10.1, "B")
    link((x, y, 263, 32), a)
foot(
    "Prototype build. First prove one servo, one power rail and one front-right leg. Keep jumping disabled. No physical unit has been load-tested.",
    True,
)
start(
    2,
    "Identify the assemblies",
    "PARTS MAP",
    "Left and right follow the robot facing forward. FR is front right. The range sensor marks the nose.",
)
base = (
    group("Keel", col=steel)
    | group("Hood", 139 * Z)
    | group(M, 82 * Z)
    | group("Battery", 36 * Z, orange)
    | group("FrontShell", 38 * X)
    | group("FrontInsert", 69 * X, steel)
    | group(N, 103 * X)
    | group("RearShell", -38 * X)
    | group("RearInsert", -65 * X, steel)
    | group("FrontBlade", (0, 39, 9))
    | group("RearBlade", (0, -48, -5))
)
render(
    base,
    28,
    96,
    539,
    323,
    (0.45, -1, 0.59),
    {
        "Keel": "01 keel",
        "Hood": "08 hood",
        "Main_FR4": "Main PCB",
        "RearBlade": "09 blade ×2",
        "FrontShell": "10 end ×2",
        "FrontInsert": "11 front",
        "RearInsert": "12 tail",
        "Nose_FR4": "Nose PCB",
        "Battery": "2S pack",
        "Main_WROOM": "ESP32",
        "Main_GY521": "IMU",
    },
    pad=74,
)
sub(428, "One leg in assembly order", "FR   /   FRONT RIGHT")
chain = (
    motor("A", -X * 47)
    | group("FRAHorn", -X * 23, arm)
    | group("FRCarrier", col=steel)
    | motor("H", Y * 20)
    | group("FRHHorn", Y * 41, arm)
    | group("FRThigh", Y * 59)
    | motor("K", Y * 75)
    | group("FRKHorn", Y * 94, arm)
    | group("FRShin", Y * 112, steel)
    | group("FRCowl", Y * 125 + Z * 29)
    | group("FRSole", Y * 112 - Z * 15)
)
render(
    chain,
    30,
    466,
    535,
    194,
    (0.56, -0.34, 0.31),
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
    pad=71,
)
table(
    679,
    [39, 185, 285, 385, 485],
    [
        ["CORNER", "FL", "FR", "RL", "RR"],
        ["Carrier + shin", "03 + 07L", "04 + 07R", "04 + 07L", "03 + 07R"],
    ],
    26,
)
foot(
    "Main bolts directly onto the four keel posts. Its seven onboard regulators supply six servo pairs and one logic rail. Nose fits outside the front insert."
)
start(
    3,
    "Prepare the parts and bench",
    "INVENTORY",
    "Check one set before buying multiples. Exact surface-mount parts are on p. 32.",
)
for i, (S, t) in enumerate(
    [
        (motor("A", bolts=False) | group("FRAHorn", X * 9, arm), "12 × MG90S"),
        (group(DEV + ["Main_socket1", "Main_socket-1"]), "1 × DevKitC V4"),
        (group("Battery", col=orange), "1 × 2S pack"),
        (group("Main_GY521 Main_IMUspacer"), "1 × GY-521"),
    ]
):
    render(S, 32 + i * 135, 104, 123, 87, (0.77, -1, 0.76), pad=1)
    mid(92 + 135 * i, 214, t, 9)
table(
    235,
    [38, 173, 222],
    [
        ["COMPONENT", "QTY", "REQUIRED FIT OR RATING"],
        [
            "MG90S positional",
            "12",
            "180° metal gear, 5 V supply, 3.3 V signal. Single arm + hub screw.",
        ],
        ["ESP32 DevKitC V4", "1", "WROOM-32D/E, 38 pins, no PSRAM. 25.4 row spacing."],
        ["GY-521 / MPU6050", "1", "3.3 V compatible. Maximum 16 × 22. Rigid 3 mm insulator."],
        ["2S LiPo / XT30", "1", "650 mAh nominal. Check 58 × 30 × 15 pack and lead exits."],
        [
            "Battery accessories",
            "1 set",
            "2S balance charger, cell alarm, mating XT30, 5 A inline fuse.",
        ],
        ["Servo hardware", "1 set", "See p. 17. Include 24 washers, 24 nuts and four PCB screws."],
        ["Main + Nose boards", "1 each", "Order on p. 6. Include the manual parts on pp. 11–12."],
        ["Retention", "1 set", "Two 10 mm straps, insulation sheet, 1 mm pack pad and tread."],
        ["Tape and adhesive", "1 set", "0.25 / 0.30 / 0.50 / 2.0 thick. Test on PETG first."],
    ],
    24,
)
sub(493, "Bench checklist")
for i, (t1, t2) in enumerate(
    [
        ("0.4 nozzle, PETG, slicer", "Calipers, deburring tool, file"),
        ("Pin vice, Ø2.1 bit, scrap backing", "M2 drivers, nut tool, tweezers"),
        ("Soldering station, flux, magnifier", "Fume extraction, eye protection"),
        ("Cutters, stripper, heat-shrink", "Reflow access or assembled boards"),
        ("Multimeter, oscilloscope, test loads", "Isolated current-limited DC supply"),
        ("USB data cable, PlatformIO Core", "Support stand and slack tether"),
    ]
):
    check(37, 548 + i * 31, t1)
    check(302, 548 + i * 31, t2)
foot(
    "Leave the battery disconnected at the bench. Use a compatible 2S balance charger away from the robot. Never charge a damaged or swollen pack or leave charging unattended.",
    True,
)
start(
    4,
    "Print the two fit coupons first",
    "PRINT   /   PLATE A",
    "print/A_fit.3mf     •     PETG     •     0.4 nozzle     •     0.16–0.20 layers     •     100% scale",
)
for k in ("00_fit_frame", "00_fit_arm"):
    G[k] = tr.load_mesh("print/" + k + ".stl")
sub(99, "A   Check the case window and ear pitch", "00_fit_frame")
render(group("00_fit_frame", col=steel), 41, 148, 238, 128, (0.23, -0.54, 1), pad=0)
x = 427
y = 209
s = 6.05
box(x - 19 * s, y - 10 * s, 38 * s, 20 * s, prev, 9)
box(x - 11.75 * s, y - 6.45 * s, 23.5 * s, 12.9 * s, white)
for f in [-1, 1]:
    dot(x + f * 13.9 * s, y, 1.175 * s, white)
dim((x - 13.9 * s, y - 68), (x + 13.9 * s, y - 68), "27.8 centres")
mid(x, y + 3, "23.5 × 12.9", 10)
mid(x, y + 78, "Ø2.35 through   × 2", 9)
steps(
    309,
    [
        "Measure the case below the ears. Target 22.8 × 12.2. Feed the cable first.",
        "Seat the ears flat. Two M2 screws must slide through without bending the tabs.",
    ],
)
sub(386, "B   Check the spline stack", "00_fit_arm")
render(group("00_fit_arm", col=steel), 45, 440, 195, 138, (0.6, -0.33, 0.95), pad=1)
box(318, 444, 89, 104, mot, 4)
box(407, 431, 15, 130, steel, 2)
box(422, 469, 34, 42, prev, 3)
box(449, 477, 28, 26, arm, 2)
box(470, 437, 13, 66, arm, 2)
box(483, 429, 23, 46, gold)
box(483, 507, 23, 20, gold)
dim((407, 579), (483, 579), "12.5", 16)
call(325, 416, 410, 435, "Ear plane")
call(553, 416, 483, 449, "Horn face", "right")
call(548, 553, 501, 518, "Test arm", "right")
mid(142, 597, "Ø6.8 hub access", 10)
steps(
    623,
    [
        "Check shaft offset, 5.3 from the case centre. Seat the supplied horn on the spline.",
        "Measure from the ear bearing plane to the horn’s outer face. Target 12.5.",
        "Test the hole transfer and screw bite on the coupon before drilling a leg. See p. 18.",
    ],
)
foot(
    "Stop for a mismatch. Change the corresponding fit parameter in cad/build.py and recheck the assembly. Scaling the whole model changes every screw pitch.",
    True,
)
start(
    5,
    "Slice the six print plates",
    "PRINT   /   PLATES A–F",
    "Use print. Keep the supplied bed orientation. Inspect first layers, bridges and supports before printing.",
)
for i, f in enumerate(sorted(Path("print").glob("*.3mf"))):
    x = 30 + (i % 2) * 273
    y = 98 + i // 2 * 194
    sc = tr.load_scene(f)
    S = {}
    for j, m in enumerate(sc.dump()):
        k = "plate" + str(i) + "_" + str(j)
        G[k] = m
        S.update(group(k, col=[steel, steel, steel, gold, gold, steel][i]))
    sub(y, f.name, f"{len(S)} pcs", x, 262)
    render(S, x + 10, y + 31, 240, 112, (0, -0.55, 1.5), pad=2)
    mid(
        x + 131,
        y + 159,
        [
            "00 frame + arm",
            "01 keel × 1",
            "03 × 2   /   04 × 2",
            "05 × 4   /   07L × 2   /   07R × 2",
            "06 × 4   /   08 × 1   /   09 × 2   /   10 × 2",
            "11 front   /   12 rear",
        ][i],
        9.35,
    )
    mid(
        x + 131,
        y + 175,
        [
            "Both flat",
            "Floor down. Support window roofs.",
            "Broad roll pad down. Support windows.",
            "Flat backs down. Foot bosses up.",
            "Roof and distal end faces down.",
            "Broad flat backs down.",
        ][i],
        9,
        dark,
        "R",
    )
table(
    667,
    [38, 153, 330],
    [
        ["PETG START", "WALLS / SKINS / INFILL", "NOTE"],
        ["01 keel", "8 walls / 4 skins / 40%", "Walls must fill the servo frames."],
        ["05 thigh", "6 walls / 5 skins / 40%", "Rails face up. Deburr slots."],
        ["03, 04, 07L / R", "4 walls / 4 skins / 40%", "Deburr holes and gussets."],
        ["06, 08–12", "3 walls / 15%", "Dry-fit covers before bonding."],
    ],
    16,
)
foot(
    "Count 24 installed prints plus 2 coupons. Reject layer separation, warped posts and cracked ears. Split plates into smaller jobs if needed. Keep all parts at 100%."
)
start(
    6,
    "Order the two boards",
    "PCB FABRICATION",
    "Top views at different scales. Submit the ZIPs in electronics/fab as separate designs.",
)
placement("Main", 210, 242, 3.55, True)
placement("Nose", 481, 242, 10.5, True)
mid(207, 400, "MAIN   /   98 × 74", 11)
mid(481, 400, "NOSE   /   14 × 22", 11)
table(
    422,
    [39, 178, 380],
    [
        ["QUOTE FIELD", "MAIN", "NOSE"],
        ["Fabrication ZIP", "sarama-r0.1-Main-PCBWay.zip", "sarama-r0.1-Nose-PCBWay.zip"],
        ["Construction", "FR-4, 2 layers, 1.6 thick", "FR-4, 2 layers, 1.6 thick"],
        ["Copper / finish", "1 oz¹, lead-free HASL", "1 oz, ENIG preferred"],
        ["Mask / legend", "Green / white, routed profile", "Green / white, routed profile"],
        ["Drills / e-test", "Plated + four Ø2.5 unplated", "Plated only, e-test both boards"],
        ["Standard process", "6/6 mil, 0.35 smallest drill", "6/6 mil, 0.35 smallest drill"],
    ],
    23,
    9.15,
)
steps(
    605,
    [
        "Check the outline and holes in the fabricator preview. Order one first article if available.",
        "For assembled boards, send the matching SMT-BOM, SMT-Centroids-mm and front paste file from assembly/Main or assembly/Nose. Read assembly/Fabricator-notes.txt.",
        "Leave through-holes empty. Approve the pin 1 images and any substitutions first.",
    ],
)
foot(
    "¹ Use 1 oz only for reduced-load validation. Request a 2 oz Main quote and DFM review for higher loads. The two fabrication ZIPs alone buy empty boards."
)
start(
    7,
    "Check the footprints at actual size",
    "1:1 TEMPLATE   /   A4",
    "Print at 100%. Disable “Fit to page”. Measure both bars before comparing real parts.",
)
placement("Main", 214, 264, MM, True)
placement("Nose", 468, 249, MM, True)
dim((214 - 35 * MM, 398), (214 + 35 * MM, 398), "70.0 post centres", 15)
dim((55, 264 - 12 * MM), (55, 264 + 12 * MM), "24.0", -6)
mid(214, 133, "MAIN    /    NOSE TO RIGHT", 10)
mid(468, 196, "NOSE", 10)
mid(468, 307, "14 × 22", 10)
mid(468, 324, "2.00 lead pitch", 9, dark, "R")
scale(98, 463)
dim((481, 373), (481, 373 + MM * 50), "50 mm", -7)
sub(536, "Dry-fit the purchased modules", "POWER OFF")
for i, t in enumerate(
    [
        "All four Ø2.50 holes match the keel pilots. Board lies flat without forcing.",
        "Two 19-pin sockets fit the ESP32. Row spacing 25.40, pitch 2.54.",
        "GY-521 fits a 16 × 22 envelope with its axes aligned as on p. 25.",
        "Check two servo plugs side by side at 2.54 pitch. Test both orientations on p. 15.",
        "Dry-fit one bare DevKitC. The antenna overhangs the notch and USB faces the right side.",
    ]
):
    check(40, 590 + 31 * i, t, 9.45)
foot(
    "Use this page as a comparison gauge only. Keep the original Ø1.70 pilot bores in the keel. The larger 2.50 holes belong to the PCB."
)
start(
    8,
    "Place the main board components",
    "MAIN   /   TOP VIEW",
    "Fit surface parts before headers. The light dot is pin 1. Align the USB end toward the bottom of this page.",
)
placement("Main", 297.5, 296, 5.25)
table(
    513,
    [39, 157, 283, 409],
    [
        ["GROUP", "REFERENCE", "PART", "PACKAGE"],
        ["Regulators", "U1–U7", "AP63205WU-7", "TSOT26, fixed 5 V"],
        ["Inductors", "L1–L7", "4.7 µH", "SWPA5040S"],
        ["Input bypass", "Cx1 / Cx2", "10 µF / 100 nF", "1206 / 0603"],
        ["Bootstrap", "Cx3", "100 nF", "0603"],
        ["Output pair", "Cx4 + Cx5", "22 µF each", "1206"],
        ["Servo signals", "R10–21 / R30–41", "330 Ω / 10 kΩ", "0603"],
        ["Host logic", "R1, R2 / R3 / C1", "2.2 kΩ / 10 kΩ / 100 nF", "0603"],
    ],
    25,
    9.1,
)
foot(
    "x is the rail number, 1–7. For rail 3 fit C31 through C35. Confirm existing sensor pull-ups before fitting R1 and R2. Full part numbers are on p. 32."
)
start(
    9,
    "Inspect all seven regulator stages",
    "MAIN   /   SOLDERING",
    "Top view. Only the selected components are shown. Each light dot marks pin 1.",
)


def crop(n, x, y, w, h, center, s, i):
    subset = [
        "U1 L1 C11 C12 C13 C14 C15 R10 R11 R30 R31",
        "U3 L3 C31 C32 C33 C34 C35 R16 R17 R36 R37",
        "U7 L7 C71 C72 C73 C74 C75",
        "C1 R1 R2 R3",
    ][i].split()
    c.saveState()
    q = c.beginPath()
    q.rect(x, H - y - h, w, h)
    c.clipPath(q, stroke=0)
    placement(n, x + w / 2 - center[0] * s, y + h / 2 - center[1] * s, s, subset=subset)
    c.restoreState()
    frame(x, y, w, h)


for i, (ctr, a, b) in enumerate(
    [
        ((24, -24.6), "Front bank   /   U1", "Same rotation on U5 and U2"),
        ((-24, -19.4), "Rear bank   /   U3", "Same rotation on U6 and U4"),
        ((42.6, -1.45), "Logic supply   /   U7", "Pin 1 points to the upper right"),
        ((-0.7, -11.4), "Under the ESP32", "Install before the socket strips"),
    ]
):
    x = 30 + (i % 2) * 273
    y = 102 + 236 * (i // 2)
    sub(y, a, x=x, w=262)
    crop("Main", x, y + 29, 262, 170, ctr, [9.3, 9.3, 11.7, 11.8][i], i)
    mid(x + 131, y + 217, b, 9.45)
sub(578, "Check the populated board before hand assembly", "77 NOMINAL PLACEMENTS")
steps(
    619,
    [
        "Match U1–U7 to AP63205WU-7. The adjustable AP63200 has different feedback.",
        "Inspect all six leads on each regulator. Reject solder bridges, lifted ends and shifted parts.",
        "Check the two output capacitors at every rail. Leave A1 empty until p. 14.",
    ],
)
foot(
    "R1 and R2 pull up SCL and SDA. Include any pull-ups already fitted to the GY-521. Target 1.5–2.2 kΩ combined per line to 3.3 V. Check timing after connection."
)
start(
    10,
    "Assemble the Nose PCB",
    "NOSE   /   OPTICAL MODULE",
    "Use controlled reflow or a board assembler. The VL53L0X contacts sit under the package.",
)
placement("Nose", 163, 311, 18.8)
sub(110, "U1 pad view", "TOP", 306, 259)
x = 435
y = 203
for i, (u, v, n, *_) in enumerate(data("Nose")["parts"]["U1"]["pads"]):
    a = x + u * 49
    b = y + v * 49
    box(a - 13, b - 13, 26, 26, gold if i == 0 else dark if i != 7 else red, 2)
    mid(a, b + 3.6, str(i + 1), 10, ink if not i else white)
mid(x, 277, "1   AVDDVCSEL       /       8   LEAVE OPEN", 9.15)
steps(
    307,
    [
        "Align pin 1 to the upper-left land. Use ST VL53L0CXV0DH/1.",
        "Fit C1 and C3 at 100 nF, C2 at 4.7 µF. Both resistors are 10 kΩ.",
        "Follow the ST dry reflow profile. Keep the optical liner on. No washing.",
        "Inspect the hidden joints. Keep glue and flux away from both windows.",
    ],
    306,
    260,
    sz=9.45,
)
sub(545, "Cable order before soldering", "4 × 26–28 AWG    /    ≤100 LONG")
S = group("FrontShell", -X * 24) | group("FrontInsert", X * 8, steel) | group(N, X * 36)
render(
    S,
    36,
    582,
    260,
    146,
    (0.85, -1, 0.41),
    {"FrontShell": "10", "FrontInsert": "11", "Nose_FR4": "PCB"},
    [],
    42,
)
steps(
    589,
    [
        "Thread 4 wires out through 10, then 11. Keep the parts loose.",
        "Insert the wires from the rear of Nose J1 and solder on the front. Leave the other ends free until p. 12.",
    ],
    305,
    256,
    sz=9.55,
)
foot(
    "Keep “SARAMA” above the optics. Use four individual wires. The nose pitch is 2.00 and the Main pitch is 2.54. Remove the protective liner before optical testing."
)
start(
    11,
    "Install sockets and servo headers",
    "MAIN   /   THROUGH-HOLE",
    "Top side up. Fit the plastic bodies on top. Solder on the underside. Keep the controller and shunt out.",
)
P = overview(297, 281, 4.58, ["A1", "JP1"] + ["J" + str(i) for i in range(10, 22)])
for u, v in [(-12.7, 2.86), (12.7, 2.86)]:
    a, b = P(u, v)
    frame(a - 6.6, b - 110.5, 13.2, 221, blue, 1.25)
for u, v in [(32.87, -24), (32.87, -2), (32.87, 20), (-32.87, -20), (-32.87, 2), (-32.87, 24)]:
    a, b = P(u, v)
    frame(a - 12, b - 18, 24, 36, hot, 1.4)
call(118, 108, *P(-12.7, -20), "3V3")
call(215, 216, *P(-12.7, -7), "A1 socket", "right", blue)
call(379, 380, *P(12.7, 10), "A1 socket", "left", blue)
call(378, 106, *P(32.87, -24), "2 × 3", "right", hot)
call(555, 388, *P(42.27, 7), "JP1", "right")
mid(297, 427, "USB ↓", 10)
sub(470, "Tack one pin, check square, then finish the row")
for i, (t, lab) in enumerate(
    [
        ("A1   /   Two 1 × 19 sockets", "25.40 between rows"),
        ("J10–J21   /   6 blocks", "Two plugs per 2 × 3"),
        ("JP1   /   1 × 2 male", "Leave shunt OFF"),
    ]
):
    x = 35 + 180 * i
    box(x, 562, 148, 9, sea)
    for j in range([5, 3, 2][i]):
        u = x + 74 + (j - [2, 1, 0.5][i]) * 20
        box(u - 2, 526 if i else 546, 4, 59 if i else 39, steel)
        if i == 0:
            box(u - 9, 512, 18, 50, black)
            box(u - 4, 512, 8, 7, white)
        else:
            box(u - 9, 547, 18, 15, black)
        wire([(u - 6, 571), (u, 581), (u + 6, 571)], steel, 3)
    mid(x + 74, 605, t, 9.45)
    mid(x + 74, 621, lab, 9, dark, "R")
steps(
    645,
    [
        "Use straight 2.54 pitch headers. Fit two 1 × 19 sockets on A1. Use a ≥1 A shunt for JP1.",
        "After soldering, trim tails to ≤1.5 below the board. Inspect J3 pin 4 near the rear post.",
    ],
)
foot(
    "Check for bent pins, solder bridges and exposed wire. The narrow servo blocks use 2.54 pitch. Test two plugs together without forcing them."
)
start(
    12,
    "Wire the battery and signal leads",
    "MAIN   /   HARNESS",
    "All sources disconnected. J1 on Main is the battery input. J1 on Nose carries 3.3 V and I²C.",
)
sub(96, "Fused harness   /   18 AWG", "J1 ON MAIN")
tile(37, 145, 79, 62, "2S LiPo", "XT30")
tile(183, 142, 91, 34, "5 A fuse", col=red)
tile(456, 141, 102, 37, "J1.1    VBAT", col=red)
tile(456, 239, 102, 37, "J1.2    GND")
wire([(116, 159), (183, 159)], red, 3)
wire([(274, 159), (456, 159)], red, 3)
wire([(116, 192), (141, 192), (141, 257), (456, 257)], ink, 3)
wire([(359, 159), (359, 199)], red, 2)
wire([(359, 214), (359, 257)], ink, 2)
for yy in [199, 214]:
    stroke(340, yy, 378, yy, ink, 3)
for yy, col in [(159, red), (257, ink)]:
    dot(359, yy, 4, col)
txt(334, 191, "+", 14, "B", red)
txt(389, 204, "220 µF", 10, "B")
txt(389, 219, "16 V", 10)
mid(232, 195, "Close to pack", 9)
mid(285, 275, "Common ground", 9)
steps(
    297,
    [
        "Connect the fuse in the positive lead. Verify the XT30 polarity with a meter.",
        "Fit the low-ESR capacitor close to Main J1. Stripe to GND. Insulate both leads and anchor the cable to the chassis.",
    ],
)
sub(390, "Wire by signal name", "3V3 ONLY   /   COMMON GROUND")
cols = [red, ink, blue, sea]
for i, t in enumerate(["3V3", "GND", "SCL", "SDA"]):
    yy = 461 + i * 31
    wire([(129, yy), (465, yy)], cols[i], 2)
    for xx in [129, 229, 363, 465]:
        box(xx - 23, yy - 10, 46, 20, cols[i], 3)
        mid(xx, yy + 3.3, t, 9.3, white)
for xx, t in [(129, "Nose J1"), (229, "Main J2"), (363, "Main J3"), (465, "GY-521")]:
    mid(xx, 432, t)
mid(
    296,
    574,
    "Nose J1 and Main J2 / J3 read 3V3, GND, SCL, SDA from the square pad. IMU VCC goes to 3V3.",
    9.3,
)
para(
    35,
    593,
    "Feed the free Nose leads through the front window of keel 01 before soldering to Main J2. Support both boards on insulation beside the keel. Keep the wires slack throughout assembly.",
    526,
    9.4,
    12,
    "B",
    sea,
)
sub(619, "J4   /   normally open momentary switch")
tile(48, 654, 110, 36, "BTN   /   IO23")
tile(439, 654, 105, 36, "GND")
stroke(158, 672, 267, 672)
stroke(321, 672, 439, 672)
dot(267, 672, 4, ink)
dot(321, 672, 4, ink)
stroke(267, 672, 317, 653, ink, 2.4)
para(
    35,
    713,
    "J4 goes to the external rear button. Keep it clear of moving parts. Connect the short IMU leads to J3 and strap AD0 to GND on the GY-521.",
    522,
    9.5,
    12,
)
foot(
    "The pack needs an external cell alarm and fuse. There is no reverse-polarity protection, cell cutoff or onboard charger. First connect the pack in step 28B.",
    True,
)
start(
    13,
    "Test the seven power outputs",
    "BENCH   /   MAIN ONLY",
    "Remove the ESP32 and JP1 shunt. Disconnect USB, battery and every servo. All seven converters start together.",
)
P = overview(297, 294, 4.95, ["J1", "JP1"] + ["J" + str(j) for j in range(10, 22)])
for i, (r, n) in enumerate(
    [("J10", 1), ("J13", 2), ("J16", 3), ("J19", 4), ("J12", 5), ("J18", 6), ("JP1", 7)]
):
    u, v = padat(r, 1 if n != 7 else 0)
    a, b = P(u, v)
    dot(a, b, 4, red, white)
    if n == 7:
        call(559, 430, a, b, "V7", "right", red)
    elif u < 0:
        call(42, b - 10, a, b, "V" + str(n), "left", red)
    else:
        call(552, b - 10, a, b, "V" + str(n), "right", red)
call(88, 490, *P(*padat("J1", 1)), "Black probe")
call(266, 489, *P(*padat("J1")), "Fused +7.4 V", "left", red)
tile(233, 249, 128, 54, "4.85–5.15 V", "DC volts", sea)
sub(518, "Measure to J1 ground", "DOTS   /   +5 V OUTPUT")
steps(
    558,
    [
        "Power off. Check VBAT to ground, each rail to ground and rail-to-rail for persistent shorts.",
        "Apply a current-limited, fused 7.4 V bench source. Start low. Stop for excessive current or heat.",
        "Probe the centre pin at each marked servo block. Measure V7 on the square side of JP1.",
        "Record each voltage. Apply a 0.5 A test load to one rail at a time. Check droop and heating. Disconnect the supply before changing connections.",
    ],
    sz=9.75,
)
for i in range(7):
    x = 31 + i * 77
    txt(x, 726, "V" + str(i + 1), 9.5, "B", sea)
    stroke(x + 17, 728, x + 65, 728, steel)
foot(
    "Never parallel rails. A 5 A fuse does not qualify the board for simultaneous motor stalls. Stop for a short, ripple, overheating or any unloaded rail outside the stated range.",
    True,
)
start(
    14,
    "Flash the controller and test sensors",
    "BENCH   /   USB ONLY",
    "Leave all servo plugs out. J1 unpowered. Remove JP1. Support the connected sensor assemblies on insulation.",
)
S = (
    group(deck, col=prev)
    | group("Main_FR4", col=sea)
    | group(DEV, Z * 27)
    | group("Main_socket-1 Main_socket1", col=ink)
)
render(
    S,
    31,
    93,
    533,
    226,
    (0.34, -1, 0.94),
    {
        "Main_WROOM": "Antenna",
        "Main_USB": "USB",
        "Main_socket-1": "A1 socket",
        "Main_JP1": "JP1 open",
    },
    [(np.array([a, 6, 46]), np.array([a, 6, 22])) for a in [-12.7, 12.7]],
    75,
)
steps(
    335,
    [
        "Align 3V3 to the square pad. Antenna over the notch, USB toward the right side. Seat both 19-pin rows evenly. Use an ESP32-WROOM-32D/E.",
        "Keep the IMU level and still. Uncover the nose optics without touching the windows. Connect a USB data cable. Leave CALIBRATED and TINY_HOP false.",
    ],
    sz=9.65,
)
sub(438, "Install PlatformIO Core. Open a terminal in firmware/", "LINK ON p. 32")
for i, (cmd, t) in enumerate(
    [
        ("pio run", "Build"),
        ("pio run -t upload", "Flash over USB"),
        ("pio device monitor -b 115200", "Open serial monitor"),
    ]
):
    y = 481 + i * 32
    txt(42, y + 10, t, 9.8, "B", sea)
    box(195, y - 6, 365, 25, mist)
    txt(207, y + 10, cmd, 10, "M")
box(30, 582, 535, 36, ink, 3)
txt(43, 605, "PWM 1 IMU 1 ToF 1 calibrated 0. x off. ? status.", 10.7, "M", white)
steps(
    637,
    [
        "Press EN to restart if the boot message was missed. Send ? to read roll, pitch and range.",
        "Check IMU 0x68 and Nose 0x29. Move a matte target in front of the sensor. Range should change. Check 3.3 V and wiring if either flag is zero.",
    ],
    first=3,
    sz=9.6,
)
foot(
    "USB powers the ESP32 in this step. Remove JP1 before USB and disconnect USB before fitting JP1. Never feed USB and external 5 V into the DevKit together.",
    True,
)
start(
    15,
    "Label every servo lead",
    "MAIN   /   CHANNEL MAP",
    "Top view. Nose to the right. Square pad S is signal, centre + is 5 V, G is ground. Match the pins, not just wire colours.",
)
P = overview(297, 252, 4.21, ["J" + str(i) for i in range(10, 22)], True)
for side in [-1, 1]:
    for i, lab in enumerate(["S", "+", "G"]):
        pos = padat("J10" if side == 1 else "J16", i)
        u, v = P(*pos)
        col = [sea, red, ink][i]
        tx = 518 if side == 1 else 74
        ty = 209 + side * (i - 1) * 34
        stroke(u, v, tx, ty, col, 1)
        tag(tx, ty, lab, col)
for x, y, t in [(190, 112, "RL"), (401, 112, "FL"), (190, 418, "RR"), (401, 418, "FR")]:
    mid(x, y, t, 10)
mid(298, 222, "LEFT SIDE", 10)
mid(298, 305, "RIGHT SIDE", 10)
mid(297, 263, "NOSE →", 11, sea)
table(
    436,
    [39, 115, 192, 258, 328, 388, 460],
    [["PORT", "JOINT", "KEY", "GPIO", "RAIL", "SIGN¹", "SIGNAL END"]]
    + [
        [
            f"J{10+i}",
            r["corner"] + "   " + r["axis"],
            r["key"],
            r["GPIO"],
            "V" + r["rail"],
            "+" if r["assumed_sign"] == "1" else "−",
            "Top" if i < 6 else "Bottom",
        ]
        for i, r in enumerate(sv)
    ],
    22.5,
    9.2,
)
foot(
    "¹ Starting firmware sign. Verify each servo. Label the cable at both ends with the joint and key. Channel keys A and B are uppercase. The A axis means shoulder roll."
)
start(
    16,
    "Centre one servo at a time",
    "BENCH   /   JOG MODE",
    "Start with the front-right roll servo, J13, key 3. Keep the output shaft bare and the case secured.",
)
sub(98, "Power states", "CHANGE CONNECTIONS WITH ALL POWER OFF")
table(
    132,
    [38, 175, 270, 380, 476],
    [
        ["STATE", "USB", "MAIN J1", "JP1", "SERVO"],
        ["Flash / sensor test", "Connected", "Off", "Removed", "None"],
        ["Serial jog or test", "Connected", "Bench 7.4 V¹", "Removed", "Test joint"],
        ["Untethered", "Unplugged", "Fused pack", "Fitted", "Calibrated"],
    ],
    25,
    9.2,
)
tile(35, 260, 90, 40, "USB", "data + logic")
tile(189, 260, 90, 40, "ESP32", "A1", sea)
arrow((127, 280), (185, 280))
tile(351, 260, 75, 40, "JP1", "OPEN", red)
stroke(280, 280, 330, 280, red, 1)
stroke(333, 273, 345, 287, red, 2)
stroke(333, 287, 345, 273, red, 2)
tile(35, 335, 124, 40, "Fused supply", "7.4 V to J1")
tile(208, 335, 112, 40, "V1–V6", "servo supply", sea)
tile(396, 335, 159, 40, "One motor", "S  /  +5 V  /  G")
arrow((161, 355), (204, 355))
arrow((322, 355), (392, 355))
wire([(234, 300), (234, 318), (470, 318), (470, 331)], sea, 1.5)
mid(357, 313, "PWM", 8.6, sea)
steps(
    399,
    [
        "¹ Use an isolated, current-limited bench supply. Verify JP1 is open. Main supplies share ground. No battery. Keep USB as the only DevKit power source.",
        "Boot the ESP32 first. Enable J1. Select the servo from PWM off. Selection starts pulses.",
    ],
    sz=9.55,
)
sub(491, "Send single characters", "115200 BAUD   /   JOG TIMEOUT 8 s")
bread(37, 533, ["x", "3", "=", "+", "−", "x"], 70)
mid(
    294,
    587,
    "Off      /      Select FR A      /      Centre      /      +2°      /      Back 2°      /      Off",
    9.4,
)
steps(
    612,
    [
        "Send the ordinary minus key (-) to step back. Use = to return to centre. Repeat with the corresponding key for each lead.",
        "Send x. Turn off J1, unplug USB and verify power is gone before fitting or removing any arm. Keep the centred shaft still.",
    ],
    first=3,
    sz=9.7,
)
foot(
    "Jog can drive a motor even while CALIBRATED is false. A stopped PWM signal does not isolate power. Keep hands clear. Disconnect power before changing plugs or horns.",
    True,
)
start(
    17,
    "Sort the screws before assembly",
    "FASTENERS   /   CROSS-SECTIONS",
    "Measure length from the underside of the head. Thread lines identify screw shafts. See each section for stack order.",
)


def screw(x, y, s, l, head=1.8):
    box(x - head * s, y - 1.9 * s, head * s, 3.8 * s, orange, 2)
    box(x, y - s, s * l, 2 * s, "#DA7436")
    for i in np.arange(0.28, l - 0.24, 0.45):
        stroke(x + i * s, y - s, x + (i + 0.28) * s, y + s, "#9F411C", 0.45)


def slab(x, y, w, h, g, col):
    for n in (-1, 1):
        box(x, y + n * (g + h) / 2 - h / 2, w, h, col)


sub(98, "A   Servo ears   /   24 sets", "M2 × 8   +   WASHER   +   NUT")
x = 79
y = 200
s = 23
for a, b, h, g, col in [
    (0, 2.3, 19, 2.05, mot),
    (2.3, 3.2, 29, 2.35, steel),
    (5.5, 0.3, 22, 2.1, arm),
    (5.8, 1.6, 16, 2, mot),
]:
    slab(x + a * s, y, b * s, h, g * s, col)
screw(x, y, s, 8)
dim((x, 263), (x + 8 * s, 263), "8.0", 15)
for xx, v in [(105, "Ear"), (169, "Print"), (231, "Nut")]:
    mid(xx, 142, v, 9.5)
steps(
    152,
    [
        "Head against servo ear. Pass through Ø2.35 in the print.",
        "Fit Ø4.5 washer inside, then nut. Hold the nut while tightening.",
        "Check the 0.6 nominal tip and wire clearance. Do not crush the ear.",
    ],
    300,
    260,
    sz=9.35,
)
sub(305, "B   Main board   /   4 screws", "M2 × 8    /    HEAD ≤ Ø3.8")
slab(79, 408, 1.6 * 20, 28, 50, sea)
slab(111, 408, 9.5 * 20, 37, 34, steel)
box(301, 354, 11, 108, steel)
screw(79, 408, 20, 8)
dim((111, 477), (239, 477), "6.4 engagement", 15)
mid(95, 345, "PCB", 9)
mid(208, 345, "Ø1.70 pilot × 9.5 deep", 9)
steps(
    353,
    [
        "Ø2.50 PCB clearance. No nut. Test the pilot on matching scrap PETG.",
        "Start square. Tighten just enough to seat the board.",
        "If resistance rises abruptly, back out and inspect the pilot.",
    ],
    327,
    235,
    sz=9.25,
)
sub(517, "C   Horn attachment   /   24 short screws", "THREAD-FORMING")
slab(78, 619, 96, 24, 63, steel)
box(174, 568, 54, 102, arm)
screw(78, 619, 30, 5, 1.27)
mid(130, 554, "3.2 print", 9)
mid(202, 554, "Nylon", 9)
dim((174, 694), (228, 694), "1.5–1.8 bite", 16)
steps(
    563,
    [
        "A and H, 16 × M2 × 5. K, 8 × M2 × 6. Shorten each to suit the actual stack.",
        "No screw tip may emerge on the servo side. Check the arm can sit flat.",
        "Reserve the 12 supplied centre screws for the servo splines.",
    ],
    269,
    291,
    sz=9.4,
)
foot(
    "All section views are enlarged. Test the purchased screws in the coupons first. Never substitute an ear bolt for a centre screw or a horn fastener."
)
start(
    18,
    "Transfer the horn holes",
    "HORN PREPARATION",
    "Use the supplied single-arm horns. The printed hub clearance is preformed. The two arm holes must be marked.",
)
sub(96, "A   Mark the real arm", "PRACTISE ON 00_fit_arm")
x = 131
y = 267
s = 10.3
box(x - 7 * s, y - 23 * s + 86, 14 * s, 22 * s, prev, 39)
box(x - 2.6 * s, y - 17.6 * s + 55, 5.2 * s, 18.2 * s, arm, 21)
dot(x, y + 55, 3.5 * s, arm)
dot(x, y + 55, 3.4 * s, white, sea)
for r in [7, 14]:
    yy = y + 55 - r * s
    dot(x, yy, 10.5, white, hot, 2)
    stroke(x - 14, yy, x + 14, yy, hot)
    stroke(x, yy - 14, x, yy + 14, hot)
    stroke(x + 18, yy, x + 108, yy, dark, 0.55)
stroke(x + 40, y + 55, x + 108, y + 55, dark, 0.55)
dim((x + 66, y + 55), (x + 66, y + 55 - 7 * s), "≈7")
dim((x + 105, y + 55), (x + 105, y + 55 - 14 * s), "≈14")
mid(x, 375, "Ø6.8 hub opening", 9.3)
steps(
    156,
    [
        "Centre the nylon hub on the Ø6.8 opening. The socket faces the servo.",
        "Mark two actual holes near 7 and 14 radius. Keep both inside solid material.",
        "Remove the horn. Support the print on scrap. Drill Ø2.1 through the print only.",
        "Deburr both faces. Fit two short screws from the outside into the nylon.",
    ],
    267,
    293,
    sz=9.65,
)
sub(400, "B   Fit each horn on the inside face", "4 × EACH")
for j, (t, part, name, eye, axis) in enumerate(
    [
        ("A", "Carrier", "03 / 04   •   Arm up", (0.7, -1, 0.55), X),
        ("H", "Thigh", "05   •   Arm to knee", (0.83, -0.6, 0.22), Y),
        ("K", "Shin", "07   •   Arm to toe", (0.85, -0.6, 0.22), Y),
    ]
):
    x = 31 + 180 * j
    S = (
        group("FR" + part, col=gold if j != 2 else steel)
        | group("FR" + t + "Horn", -axis * 24, arm)
        | heads(t, axis * 16)
    )
    p = render(S, x, 439, 171, 184, eye, pad=3)
    q = [A, U, K][j]
    arrow(p(q - 21 * axis), p(q - 4 * axis))
    mid(x + 85, 647, name, 9.45)
    mid(x + 85, 668, "2 × M2 × " + ("6" if j == 2 else "5"), 9, sea)
mid(
    297,
    710,
    "Screw heads outside    /    Horn socket toward motor    /    Centre hole stays open",
    9.7,
)
foot(
    "The 7 and 14 radii are examples. Use the actual nylon holes. Do not drill the installed servo. Leave the spline centre screw out until the angle is indexed.",
    True,
)
start(
    19,
    "Install the four roll servos",
    "A   /   KEEL 01",
    "Support the loose wired PCB and nose beside the keel. Feed each servo cable inside first. All shafts sit low.",
)
S = group("Keel", col=prev)
for i, l in enumerate(legs):
    S.update(motor("A", X * (44 if i < 2 else -44), l))
panel(
    96,
    "A   Slide in from each end",
    "4 × MG90S   /   8 EAR SETS",
    S,
    {l + "AServo": l + "   /   " + keys[3 * i] for i, l in enumerate(legs)},
    [
        (np.array([f * 86, a * 29, 5]), np.array([f * 60, a * 29, 5]))
        for f in (1, -1)
        for a in (1, -1)
    ],
    "Front splines face forward. Rear splines face backward. Seat the tabs against the outer end walls. Leave the rectangular centre windows clear for the wiring.",
    (0.68, -1, 0.67),
    72,
    226,
)
S = group("Keel", col=prev) | motor("A", O, "FL") | motor("A", O, "FR", mot, False)
for nm, off, col in [("Bolt", 23, orange), ("W", -20, arm), ("Nut", -30, steel)]:
    S.update(group(["FRA" + nm + i for i in ["1", "-1"]], X * off, col))
panel(
    428,
    "B   Clamp both ears",
    "FR SHOWN    /    M2 × 8",
    S,
    {
        "FRAServo": "FR A",
        "FRABolt1": "Upper screw",
        "FRABolt-1": "Lower screw",
        "FLAServo": "FL A",
        "Keel": "01 keel",
    },
    [(np.array([77, -29, z]), np.array([63, -29, z])) for z in [-8.6, 19.2]],
    "Use the ear stack on p. 17. Fit the washer and nut on the inside of each wall. Hold the nuts and snug the screws evenly. Check all eight tips before installing the pack.",
    (0.95, -0.48, 0.44),
    79,
    196,
)
foot(
    "Check the mounting ears sit flush. Verify all four arm sockets are accessible. Do not glue the horns, servo tabs or splines."
)
start(
    20,
    "Lock the carrier before fitting H",
    "A + H   /   SHOULDERS",
    "Prove the front-right corner first. Use 04 at FR and RL. Use 03 at FL and RR. Servo power off.",
)
S = (
    motor("A")
    | group("FRAHorn", X * 9, arm)
    | group("FRCarrier", X * 21, gold)
    | heads("A", X * 21)
    | group("FRAHub", X * 47, hot)
)
panel(
    99,
    "A   Index the roll arm upward",
    "FR   /   KEY 3",
    S,
    {
        "FRAServo": "A servo",
        "FRCarrier": "04 carrier",
        "FRAHub": "Centre screw",
        "FRAHorn": "Arm up",
    },
    [(A + X * 19, A + X * 11), (A + X * 43, A + X * 28)],
    "With A centred, choose the nearest spline tooth. The top leans about 5° out and the foot moves in. The H window faces outward. Insert the stock hub screw through the Ø6.8 opening and seat it now.",
    (0.55, -1, 0.31),
)
S = (
    group("FRCarrier", col=prev)
    | motor("H", Y * 34, col=steel, bolts=False)
    | group("FRHBolt-1 FRHBolt1", Y * 49, orange)
)
panel(
    425,
    "B   Seat the hip servo from outside",
    "FR   /   KEY 4    /    2 EAR SETS",
    S,
    {
        "FRCarrier": "04 carrier",
        "FRHServo": "H servo",
        "FRHBolt-1": "Lower ear",
        "FRHBolt1": "Upper ear",
    },
    [(U + Y * 14, U - Y * 6)],
    "Thread the lead toward the torso. The spline must be low and face outward. Clamp both ears as on p. 17. Leave a free loop where the carrier rotates. Keep it clear of both horns.",
    (0.99, -0.63, 0.55),
)
foot(
    "Check A’s centre screw before installing H. The hip servo blocks a straight driver. For service remove H first.",
    True,
)
start(
    21,
    "Fit the knee motor and thigh",
    "H + K   /   UPPER LEG",
    "Work with the thigh loose. Its round hip opening goes at the top. Keep the yellow cowl off.",
)
S = (
    group("FRThigh", col=gold)
    | motor("K", Y * 39, bolts=False)
    | group("FRKBolt1 FRKBolt-1", Y * 55, orange)
)
panel(
    96,
    "A   Insert K through the loose thigh",
    "FR   /   KEY 5    /    2 EAR SETS",
    S,
    {
        "FRThigh": "05 thigh",
        "FRKServo": "K motor",
        "FRKBolt1": "Upper ear",
        "FRKBolt-1": "Lower ear",
    },
    [(K + Y * 22, K - Y * 4)],
    "Fit the shaft near the foot, facing outward. Bolt both tabs to 05. Route the knee cable up the inner face. Use the paired slots for a loose tie without trapping the moving joint.",
    (0.88, -0.67, 0.31),
)
upper = group("FRCarrier", col=prev) | motor("H")
S = (
    upper
    | group("FRHHorn", Y * 42, arm)
    | group("FRThigh", Y * 42, gold)
    | heads("H", Y * 42)
    | motor("K", Y * 42)
    | group("FRHHub", Y * 65, hot)
)
panel(
    422,
    "B   Attach 05 to the hip spline",
    "H   /   29.36° BACK",
    S,
    {
        "FRHServo": "H motor",
        "FRHHorn": "H arm",
        "FRThigh": "05 thigh",
        "FRKServo": "K installed",
        "FRHHub": "Centre screw",
    },
    [(U + Y * 60, U + Y * 48), (U + Y * 35, U + Y * 4)],
    "With H centred and power off, seat the arm fixed behind 05. Point the knee toward the tail, 30.4 behind the hip. Check p. 23 before tightening the original centre screw.",
    (0.94, -0.6, 0.21),
)
foot(
    "Make a slack loop above H. The cable must not pull tight, fold into the carrier or touch a screw tip as the thigh swings."
)
start(
    22,
    "Fit the shin and rubber tread",
    "K   /   LOWER LEG",
    "Use 07R on the two right legs and 07L on the two left legs. The raised foot boss faces outward.",
)
lower = group("FRThigh", col=prev) | motor("K")
S = (
    lower
    | group("FRKHorn", Y * 42, arm)
    | group("FRShin", Y * 42, gold)
    | heads("K", Y * 42)
    | group("FRKHub", Y * 68, hot)
)
panel(
    98,
    "A   Fold the shin forward",
    "K   /   57.24° RELATIVE TO THIGH",
    S,
    {
        "FRThigh": "05 thigh",
        "FRKServo": "K servo",
        "FRKHorn": "K arm",
        "FRShin": "07R shin",
        "FRKHub": "Hub screw",
    },
    [(K + Y * 63, K + Y * 49), (K + Y * 36, K + Y * 3)],
    "Seat the pre-drilled shin and arm on the centred K spline. The foot centre should be below H in the side view. Tighten the supplied hub screw. Match the template on p. 23.",
    (0.92, -0.73, 0.14),
    78,
    212,
)
sub(427, "B   Bond the tread on the contact arc", "4 × 8 WIDE    /    1 THICK")
render(
    group("FRShin", col=steel) | group("FRSole", -Z * 14, orange),
    36,
    470,
    188,
    195,
    (0.42, -1, 0.22),
    pad=5,
)
dot(286, 550, 39, steel)
c.setStrokeColor(HexColor(hot))
c.setLineWidth(7)
c.arc(243, H - 593, 329, H - 507, 208, 124)
dim((247, 493), (325, 493), "Ø14")
dim((242, 612), (330, 612), "Ø16 overall", 16)
steps(
    477,
    [
        "Test the adhesive on PETG and rubber offcuts.",
        "Clean the arc. Fit the rubber around the underside only.",
        "Let it cure fully. Check equal height on all four feet.",
    ],
    356,
    209,
    sz=9.45,
)
mid(
    296, 708, "Build one complete corner before repeating the mirrored steps for FL, RL and RR.", 10
)
foot(
    "All four knees bend toward the tail. Do not mirror the bend direction on the rear legs. Only the carrier hand, shin hand and lead keys change."
)
start(
    23,
    "Set the neutral leg geometry",
    "1:1 TEMPLATE   /   A4",
    "Print at 100%. Check the 50 mm bar first. Use this outline in the plane of the leg. Nose points right.",
)
p = np.array([200.0, 165.0])
q = p + MM * np.array([-30.40, math.sqrt(62**2 - 30.4**2)])
r = q + MM * np.array([30.40, math.sqrt(65**2 - 30.4**2)])
for a, b, w in [(p, q, 23), (q, r, 11)]:
    stroke(*a, *b, prev, w * MM)
    dot(*a, w * MM / 2, prev)
    dot(*b, w * MM / 2, prev)
    stroke(*a, *b, ink, 1.1)
c.setDash(4, 3)
stroke(*p, *r, sea, 1)
c.setDash()
for pos, n in [(p, "H"), (q, "K"), (r, "Foot")]:
    dot(*pos, 7, white, sea, 1.3)
    stroke(*(pos - [10, 0]), *(pos + [10, 0]), sea)
    stroke(*(pos - [0, 10]), *(pos + [0, 10]), sea)
    txt(pos[0] + 41, pos[1] + 3, n, 11, "B", ink)
dot(*r, 8 * MM, white, ink, 1)
dot(*r, 2.65, sea)
dim((q[0], 114), (p[0], 114), "30.40")
dim((52, p[1]), (52, q[1]), "54.04")
mid(92, 219, "62", 11)
mid(107, 432, "65", 11)
sub(111, "Roll seen from the front", "A", 295, 268)
x = 425
y = 229
c.setDash(3, 3)
stroke(x, 161, x, 344, steel)
c.setDash()
stroke(x + 6, 161, x - 10, 344, ink, 4)
dot(x, y, 11, white, sea, 2)
dot(x, y, 3, sea)
arrow((450, 173), (493, 173))
mid(477, 162, "Out", 9.5)
arrow((392, 337), (350, 337))
mid(368, 323, "In", 9.5)
mid(477, 249, "5.01°", 13, sea)
mid(431, 371, "Left leg shown   /   front view", 9, dark)
scale(343, 421)
mid(421, 480, "Toe centres at neutral", 10)
mid(421, 502, "166 long   ×   ≈123 wide", 11, sea)
table(
    548,
    [39, 150, 265, 378],
    [
        ["AXIS", "HOME", "LIMITS", "POSITIVE JOG"],
        ["A   roll", "−5.01°", "−13° to +7°", "Toe moves outward"],
        ["H   hip", "+29.36°", "6° to 46°", "Knee moves back"],
        ["K   knee", "+57.24°", "20° to 88°", "Toe folds forward"],
    ],
    29,
)
para(
    34,
    696,
    "Use the joint centres, not the shaded widths. Set the nearest horn tooth with power disconnected. Correct small residual errors using the trim worksheet on p. 27.",
    526,
    10.1,
)
foot(
    "Place the robot on a support before applying power. Do not push a geared joint through its travel by hand. Stop if the mechanism binds.",
    True,
)
start(
    24,
    "Strap the pack and seat Main",
    "INSTALLATION   /   KEEL",
    "Power off. Remove the DevKit and JP1 shunt. Set the loose IMU aside on insulation. Legs omitted for clarity.",
)
built = group("Keel", col=prev)
for l in legs:
    built.update(motor("A", q=l))
S = (
    built
    | group("Battery", Z * 42, orange)
    | group("pad", Z * 23, arm)
    | group("strap1 strap-1", Z * 57, sea)
)
panel(
    96,
    "A   Use the four narrow slots in the floor",
    "01    /    TWO 10 mm STRAPS",
    S,
    {
        "Keel": "01 keel",
        "Battery": "2S pack",
        "pad": "1 mm pad",
        "strap-1": "Rear strap",
        "strap1": "Front strap",
    },
    [((i, 0, 28), (i, 0, 0)) for i in (-26, 26)],
    "Thread each strap through a pair of slots across the keel. Put the soft pad under the pack. Point both leads toward the tail. Secure without squeezing. Cover all sharp edges and the top of the pack with electrical insulation.",
    (0.31, -1, 0.91),
    81,
    205,
)
S = (
    built
    | group("Battery", col=orange)
    | group(deck, Z * 42)
    | group("Main_FR4", Z * 42, sea)
    | group(screws, Z * 67, hot)
)
panel(
    422,
    "B   Lower the PCB onto the four posts",
    "4 × M2 × 8    /    HEAD ≤ Ø3.8",
    S,
    {
        "Main_FR4": "Main",
        "Main_screw0": "Rear screw",
        "Main_screw3": "Front screw",
        "Battery": "Insulated pack",
        "Keel": "Post base",
    },
    [((a, b, 49), (a, b, 16)) for a in [-35, 35] for b in [-12, 12]],
    "Keep the nose cable through the front opening. Lay leads clear of the posts. Align all four holes, start screws loosely, then tighten diagonally until the board sits flat. Verify the J3 solder joint clears the relieved post.",
    (0.36, -1, 0.77),
    79,
    205,
)
foot(
    "Do not connect the pack. Route its plugs, the external fuse and the balance lead where they can be reached without pulling on the board. Check cable slack before tightening.",
    True,
)
start(
    25,
    "Mount the IMU and plug in the legs",
    "INSTALLATION   /   TOP VIEW",
    "Nose to the right. The IMU belongs on the rear tab. Keep the radio antenna over the board notch.",
)
sub(95, "A   Fit the spacer after the four PCB screws", "GY-521    /    16 × 22 MAX")
S = group(deck + screws) | group("Main_GY521", Z * 24, blue) | group("Main_IMUspacer", Z * 12, arm)
render(
    S,
    30,
    132,
    315,
    202,
    (-0.32, -1, 0.8),
    {"Main_GY521": "IMU", "Main_IMUspacer": "Spacer"},
    [((-43.4, 0, 30), (-43.4, 0, 18))],
    57,
)
x = 441
y = 231
box(x - 43, y - 58, 86, 116, blue, 3)
dot(x, y, 7, white)
dot(x, y, 2.5, blue)
arrow((x + 12, y), (527, y))
arrow((x, y - 10), (x, y - 88))
mid(510, 213, "+X nose", 9.3)
mid(475, 148, "+Y left", 9.3)
mid(446, 311, "+Z up from page", 9.2)
steps(
    347,
    [
        "Centre the module 44.35 behind the torso centre. Use a rigid 3 mm insulated spacer. Check the actual sensor axes. The arrow diagram shows the required directions.",
        "Keep it level, clear of the screw heads and the rear wall. Use removable mounting tape on the spacer. Refit the ESP32 as on p. 14.",
    ],
    sz=9.65,
)
sub(439, "B   Plug in each labelled lead", "POWER OFF    /    SEE p. 15")
for i, (lab, ports, axis) in enumerate(
    [
        ("Rear left", "16  17  18", "RL"),
        ("Front left", "10  11  12", "FL"),
        ("Rear right", "19  20  21", "RR"),
        ("Front right", "13  14  15", "FR"),
    ]
):
    x = 38 + 272 * (i % 2)
    y = 487 + 88 * (i // 2)
    txt(x, y + 11, lab, 10, "B", ink)
    for j, k in enumerate(ports.split()):
        tile(
            x + 77 + j * 56, y - 6, 51, 40, "J" + k, axis + "  " + "AHK"[j], sea if j < 2 else blue
        )
steps(
    661,
    [
        "Group leads by corner. Leave a free loop at roll, hip and knee. Tie only the fixed spans.",
        "Separate I²C and servo wires. Before jogging, use USB only and send ? after each tilt. Left side raised gives positive roll. Nose raised gives negative pitch.",
    ],
    first=3,
    sz=9.7,
)
foot(
    "The IMU has 1.65 mm nominal clearance to the rear wall. If your module cannot sit flat with these axes, resolve the fit and axis mapping before powering the legs.",
    True,
)
start(
    26,
    "Mount the end shells and Nose PCB",
    "INSTALLATION   /   10, 11, 12",
    "Dry-fit before bonding. The open side of each 10 shell faces the keel. Keep the rectangular openings clear.",
)
S = (
    group("Keel", col=prev)
    | group("FrontShell", X * 26)
    | group("FrontInsert", X * 51, steel)
    | group(N, X * 78)
)
panel(
    95,
    "A   Fit the range sensor outside the front",
    "10   +   11   +   NOSE",
    S,
    {
        "Keel": "01 keel",
        "FrontShell": "10 nose",
        "FrontInsert": "11 insert",
        "Nose_FR4": "Nose PCB",
    },
    [((180, 0, 8), (161, 0, 8)), ((151, 0, 8), (134, 0, 8)), ((80, 0, 8), (59, 0, 8))],
    "Keep the 4-wire tail through the keel, shell and insert. Align the openings. Bond 11 to 10 with a thin film. Use 0.25 tape on the top and bottom rear margins of the PCB. Keep both optical windows open.",
    (0.68, -1, 0.47),
    73,
    194,
)
sub(404, "B   Place tape on solid faces only", "FRONT VIEWS")
for i, t in enumerate(["10 to keel", "PCB back to 11", "Rear 10 and 12"]):
    x = 38 + 180 * i
    if i == 0:
        box(x + 36, 457, 94, 153, gold, 21)
        box(x + 45, 465, 76, 137, white, 17)
        for y in [457, 602]:
            box(x + 60, y, 46, 8, sea)
        for y in [482, 564]:
            for u in [36, 122]:
                box(x + u, y, 8, 20, sea)
        mid(x + 83, 541, "OPEN", 9.5)
    if i == 1:
        box(x + 35, 458, 96, 151, mot, 4)
        for y in [468, 588]:
            box(x + 42, y, 82, 10, arm)
        for j in range(4):
            dot(x + 62 + j * 14, 565, 3.5, white)
        mid(x + 83, 525, "BACK", 10, white)
    if i == 2:
        render(
            group("RearShell") | group("RearInsert", -X * 24, steel),
            x + 1,
            460,
            166,
            145,
            (-0.81, 1, 0.55),
            pad=2,
        )
    mid(x + 83, 632, t, 10)
    mid(x + 83, 649, ["2.0 perimeter pads", "0.25 strips", "Thin bond film"][i], 9, sea)
para(
    33,
    682,
    "Fit the rear insert 12. Route the button leads through the rear opening before attaching the switch, or secure the button externally. Keep the cell alarm and XT30 reachable. Allow adhesive to cure before movement.",
    526,
    9.9,
)
foot(
    "The perimeter marks indicate tape zones. Check actual contact against the keel. Leave the wire opening clear. Remove the sensor liner once, before measurement."
)
start(
    27,
    "Calibrate each joint on a stand",
    "COMMISSIONING   /   WORKSHEET",
    "Use the serial bench setup on p. 16. No battery. Keep the body level and support the loose links. Keep both flags false.",
)
bread(35, 102, ["x", "Key", "=", "+", "−", "x"], 70)
mid(
    297,
    158,
    "Select one key at a time. Each + or - changes the commanded angle by 2°. Return to centre with =.",
    9.4,
)
rows = [["PORT", "JOINT", "KEY", "SIGN¹", "FINAL ±", "MID µs", "µs / °", "CHECK"]]
for i, r0 in enumerate(sv):
    rows.append(
        [
            "J" + str(i + 10),
            r0["corner"] + "   " + r0["axis"],
            r0["key"],
            "+" if r0["assumed_sign"] == "1" else "−",
            "",
            "",
            "",
            "",
        ]
    )
table(183, [38, 97, 162, 218, 282, 356, 433, 501], rows, 24, 9.5)
for i in range(12):
    frame(513, 214 + 24 * i, 10, 10, sea)
    for a in [282, 356, 433]:
        stroke(a, 226 + 24 * i, a + 46, 226 + 24 * i, steel, 0.55)
mid(
    297,
    516,
    "¹ Initial signum values. Start with mid = 1500 µs and scaleUS = 10 µs/°. Use array order J10 to J21.",
    9.2,
    dark,
)
steps(
    544,
    [
        "Check + direction against p. 23. If reversed, change that signum entry. Inspect hardware with all power off. Index the horn to the nearest tooth first.",
        "Adjust mid in small steps to match the template. New scaleUS = old scaleUS × commanded travel ÷ measured travel. A 6° jog measured at 5° gives 10 × 6/5 = 12 µs/°.",
        "For both travel limits check mid + signum × (limit − home) × scaleUS. Stay inside 1000–2000 µs and the actual free travel. Reflash after edits and repeat the checks.",
    ],
    sz=9.65,
    gap=11,
)
foot(
    "Edit firmware/sarama/sarama.ino. Keep the servo supply off while flashing. Never use software trim to force a joint past a hard stop. Support the body before sending x.",
    True,
)
start(
    28,
    "Test a supported stand and walk",
    "COMMISSIONING   /   FIRST MOTION",
    "After all 12 checks pass, set CALIBRATED=true. Leave TINY_HOP=false. Reflash on USB only with JP1 removed.",
)
S = group(
    [
        n
        for n in G
        if not n.startswith(("00_", "plate")) and n != "Hood" and not n.endswith(("Cowl", "Blade"))
    ]
)
p = render(S, 42, 95, 511, 203, (0.12, -1, 0.16), pad=5)
# Support schematic beneath the centre of the keel
a, b = p((0, -38, -14))
box(a - 39, b + 3, 78, 8, sea)
box(a - 22, b + 11, 44, 288 - b, prev)
box(a - 54, 294, 108, 6, sea)
call(35, 281, a - 8, 281, "Rigid stand")
call(552, 299, *p((83, -61, -118)), "Feet free", "right")
sub(320, "A   Use the serial bench setup on p. 16", "ALL LEGS FREE")
bread(35, 360, ["x", "s", "Wait 1 s", "p", "Stand", "x"], 70)
steps(
    419,
    [
        "Support the body. Enable the fused bench supply. Send s only when clear. All joints drive straight to home. Check symmetry and rail voltage.",
        "From stand wait at least one second. Send p to test body motion. Repeat with w. Check current, ripple, cables, IMU, heat and any resets. Stop immediately for binding.",
    ],
    sz=9.65,
)
sub(525, "B   Move to a level mat with a slack tether", "KEEP 1.5 m CLEAR")
steps(
    571,
    [
        "Remove USB and bench power. Fit JP1. Check pack polarity, 5 A fuse and cell alarm. Connect the 2S pack only after the bench run passes. Boot level and still.",
        "Tap and release J4 to stand. Wait one second. Tap again for the best slow preset. Press during motion to stop pulses. Support the body before disconnecting.",
        "Disconnect before fitting covers. Check motion again after fitting them. Use fast modes only after repeated stable slow trials and load measurements.",
    ],
    sz=9.55,
)
foot(
    "Stand times out after 15 s. The body can fall when PWM stops. A press while standing can start motion. Keep the fused disconnect accessible. Never rely on software alone.",
    True,
)
start(
    29,
    "Fit covers and check clearance",
    "ENCLOSURE   /   POWER OFF",
    "Use removable bonding where shown. Detail views show the tape positions. Keep inspection and charging access.",
)
S = (
    group([k for k in G if not k.startswith(("plate", "00_"))], col=prev)
    | group("Hood", Z * 67, gold)
    | group("RearBlade", (0, -45, 0), gold)
    | group("FrontBlade", (0, 45, 0), gold)
)
for f in legs:
    S.update(group(f + "Cowl", (0, 51 if f[1] == "L" else -51, 0), gold))
render(
    S,
    30,
    98,
    535,
    308,
    (0.52, -1, 0.5),
    {
        "Hood": "08 hood",
        "RearBlade": "09 blade",
        "FRCowl": "06 cowl",
        "RRCowl": "06 cowl",
        "Nose_FR4": "Nose",
    },
    [(Z * 87, Z * 43), ((77, -96, -9), (77, -69, -9)), ((-87, -96, -9), (-87, -69, -9))],
    70,
)
for i, (name, thick) in enumerate(
    [("06   Cowl", "0.5 foam on rails"), ("08   Hood", "0.5 rail tape"), ("09   Blade", "0.30 tape")]
):
    x = 31 + 180 * i
    mid(x + 84, 437, name, 10.2)
    box(x + 12, 465, 143, 16, gold, 4)
    box(x + 12, 512, 143, 17, steel)
    for j in [28, 112]:
        box(x + j, 481, 25, 31, sea)
    if not i:
        box(x + 72, 492, 24, 20, orange, 2)
    mid(x + 84, 551, thick, 9.5, sea)
table(
    574,
    [39, 150, 235],
    [
        ["PART", "QTY", "CONTACT AREA"],
        ["06 cowl", "4", "0.5 foam on both thigh rails. Keep clear of screws and slots."],
        ["08 hood", "1", "Two upper rail lips. Clear vents, antenna and USB access."],
        ["09 blade", "2", "Lower side walls. Leave moving wires and openings clear."],
    ],
    27,
    9.2,
)
para(
    34,
    708,
    "Allow the specified cure time. Repeat the suspended clearance check, then a slow walk. Recheck all screws after the first run.",
    526,
    9.8,
)
foot(
    "No glue on service screws, joints, battery, electronics or optical windows. Remove the hood for service. Inspect the IMU, antenna and plug clearance before each closure."
)
start(
    30,
    "Run a floor-learning trial",
    "OPERATION   /   ESP32",
    "The ESP32 scores six slow walking presets using distance gained, body tilt and yaw. Run one supervised trial at a time.",
)
sub(99, "A   Use the same start mark for each trial", "TOP VIEW   /   SCHEMATIC")
box(45, 140, 502, 147, mist)
render(
    group([k for k in G if not k.startswith(("plate", "00_"))]), 50, 154, 148, 114, (0, 0, 1), pad=1
)
box(506, 144, 11, 139, steel)
for j in range(9):
    stroke(517, 148 + j * 15, 525, 155 + j * 15, steel, 1.5)
stroke(197, 150, 197, 279, sea, 1.5)
dim((197, 176), (506, 176), "750–1,150 from the optics", -7)
arrow((209, 215), (405, 215))
mid(348, 251, "Start near 950 mm", 11, sea)
mid(193, 303, "Start mark", 9)
mid(505, 303, "Matte wall", 9)
steps(
    330,
    [
        "Set a straight, level lane with a clear retreat. Verify the range against a ruler. Use the same surface, lighting and sensor height.",
        "Start square to the wall. The learner needs five fresh readings with a spread of at most 38 mm. Keep the tether slack and the disconnect within reach.",
    ],
    sz=9.7,
)
sub(424, "B   Use J4 on battery power", "ONE TRIAL   /   ABOUT 4 s")
for i, (a, b) in enumerate(
    [
        ("Tap", "Stand"),
        ("Wait", "1 second"),
        ("Hold ≥0.9 s", "Release to learn"),
        ("Walk", "3 seconds"),
        ("Settle", "≈1 second"),
    ]
):
    xx = 31 + i * 109
    tile(xx, 469, 96, 47, a, b, sea if i == 2 else ink)
    if i:
        arrow((xx - 12, 492), (xx - 2, 492))
steps(
    544,
    [
        "From stand, a short tap runs the current best preset. During motion, a press stops PWM. Disconnect before repositioning the robot.",
        "Recheck saved counts with ? in USB-only mode. A stale or invalid range, excessive yaw or an interrupted trial can prevent an update.",
        "Repeat from the same mark with cooling breaks. Compare the best preset after 18–30 accepted trials. Clear history with ~ only when intentionally resetting scores.",
    ],
    sz=9.7,
)
foot(
    "Use a broad matte target. Glass and dark objects can give unreliable readings. Watch the robot throughout. The range sensor cannot guarantee a stop.",
    True,
)
start(
    31,
    "Run commands and isolate faults",
    "SERVICE   /   SERIAL",
    "115200 baud. Commands are case-sensitive. Start in PWM off. For gait commands send s and wait 1 s.",
)
sub(96, "Serial keys", "BENCH POWER AS ON p. 16")
table(
    134,
    [40, 105, 307, 367],
    [
        ["KEY", "ACTION", "KEY", "ACTION"],
        ["x  or  !", "Stop pulses", "?", "Read sensors and scores"],
        ["s", "Stand at neutral", "p", "Body orbit and squat"],
        ["w  /  b", "Walk forward / reverse", "l  /  r", "Turn left / right"],
        ["j  /  k", "Step left / right", "q  /  e", "Lean left / right"],
        ["f  /  v", "Fast trot / moving slalom", "a  /  u", "Train once / use best"],
        ["0–9, A, B", "Jog channel from off", "+  /  -  /  =", "Step up / down / centre"],
        ["~", "Erase learning while off", "h", "Disabled. Leave it off."],
    ],
    26,
)
para(
    33,
    369,
    "Each gait runs for about 3 s. Wait for stand before sending another. Fast modes return to stand near 12° of sensed tilt. Support the robot before PWM stops. Serial commands require access to the USB monitor.",
    525,
    9.6,
    13,
)
sub(416, "If a check fails", "STOP AND REMOVE POWER BEFORE REWIRING")
table(
    451,
    [38, 181, 500],
    [
        ["SYMPTOM", "FIRST CHECK", "PAGE"],
        ["No serial output", "USB data cable, correct port, 115200 baud, EN reset.", "14"],
        ["IMU 0 or tilt fault", "Level boot, J3, AD0 low, 0x68, axis alignment.", "12, 25"],
        ["ToF 0 or range −1", "3V3, J2 order, 0x29, liner, five stable samples.", "10, 30"],
        [
            "Jitter or sensor errors",
            "Inspect I²C rise time ≤300 ns at 400 kHz. Move motor leads.",
            "9, 25",
        ],
        ["No movement", "Check servo rail, PWM flag, calibration lock and key.", "13–16"],
        ["Wrong motion", "Check corner, plug orientation and signum.", "15, 27"],
        ["Buzzing or binding", "Unplug. Inspect horn indexing, screws and cable loops.", "17–23"],
        ["Brownout or hot part", "Remove load. Check J1, grounds, regulator and fuse.", "13, 28"],
        ["Scores do not persist", "Check trial validity and serial flash-save warnings.", "30"],
    ],
    26,
    9.05,
)
foot(
    "Stop for heat, odour, a swollen cell, damage or a voltage alarm. Do not defeat the 5 A fuse. Disconnect and inspect before restarting.",
    True,
)
start(
    32,
    "Order components by part number",
    "BILL OF MATERIALS",
    "Quantities for one complete robot. Use the assembly CSVs for individual designators. Keep the two boards separate.",
)
sub(97, "Main PCB", "77 SMT POSITIONS   /   TOP ONLY")


def bom(n, y):
    rows = [["QTY", "VALUE", "FOOTPRINT", "MANUFACTURER PART NUMBER"]]
    for v in csvs("assembly/" + n + "/SMT-BOM"):
        val = v["Value"].replace("AP63205WU-7", "5 V fixed").replace("VL53L0CXV0DH/1", "VL53L0X")
        val = {
            "330": "330 Ω",
            "10k": "10 kΩ",
            "2k2": "2.2 kΩ",
            "4.7uH": "4.7 µH",
            "4u7 16V": "4.7 µF 16 V",
            "100n 25V": "100 nF ≥25 V",
            "100n 16V": "100 nF ≥16 V",
            "22u 16V": "22 µF 16 V",
            "10u 25V": "10 µF 25 V",
        }.get(val, val)
        rows.append([v["Quantity"], val, v["Package"], v["MPN"]])
    table(y, [39, 85, 219, 340], rows, 22.8, 9.4)


bom("Main", 131)
sub(353, "Nose PCB", "6 SMT POSITIONS   /   TOP ONLY")
bom("Nose", 386)
sub(517, "Manual assembly and test references")
table(
    550,
    [39, 160, 309],
    [
        ["BUY SEPARATELY", "QUANTITY", "SPECIFICATION"],
        ["A1 sockets", "2 × 1-by-19", "2.54 pitch, 8.5 housing height"],
        ["Servo blocks", "6 × 2-by-3", "Straight male, 2.54 pitch"],
        ["JP1 / J4", "1 each", "1-by-2 + ≥1 A shunt / normally open button"],
        ["J1 on Main", "1 set", "18 AWG, XT30, 5 A fuse, 220 µF 16 V low ESR"],
        ["J2, J3, J4 leads", "4 + 4 + 2", "Flexible insulated wire, 26–28 AWG"],
    ],
    22,
    9.05,
)
urls = [
    (
        "DevKitC V4",
        "https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html",
    ),
    ("AP63205", "https://www.diodes.com/datasheet/download/AP63200-AP63201-AP63203-AP63205.pdf"),
    ("VL53L0X", "https://www.st.com/resource/en/datasheet/vl53l0x.pdf"),
    ("PlatformIO", "https://docs.platformio.org/en/latest/core/installation/index.html"),
    ("I²C timing", "https://www.nxp.com/docs/en/user-guide/UM10204.pdf"),
]
for i, (a, u) in enumerate(urls):
    x = 30 + i * 108
    box(x, 702, 103, 29, bg, 2)
    mid(x + 51, 720, a, 9.4, blue)
    c.linkURL(u, (x, H - 731, x + 103, H - 702), relative=0)
foot(
    "Confirm capacitor voltage ratings against the listed part numbers. R1 and R2 on Main depend on the combined pull-up resistance. The two 10 kΩ resistors on Nose are always fitted."
)

c.save()
