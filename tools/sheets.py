# SPDX-License-Identifier: GPL-3.0-only
"""Render the validation record and both editable schematics in the manual's drawing frame."""

import statistics, subprocess, sys
from pathlib import Path
import fitz
import drawing
from drawing import *

drawing.PAGES = 1


def sheet(path, w, h):
    global c
    drawing.W, drawing.H, drawing.R, drawing.pg = w, h, w - L, 0
    c = drawing.c = canvas.Canvas(path, pagesize=(w, h))
    c.setTitle("sarama")
    c.setAuthor("sarama engineering")


def rows(name):
    return list(csv.DictReader(open("reports/" + name + ".csv")))


def report(name):
    return Path("reports/" + name + ".txt").read_text()


def gap(key):
    return min(float(r[key]) for r in sweep)


FULL = R - L
HALF = (FULL - 6) / 2
sheet("docs/sarama-verification.pdf", *A4)
start(1, "Verification record", "ANALYSIS   /   DESIGN LIMITS")
warn(
    L + 7,
    T + 13,
    "Computational checks only. No physical test has been run. Values describe the supplied files. "
    "Repeat after any design change.",
    FULL - 14,
    8.5,
)
y = T + 32
P = Panel(L, y, FULL, 108, 1, "Boards and artwork", "FROM reports/")
data = [["BOARD", "DRC / ERC", "SMT POSITIONS", "MIN. COPPER GAP, mm"]]
for name in ("Main", "Nose"):
    assert "Found 0 DRC violations" in report(name + "-DRC")
    assert "Errors 0  Warnings 0" in report(name + "-ERC")
    block = report("artwork").split(name + " PASS")[1].split(" PASS")[0]
    a = min(float(v) for v in re.findall(r"copper gap \(([\d.]+)", block))
    parts = csv.DictReader(open("assembly/" + name + "/SMT-BOM.csv", encoding="utf-8-sig"))
    data.append([name, "0 / 0", sum(int(r["Quantity"]) for r in parts), f"{a:.4f}"])
P.at(y + 25).table([0, 0.25, 0.5, 0.75], data, h=16, size=8.5)
P.say(
    "Gap is measured between different copper nets. Both drill sets and net islands match the design. "
    "ERC uses project defaults and passive pins. Verify polarity, regulator stability and load on hardware."
)

y += 114
sweep = rows("clearance")
assert len(sweep) == 1372 and gap("min gap") > 0 and gap("PCB gap") > 0
assert report("replay").count("150 frames x 78 group pairs, first hit by pair {}") == 12
P = Panel(L, y, FULL, 138, 2, "Joint sweep and static gaps", "mm")
P.at(y + 25).table(
    [0, 0.25, 0.5, 0.75],
    [
        ["POSES PER LEG", "MOVING GAP", "BOARD GAP", "REPLAYS WITHOUT A HIT"],
        [
            len(sweep) // 4,
            f"{gap('min gap'):.3f}",
            f"{gap('PCB gap'):.3f}",
            "12 modes × 150 frames",
        ],
    ],
    h=16,
    size=8.5,
)
fixed = [
    ("IMU to keel", "Main_GY521 Keel"),
    ("Nose to insert", "Nose_FR4 FrontInsert"),
    ("Main to 6 V converter", "Main_FR4 UBEC"),
]
P.at(P.y - 6).table(
    [0, 0.25, 0.5, 0.75],
    [
        ["FIXED GAP"] + [t.upper() for t, _ in fixed],
        ["Nominal"]
        + [report("clearance").split(k + " ")[1].splitlines()[0].strip() for _, k in fixed],
    ],
    h=16,
    size=8.5,
)
P.say(
    "Moving gaps omit mating horns. Collision tests include them. Inspect contacts within one rigid group. Main "
    "carries a 0.003 mm test offset. Check solder, wiring, fit and flex on a real unit."
)

y += 144
P = Panel(L, y, FULL, 138, 3, "Motion trials", "MuJoCo, 3 s PER RUN, 80 SEEDS PER ROW")
trials = rows("trials")
data = [["GAIT", "LOAD CASE", "MEAN SPEED, mm/s", "PEAK TILT", "FALLS / RUNS"]]
for name, stress in [("walk", 0), ("fast", 0), ("walk", 1), ("fast", 1)]:
    runs = [
        t for t in trials if t["mode"] == name and t["stress"] == str(stress) and int(t["seed"]) >= 0
    ]
    assert len(runs) == 80
    data.append(
        [
            name,
            "Stress" if stress else "Nominal",
            round(statistics.mean(float(t["x_mm"]) for t in runs) / 3, 1),
            f"{max(float(t['peak_tilt_deg']) for t in runs):.2f}°",
            f"{sum(int(t['fall']) for t in runs)} / 80",
        ]
    )
P.at(y + 25).table([0, 0.2, 0.4, 0.62, 0.8], data, h=15.5, size=8.5)
P.say(
    "Servos are modelled at 4.8 V, their weakest rated supply. Stress adds 100 g, actuator delay and a 20% torque reduction. The mass distribution is approximate. "
    "Simulation cannot establish a safe speed."
)

y += 144
P = Panel(L, y, FULL, 174, 4, "Printed part strength", "SAFETY FACTOR = STRENGTH ÷ PEAK STRESS")
data = [["PART, MATERIAL", "SLOW, TARGET 4", "RAPID GAIT", "OVERLOAD, TARGET 3", "STALL", "FATIGUE, TARGET 1"]]
for l in Path("reports/strength.md").read_text().splitlines():
    if re.match(r"\| 0\d", l):
        v = [s.strip().split(" → ")[-1] for s in l.strip("|").split("|")]
        data.append([v[0]] + v[2:7])
assert len(data) == 9
P.at(y + 25).table([0, 0.24, 0.4, 0.53, 0.72, 0.81], data, h=13, size=8.3)
P.say(
    "Linear finite-element estimates with data-sheet strengths. Below 1, expect failure at that load. Fatigue is an "
    "extrapolation to 1e6 cycles. Load cases, material data and limits are in reports/strength.md."
)

y += 180
P = Panel(L, y, FULL, B - y, 5, "Physical checks still required")
P.at(y + 32).steps(
    [
        "Inspect one print and dry-fit one corner. Check the actual horn holes before drilling. Break-test a spare carrier.",
        "Measure the 6 V feeds, the 5 V rail, transients and temperature under load. Confirm the IMU axes.",
        "Use a support and tether. Keep jumping disabled.",
    ]
)
txt(P.l, B - 8, "Reproduce with make verify. Per-pose gaps, routing, copper and trial records are in reports/.", 8.5)
end()
c.save()

# Keep the native vector paths and landscape sheet sizes for the circuit drawings.
for name in ("Main", "Nose"):
    raw = "build/" + name + ".pdf"
    subprocess.run(
        [
            "kicad-cli",
            "sch",
            "export",
            "pdf",
            "-b",
            "-e",
            "--exclude-pdf-property-popups",
            "-o",
            raw,
            f"electronics/{name}/sarama-{name}.kicad_sch",
        ],
        check=True,
    )
    board = fitz.open(raw)
    w, h = board[0].rect.width, board[0].rect.height
    size = min(
        ["A4", "A3", "A2", "A1", "A0"],
        key=lambda a: abs(w * 25.4 / 72 - [841, 594, 420, 297, 210][int(a[1])] * 1.414),
    )
    sheet("build/frame.pdf", w, h)
    start(1, name + " schematic", "ELECTRONICS   /   " + name.upper(), size, "")
    frame(L, T, w - 2 * L, h - T - 34, ink, 1)
    end()
    c.save()
    out = fitz.open("build/frame.pdf")
    # Trim the empty sheet border so that the circuit prints as large as it can.
    ink_area = fitz.Rect()
    for d in board[0].get_drawings():
        ink_area |= d["rect"]
    out[0].show_pdf_page(
        fitz.Rect(L + 12, T + 12, w - L - 12, h - 46), board, 0, clip=ink_area + (-4, -4, 4, 4)
    )
    out.save("docs/sarama-" + name.lower() + ".pdf", garbage=4, deflate=True)
