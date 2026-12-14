# SPDX-License-Identifier: GPL-3.0-only
"""Render the validation record and both editable schematics in one drawing frame."""

from pathlib import Path
import csv, re, statistics, subprocess, fitz
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.pagesizes import A4
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

for key, file in [
    ("B", "inter/Inter_700Bold"),
    ("R", "inter/Inter_400Regular"),
    ("M", "dejavu/DejaVuSansMono"),
]:
    pdfmetrics.registerFont(TTFont(key, "tools/fonts/" + file + ".ttf"))


def text(x, y, s, sz=10, f="R", right=False):
    c.setFont(f, sz)
    (c.drawRightString if right else c.drawString)(x, h - y, s)


def frame(label, section, num, total):
    c.setTitle("sarama")
    c.setAuthor("sarama engineering")
    c.setLineWidth(0.6)
    c.rect(17, 12, w - 34, h - 24)
    c.rect(29, h - 46, 35, 24, fill=1)
    c.setFillGray(1)
    text(39, 39, f"{num:02}", 12, "B")
    c.setFillGray(0)
    text(75, 39, label, 22, "B")
    text(w - 30, 29, "sarama", 11, "B", True)
    text(w - 30, 43, "r0.1   /   " + size, 8.5, "M", True)
    c.setLineWidth(1.3)
    c.line(29, h - 58, w - 29, h - 58)
    c.setLineWidth(0.6)
    c.line(29, 35, w - 29, 35)
    text(30, h - 18, "sarama  r0.1     /     " + section, 8.5, "B")
    text(w - 30, h - 18, f"{num:02}    OF    {total:02}", 8.5, "B", True)


def section(y, label):
    c.setFillGray(0.93)
    c.rect(30, h - y - 26, w - 60, 26, fill=1, stroke=0)
    c.setFillGray(0)
    c.rect(30, h - y - 26, 3, 26, fill=1, stroke=0)
    text(41, y + 17, label, 11, "B")


def row(y, *vals):
    for x, t in zip([39, 197, 307, 433], vals):
        text(x, y, str(t), 9.7, "B" if x == 39 else "R")
    c.setLineWidth(0.35)
    c.line(30, h - y - 7, w - 30, h - y - 7)


def rows(name):
    return list(csv.DictReader(open("reports/" + name + ".csv")))


def report(name):
    return Path("reports/" + name + ".txt").read_text()


def gap(key):
    return min(float(r[key]) for r in sweep)


w, h = A4
size = "A4"
c = Canvas("docs/sarama-verification.pdf", pagesize=A4)
frame("Verification record", "ANALYSIS   /   DESIGN LIMITS", 1, 1)
text(
    30,
    80,
    "Computational checks only. Repeat after any design change. Values describe the supplied files.",
    10,
)
section(98, "01    Board data and fabrication artwork")
row(145, "Board", "DRC / ERC", "SMT positions", "Min. gap (mm)")
for i, name in enumerate(["Main", "Nose"]):
    assert "Found 0 DRC violations" in report(name + "-DRC") and "Errors 0  Warnings 0" in report(
        name + "-ERC"
    )
    block = report("artwork").split(name + " PASS")[1].split(" PASS")[0]
    a = min(float(v) for v in re.findall(r"copper gap \(([\d.]+)", block))
    qty = sum(
        int(r["Quantity"])
        for r in csv.DictReader(open("assembly/" + name + "/SMT-BOM.csv", encoding="utf-8-sig"))
    )
    row(171 + i * 26, name, "0 / 0", qty, f"{a:.4f}")
text(
    38,
    227,
    "Gap is measured between different copper nets. Both drill sets and net islands match the design.",
    9.6,
)
text(
    38,
    245,
    "ERC uses project defaults and passive pins. Verify polarity, regulator stability and load on hardware.",
    9.6,
)
section(267, "02    Mechanical sweep and static gaps")
sweep = rows("clearance")
assert len(sweep) == 1372 and gap("min gap") > 0 and gap("PCB gap") > 0
assert report("replay").count("150 frames x 78 group pairs, first hit by pair {}") == 12
row(315, "Poses per leg", "Moving gap", "Board gap", "Replays")
row(341, len(sweep) // 4, f"{gap('min gap'):.3f} mm", f"{gap('PCB gap'):.3f} mm", "12 × 150 frames")
for i, key in enumerate(["Main_GY521 Keel", "Nose_FR4 FrontInsert", "Main_FR4 Battery"]):
    x = 38 + 178 * i
    text(x, 373, ["IMU to keel", "Nose to insert", "Main to pack"][i], 9.5, "B")
    text(x, 393, report("clearance").split(key + " ")[1].splitlines()[0] + " mm", 11)
text(
    38,
    419,
    "Moving gaps omit mating horns. Collision tests include them. Same-group contacts require inspection.",
    9.4,
)
text(
    38,
    436,
    "The Main envelope includes a 0.003 mm test offset. Check solder, wiring, fit and flex on a real unit.",
    9.4,
)
section(455, "03    Motion trials    /    MuJoCo    /    3 seconds per run")
row(504, "Mode", "Mean mm/s", "Peak tilt (°)", "Falls / runs")
data = rows("trials")
for i, (name, stress) in enumerate([("walk", 0), ("fast", 0), ("walk", 1), ("fast", 1)]):
    runs = [
        t for t in data if t["mode"] == name and t["stress"] == str(stress) and int(t["seed"]) >= 0
    ]
    assert len(runs) == 80
    row(
        531 + 27 * i,
        name + ("   /   stress" if stress else ""),
        round(statistics.mean(float(t["x_mm"]) for t in runs) / 3, 1),
        round(max(float(t["peak_tilt_deg"]) for t in runs), 2),
        str(sum(int(t["fall"]) for t in runs)) + " / 80",
    )
text(
    38,
    643,
    "Stress adds 40 g, actuator delay and a 20% torque reduction. The mass distribution is approximate.",
    9.5,
)
text(
    38,
    662,
    "Reproduce with make verify. See reports/ for per-pose gaps, routing, copper and trial records.",
    9.5,
)
section(681, "04    Physical checks still required")
for i, line in enumerate(
    [
        "Inspect one print and dry-fit one corner. Check the actual horn holes before drilling.",
        "Measure all seven rails, transients and temperature under load. Confirm the IMU axes.",
        "Use a support and tether. Keep jumping disabled. Simulation cannot establish a safe speed.",
    ]
):
    text(38, 730 + 22 * i, line, 9.6)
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
    c = Canvas("build/frame.pdf", pagesize=(w, h))
    frame(name + " schematic", "ELECTRONICS   /   " + name.upper(), 1, 1)
    c.save()
    out = fitz.open("build/frame.pdf")
    out[0].show_pdf_page(fitz.Rect(28, 64, w - 28, h - 39), board, 0)
    out.save("docs/sarama-" + name.lower() + ".pdf", garbage=4, deflate=True)
