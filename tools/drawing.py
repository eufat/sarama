# SPDX-License-Identifier: GPL-3.0-only
"""Page furniture for the manual: ruled panels, callouts, arrows, icons and links."""

import csv, json, math, re
import numpy as np
from PIL import Image
from reportlab.lib.colors import Color
from reportlab.lib.pagesizes import A4
from reportlab.lib.utils import ImageReader
from reportlab.pdfbase import pdfmetrics as fm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas
from render import G, GHOST, group, tr, unit, view

PAGES = 16
MM = 72 / 25.4
W, H = A4
L, T, R, B = 22, 56, W - 22, 808  # panel area
for name, fn in [
    ("R", "inter/Inter_400Regular"),
    ("B", "inter/Inter_700Bold"),
    ("D", "barlow-condensed/BarlowCondensed_700Bold"),
    ("M", "dejavu/DejaVuSansMono"),
]:
    fm.registerFont(TTFont(name, "tools/fonts/" + fn + ".ttf"))
c = canvas.Canvas("build/pages.pdf", pagesize=A4)
c.setTitle("sarama r0.1 • Assembly, wiring and commissioning")

# Line art is neutral. Colour is reserved for rendered hardware.
ink, dark, steel, line, prev, light, white = (
    "#111111",
    "#444444",
    "#808080",
    "#B4B4B4",
    "#C8C8C8",
    "#EFEFEF",
    "#FFFFFF",
)
# Mesh materials. The part being fitted keeps its colour, fitted parts are GHOST.
new, mot, arm, bolt, hub, pcb, pack, chip, rubber = (
    "#FFBE28",
    "#5B7488",
    "#16BAA5",
    "#F57937",
    "#E2401B",
    "#2E9A72",
    "#F08A3C",
    "#3B6FB0",
    "#4A5058",
)


def HexColor(col):
    y = sum(a * b for a, b in zip(bytes.fromhex(col[1:]), (0.25, 0.65, 0.1))) / 255
    return Color(y, y, y)


def box(x, y, w, h, col=ink, r=0):
    c.setFillColor(HexColor(col))
    c.roundRect(x, H - y - h, w, h, r, stroke=0, fill=1)


def frame(x, y, w, h, col=line, ww=0.6, r=0):
    c.setStrokeColor(HexColor(col))
    c.setLineWidth(ww)
    c.roundRect(x, H - y - h, w, h, r, stroke=1, fill=0)


def wide(s, font="R", size=8):
    return fm.stringWidth(s, font, size)


def txt(x, y, s, size=8, font="R", col=ink, align="left"):
    c.setFillColor(HexColor(col))
    c.setFont(font, size)
    getattr(
        c, {"left": "drawString", "right": "drawRightString", "mid": "drawCentredString"}[align]
    )(x, H - y, s)


text = txt


def mid(x, y, s, size=8, col=ink, font="B"):
    txt(x, y, s, size, font, col, "mid")


def stroke(x, y, u, v, col=ink, width=0.8, dash=None):
    c.setLineWidth(width)
    c.setStrokeColor(HexColor(col))
    if dash:
        c.setDash(*dash)
    c.line(x, H - y, u, H - v)
    c.setDash()


def dot(x, y, r, col=ink, edge=None, width=0.8):
    c.setFillColor(HexColor(col))
    c.setStrokeColor(HexColor(edge or col))
    c.setLineWidth(width)
    c.circle(x, H - y, r, stroke=edge != None, fill=1)


def shape(points, col=ink, edge=None, width=0.8):
    p = c.beginPath()
    for i, (x, y) in enumerate(points):
        (p.lineTo if i else p.moveTo)(x, H - y)
    p.close()
    c.setFillColor(HexColor(col))
    c.setStrokeColor(HexColor(edge or col))
    c.setLineWidth(width)
    c.setLineJoin(1)
    c.drawPath(p, stroke=edge != None, fill=1)
    c.setLineJoin(0)


def wire(pts, col=dark, w=1.6):
    for a, b in zip(pts, pts[1:]):
        stroke(*a, *b, col, w)


def head(u, v, a, b, size=6.5, edge=1.4):
    """Solid arrowhead with a white keyline. (a, b) is the unit direction."""
    s = size * 0.42
    p = [(u, v), (u - size * a + s * b, v - size * b - s * a)]
    p += [(u - size * a - s * b, v - size * b + s * a)]
    shape(p, ink, white, edge)
    shape(p)


def arrow(src, dst, dash=(4, 2), width=1.5):
    """Dashed for an insertion path, solid for flow and motion."""
    (x, y), (u, v) = src, dst
    l = math.hypot(x - u, y - v)
    if l < 5:
        return
    a, b = (u - x) / l, (v - y) / l
    e, f = u - 5 * a, v - 5 * b
    stroke(x, y, e, f, white, width + 2.2)
    stroke(x, y, e, f, ink, width, dash)
    head(u, v, a, b)


def swing(project, centre, axis, start, degrees):
    """Curved arrow that follows a joint motion about a world axis."""
    centre, axis, start = [np.array(q, float) for q in (centre, axis, start)]
    r = start - centre
    pts = []
    for t in np.linspace(0, math.radians(degrees), 25):
        q = r * math.cos(t) + np.cross(axis, r) * math.sin(t) + axis * (axis @ r) * (1 - math.cos(t))
        pts.append(project(centre + q))
    for col, w in [(white, 4), (ink, 1.8)]:
        for a, b in zip(pts[:-1], pts[1:-1]):
            stroke(*a, *b, col, w)
    d = unit(pts[-1] - pts[-3])
    head(*pts[-1], *d, 8)


# Text. **bold**, {12.3} is a linked page and panel reference. Values keep their unit.
def goto(x, y, w, h, target):
    # Whole pages are named p1 to p16, panels by their printed reference.
    name = f"p{target}" if isinstance(target, int) else target
    c.linkRect("", name, (x, H - y - h, x + w, H - y), relative=0, thickness=0)


def tokens(s):
    bold = False
    s = re.sub(r"(\d) (mm|m|V|A|s|µs|µF|nF|ns|kΩ|kHz|AWG|baud)\b", "\\1\u00a0\\2", s)
    for word in s.split(" "):
        run = []
        for part in re.split(r"(\*\*|\{[\d.]+\})", word):
            if part == "**":
                bold = not bold
            elif part.startswith("{"):
                run.append((part[1:-1], "ref"))
            elif part:
                run.append((part, "B" if bold else "R"))
        yield run


def para(x, y, s, w, size=8, dy=None, bold=False, col=ink, draw=True):
    """Wrap text. y is the first baseline. Returns the baseline after the last line."""
    dy = dy or size * 1.3
    u = x
    if bold:
        s = "**" + s.replace("**", "") + "**"
    gap = wide(" ", "R", size)
    for run in tokens(s):
        length = sum(
            wide(t, "B", size - 1) + 5 if f == "ref" else wide(t, f, size) for t, f in run
        )
        if u > x and u + length > x + w + 0.1:
            u = x
            y += dy
        for t, f in run:
            if f == "ref":
                l = wide(t, "B", size - 1) + 4
                if draw:
                    frame(u + 0.3, y - size * 0.83, l, size * 1.1, steel, 0.5, 1.5)
                    txt(u + 2.3, y - 0.5, t, size - 1, "B", col)
                    goto(u, y - size, l, size * 1.3, t)
                u += l + 1
            else:
                if draw:
                    txt(u, y, t, size, f, col)
                u += wide(t, f, size)
        u += gap
    return y + dy


def number(x, y, n, r=5.2):
    dot(x, y, r)
    mid(x, y + r * 0.5, str(n), r * 1.42, white)


def warn(x, y, s, w, size=8, dy=None):
    """Caution triangle and bold text."""
    shape([(x + 6.5, y - 9), (x + 13, y + 2.4), (x, y + 2.4)])
    mid(x + 6.5, y + 1.1, "!", 8.4, white)
    return para(x + 18, y, s, w - 18, size, dy, True)


def tick(x, y, s, w=200, size=8.5):
    frame(x, y - 7.2, 8, 8, ink, 0.8)
    return para(x + 13, y, s, w - 13, size)


# Power pictograms
def icon(kind, x, y):
    """13 pt square, (x, y) is its top left corner."""
    box(x, y, 13, 13, ink, 2)
    c.setLineCap(1)
    if kind == "off":
        dot(x + 6.5, y + 6.5, 4.2, ink, white, 1.1)
        stroke(x + 3.6, y + 9.4, x + 9.4, y + 3.6, white, 1.1)
    if kind == "usb":
        stroke(x + 6.5, y + 11, x + 6.5, y + 3.6, white, 1)
        shape([(x + 6.5, y + 1.4), (x + 8.2, y + 4), (x + 4.8, y + 4)], white)
        wire([(x + 6.5, y + 9.2), (x + 3.6, y + 7.4), (x + 3.6, y + 5.8)], white, 0.9)
        wire([(x + 6.5, y + 8), (x + 9.4, y + 6.4), (x + 9.4, y + 5)], white, 0.9)
        dot(x + 3.6, y + 5.6, 1.1, white)
        box(x + 8.4, y + 3.8, 2, 2, white)
        dot(x + 6.5, y + 11, 1.3, white)
    if kind == "bench":
        frame(x + 1.8, y + 2.6, 9.4, 7.8, white, 0.9)
        wire([(x + 3.4, y + 5.4), (x + 6, y + 5.4)], white, 0.9)
        wire([(x + 3.4, y + 7.6), (x + 6, y + 7.6)], white, 0.9)
        dot(x + 8.8, y + 6.5, 1.2, white)
    if kind == "pack":
        frame(x + 1.8, y + 3.8, 8.4, 5.4, white, 0.9)
        box(x + 10.4, y + 5.2, 1.4, 2.6, white)
        box(x + 3, y + 5, 3.8, 3, white)
    if kind in ("open", "fit"):
        for u in (3.6, 9.4):
            dot(x + u, y + 8.6, 1.5, white)
        if kind == "fit":
            box(x + 2.1, y + 3.2, 8.8, 3, white, 1)
            stroke(x + 3.6, y + 8, x + 3.6, y + 5, white, 1)
            stroke(x + 9.4, y + 8, x + 9.4, y + 5, white, 1)
        else:
            stroke(x + 3.6, y + 4, x + 9.4, y + 4, white, 0.8, (1.2, 1.4))
    c.setLineCap(0)


STATES = dict(
    off="POWER OFF",
    usb="USB",
    bench="BENCH SUPPLY",
    pack="3S PACK",
    open="JP1 OPEN",
    fit="JP1 FITTED",
)


def chips(right, y, kinds):
    """Right-aligned row of icons and names. Returns the left end."""
    for k in reversed(kinds.split()):
        l = wide(STATES[k], "B", 6.6)
        txt(right, y + 9.2, STATES[k], 6.6, "B", ink, "right")
        icon(k, right - l - 16, y)
        right -= l + 23
    return right


pg = 0


def start(n, title, section="", size="A4", unit="mm    •    "):
    global pg
    assert n == pg + 1
    pg = n
    c.bookmarkPage(f"p{n}")
    c.addOutlineEntry(f"{n:02}   {title}", f"p{n}")
    box(L, 20, 36, 28)
    mid(L + 18, 43, f"{n:02}", 25, white, "D")
    txt(L + 45, 42, title, 22, "D")
    txt(R, 32, "sarama", 11, "B", ink, "right")
    txt(R, 43, "r0.1  /  " + size, 7, "M", ink, "right")
    box(L, 50, R - L, 1.6)
    txt(L, H - 21, "sarama  r0.1   /   " + section, 7.2, "B", dark)
    place = f"{n:02} OF {PAGES:02}"
    txt(R, H - 21, unit + "INDEX 01    •    " * (PAGES > 1) + place, 7.2, "B", dark, "right")
    if PAGES > 1:
        goto(R - 90, H - 30, 48, 14, 1)


def end():
    c.showPage()


class Panel:
    """A ruled cell with its own step number, title and vertical text cursor."""

    def __init__(self, x, y, w, h, num, title, tag="", power=""):
        self.x, self.top, self.w, self.h, self.num = x, y, w, h, num
        frame(x, y, w, h, ink, 1)
        box(x, y, 19, 19)
        mid(x + 9.5, y + 15.6, str(num), 17, white, "D")
        ref = f"{pg}.{num}"
        c.bookmarkHorizontal(ref, x, H - y + 8)
        c.addOutlineEntry(f"{ref}   {title}", ref, 1, 1)
        txt(x + 25, y + 13.2, title, 9.4, "B")
        right = x + w - 6
        if power:
            right = chips(right, y + 3, power)
        if tag:
            txt(right, y + 12.6, tag, 7.2, "B", dark, "right")
            right -= wide(tag, "B", 7.2)
            m = re.search(r"\d+\.\d$", tag)
            if m and "AS " in tag:
                goto(right, y + 4, wide(tag, "B", 7.2), 12, m[0])
        if x + 25 + wide(title, "B", 9.4) > right:
            print("title clash", ref)
        self.l, self.r = x + 7, x + w - 7
        self.y = y + 31

    def area(self, x=None, w=None):
        x = self.l if x is None else x
        return x, (self.r - x if w is None else w)

    def at(self, y):
        self.y = y
        return self

    def say(self, s, x=None, w=None, size=8.5, bold=False):
        x, w = self.area(x, w)
        self.y = para(x, self.y, s, w, size, bold=bold) + 2
        return self.check()

    def warn(self, s, x=None, w=None, size=8.5):
        x, w = self.area(x, w)
        self.y = warn(x, self.y, s, w, size) + 2
        return self.check()

    def steps(self, lines, x=None, w=None, first=1, size=8.5, gap=2.6):
        x, w = self.area(x, w)
        for i, s in enumerate(lines):
            number(x + 5.2, self.y - 2.8, i + first)
            self.y = para(x + 15, self.y, s, w - 15, size) + gap
        return self.check()

    def table(self, cols, rows, x=None, w=None, h=13, size=8, bold=(0,)):
        """cols are fractions of the width. self.y is the top of the table."""
        x, w = self.area(x, w)
        edges = [x + w * f for f in cols] + [x + w]
        for j, row in enumerate(rows):
            box(x, self.y, w, h, ink if j == 0 else light if j % 2 == 0 else white)
            for i, v in enumerate(row):
                f = "B" if j == 0 or i in bold else "R"
                room = edges[i + 1] - edges[i] - 6
                s = str(v)
                fits = size
                length = sum(
                    wide(t, "B", size - 1) + 5 if k == "ref" else wide(t, f, size)
                    for run in tokens(s)
                    for t, k in run
                ) + wide(" ", "R", size) * s.count(" ")
                if length > room:
                    fits = size * room / length
                    if fits < 6.7:
                        print("small", pg, self.num, s, round(fits, 2))
                para(
                    edges[i] + 4,
                    self.y + h / 2 + size * 0.35,
                    s,
                    1e4,
                    fits,
                    bold=f == "B",
                    col=white if j == 0 else ink,
                )
            self.y += h
        stroke(x, self.y, x + w, self.y, ink, 0.7)
        self.y += 11
        return self.check()

    def check(self):
        if self.y - 8 > self.top + self.h:
            print("overflow", pg, self.num, round(self.y - 8 - self.top - self.h, 1))
        return self


def callout(x, y, s, align):
    """Printed part numbers sit in a black disc, other names are plain bold text."""
    m = re.match(r"(\d\d[LR]?)(?: (.*))?$", s)
    key, name = (m[1], m[2] or "") if m else ("", s)
    kw = 0 if not key else 14 if len(key) == 2 else 19
    l = kw + (3 if key and name else 0) + wide(name, "B", 7.8)
    u = x if align == "left" else x - l
    box(u - 2, y - 7.5, l + 4, 15, white)
    if key:
        box(u, y - 7, kw, 14, ink, 7)
        mid(u + kw / 2, y + 2.8, key, 7.8, white)
    if name:
        txt(u + l, y + 2.8, name, 7.8, "B", ink, "right")
    return u, u + l


def render(
    S,
    x,
    y,
    w,
    h,
    eye=(0.64, -1, 0.48),
    labels={},
    arrows=[],
    pad=60,
    pixels=4.2,
    left=(),
    line=(1.3, 0.75, 0.42),
):
    """Place a view and its callouts. Labels in left go to the left column."""
    img, ids, local, pix = view(S, w, h, eye, pixels, pad, line=line)
    c.drawImage(ImageReader(Image.fromarray(img)), x, H - y - h, w, h)

    def project(a):
        return local(a) + (x, y)

    for a, b in arrows:
        arrow(project(a), project(b))
    names = list(S)
    pts = []
    for n, s in labels.items():
        ys, xs = np.where(ids == 1 + names.index(n))
        if len(xs) < 30:
            print("hidden", pg, n, s)
            continue
        i = ((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2).argmin()
        # A leader stops at the edge of a part too small to carry a dot.
        small = max(np.ptp(xs), np.ptp(ys)) < 9 * pix
        ends = [(xs[k], ys[k]) for k in (xs.argmin(), xs.argmax())] if small else None
        ends = ends and [(x + u / pix, y + v / pix) for u, v in ends]
        pts.append((x + xs[i] / pix, y + ys[i] / pix, s, ends))
    pts.sort()
    if left:
        sides = [[p for p in pts if p[2] in left], [p for p in pts if p[2] not in left]]
    else:
        sides = [pts[: len(pts) // 2], pts[len(pts) // 2 :]]
    for side, arr in enumerate(sides):
        arr.sort(key=lambda a: a[1])
        last = y - 9
        for j, (a, b, s, ends) in enumerate(arr):
            if ends:
                a, b = ends[side]
            t = max(last + 17, min(b, y + h - 9 - (len(arr) - 1 - j) * 17))
            last = t
            lx, rx = callout(x + w if side else x, t, s, "right" if side else "left")
            u = lx - 3 if side else rx + 3
            stroke(u, t, a, b, white, 2.4)
            stroke(u, t, a, b, ink, 0.75)
            if not ends:
                dot(a, b, 1.6, ink, white, 0.7)
    return project


def dim(a, b, t, dy=-4, size=7.8):
    x, y = a
    u, v = b
    stroke(x, y, u, v, dark, 0.7)
    if abs(v - y) < 0.01:
        for i in [x, u]:
            stroke(i, y - 3.5, i, y + 3.5, dark, 0.7)
        mid((x + u) / 2, y + dy, t, size)
    else:
        for i in [y, v]:
            stroke(x - 3.5, i, x + 3.5, i, dark, 0.7)
        c.saveState()
        c.translate(x, H - (v + y) / 2)
        c.rotate(90)
        c.setFillColor(HexColor(ink))
        c.setFont("B", size)
        c.drawCentredString(0, -dy, t)
        c.restoreState()


def scale(x, y):
    stroke(x, y, x + 50 * MM, y, ink, 1.5)
    for i in range(11):
        stroke(x + i * 5 * MM, y - 4, x + i * 5 * MM, y + (6 if i % 2 == 0 else 3))
    mid(x + 25 * MM, y + 16, "50 mm")


def tile(x, y, w, h, t, small="", col=ink, size=8.6):
    box(x, y, w, h, col, 2)
    fg = white if sum(bytes.fromhex(col[1:])) < 400 else ink
    mid(x + w / 2, y + h * 0.5 + (-1 if small else size * 0.36), t, size, fg)
    if small:
        mid(x + w / 2, y + h * 0.5 + 8, small, 6.9, fg, "R")


def keys(x, y, items, w=46, gap=13, h=20):
    """A sequence of key caps or actions joined by arrows."""
    for i, (t, small) in enumerate(items):
        u = x + i * (w + gap)
        frame(u, y, w, h, ink, 1, 3)
        stroke(u + 2.5, y + h + 1.4, u + w - 2.5, y + h + 1.4, ink, 1.4)
        mid(u + w / 2, y + h / 2 + 3.3, t, 9)
        mid(u + w / 2, y + h + 11, small, 6.9, ink, "R")
        if i:
            arrow((u - gap + 1.5, y + h / 2), (u - 1.5, y + h / 2), None, 1)


def call(x, y, tx, ty, s, align="left"):
    lx, rx = callout(x, y, s, align)
    u = rx + 3 if tx > rx else lx - 3
    stroke(u, y, tx, ty, white, 2.2)
    stroke(u, y, tx, ty, ink, 0.75)
    dot(tx, ty, 1.9, ink, white, 0.8)


# Release data shared by the pages
X = np.array([1.0, 0, 0])
Z = np.array([0.0, 0.0, 1.0])
O = 0 * X
ax = json.load(open("cad/axes.json"))
A, U, K = [np.array(ax["FR"][k][0]) for k in "AHK"]
Y = np.array(ax["FR"]["H"][1])
legs = ["FL", "FR", "RL", "RR"]
bds = {n: json.load(open("electronics/" + n + ".json")) for n in ("Main", "Nose")}


def data(n):
    return bds[n]


def csvs(n):
    return list(csv.DictReader(open(n + ".csv", encoding="utf-8-sig")))


sv = csvs("assembly/Servo-map")


def parts(prefix, *exclude):
    return [k for k in G if k.startswith(prefix) and not k.startswith(exclude)]


M = parts("Main_")
N = parts("Nose_")
DEV = ["Main_S3CAM", "Main_WROOM", "Main_USB-1", "Main_USB1"]  # control board B
CAM = parts("BoardA_")  # camera board A
imu = ["Main_GY521", "Main_IMUspacer", "Main_IMUpins"]
LEADS = parts("lead_")
screws = parts("Main_screw")
deck = [k for k in M if k not in imu + DEV + screws]


def motor(j, d=O, q="FR", col=mot, bolts=True):
    t = q + j
    return group(t + "Servo", d, col) | (
        group([t + "Bolt" + i for i in ("1", "-1", "2", "-2")], d, GHOST if col == GHOST else bolt) if bolts else {}
    )


def heads(j, d=O, col=bolt):
    return group("FR" + j + "Head10 FR" + j + "Head17", d, col)


def padat(r, i=0, n="Main"):
    return np.array(data(n)["parts"][r]["pads"][i][:2])


def outline(t, x, y, s, fill=white):
    shape([(x + a * s, y + b * s) for a, b in data(t)["border"]], fill, ink, 0.9)
    for a, b, dia in data(t)["holes"]:
        dot(x + a * s, y + b * s, dia * s / 2, white, ink, 0.6)


def sideways(x, y, s, size=7.4):
    c.saveState()
    c.translate(x, H - y)
    c.rotate(90)
    c.setFillColor(HexColor(ink))
    c.setFont("B", size)
    c.drawCentredString(0, -size * 0.34, s)
    c.restoreState()


# Body size in mm, fill and text colour of each component family
BODY = {
    "C": (2.72, 1.18, white, ink),
    "R": (2.72, 1.18, prev, ink),
    "U": (3.7, 2.9, ink, white),
    "L": (5.35, 5.35, dark, white),
}


def placement(t, x, y, s, jig=False, subset=None, names=True):
    """Board seen from the top. jig draws bare lands for a paper comparison."""
    outline(t, x, y, s)
    for r, o in data(t)["parts"].items():
        if subset is not None and r not in subset:
            continue
        pd = o["pads"]
        if pd[0][5] or jig:
            for i, (u, v, n, w, h, dia, fn) in enumerate(pd):
                a, b = x + u * s, y + v * s
                if dia and i:
                    dot(a, b, w * s / 2, dark)
                else:
                    box(a - w * s / 2, b - h * s / 2, w * s, h * s, dark)
                if dia:
                    dot(a, b, dia * s / 2, white)
            continue
        w, h, fill, fg = BODY[r[0]]
        if "1206" in o["typ"]:
            w, h = 4.15, 1.83
        if r[0] == "U" and t == "Nose":
            w, h = 4.5, 2.48
        if o["typ"] == "TSSOP28":
            w, h = 5.6, 9.7
        c.saveState()
        c.translate(x + o["xy"][0] * s, H - y - o["xy"][1] * s)
        c.rotate(-o["ang"] % 180)
        c.setFillColor(HexColor(fill))
        c.setStrokeColor(HexColor(ink))
        c.setLineWidth(0.6)
        c.roundRect(-w * s / 2, -h * s / 2, w * s, h * s, 0.6, stroke=1, fill=1)
        size = min(13, h * s * (0.97 if h < 1.2 else 0.8), w * s * 0.47)
        c.setFont("D", size)
        c.setFillColor(HexColor(fg))
        c.drawCentredString(0, -0.35 * size, r)
        c.restoreState()
        if r[0] == "U":
            dot(x + pd[0][0] * s, y + pd[0][1] * s, s * 0.24, white, ink, 0.5)
    if jig or subset is not None or not names:
        return
    if t == "Main":
        for r, p in data(t)["parts"].items():
            if r.startswith("J") and r[1:].isdigit() and int(r[1:]) >= 10:
                u, v = p["xy"]
                sideways(x + u * s, y + (v + (8.2 if v > 0 else -8.2)) * s, r, 6.6)
        for u, v, n in [
            (0, -24, "A1  /  BOARD B"),
            (0, 29.3, "USB ↓"),
            (1.5, 13, "GY-521"),
            (-2.6, 8.4, "J3"),
            (-23, -1.0, "J4"),
            (25.6, 7.2, "J2"),
            (33.6, 8.4, "J5"),
            (-31.3, -8.9, "JP1"),
            (-18.5, 5.6, "J1"),
            (23.1, -27.4, "J6"),
            (23.1, 28.3, "J7"),
            (-23.1, -27.4, "J8"),
            (-23.1, 28.3, "J9"),
            (18.9, -16, "C10"),
            (18.9, 17, "C20"),
            (-18.9, -16, "C30"),
            (-18.9, 17, "C40"),
        ]:
            mid(x + u * s, y + v * s, n, 7.4)
    else:
        for i, k in enumerate(["3V3", "GND", "SCL", "SDA"]):
            mid(x + (-3 + i * 2) * s, y + 6.25 * s, k, 7)
        mid(x, y - 8.4 * s, "SARAMA / TOP", 8)
        mid(x, y + 9 * s, "J1 / 2.00 PITCH", 7.4)


def overview(x, y, s, show=(), names=False):
    """Main PCB with only the named connectors in black."""
    outline("Main", x, y, s)
    for r, k in data("Main")["parts"].items():
        on = r in show
        for i, (u, v, n, w, h, dia, fn) in enumerate(k["pads"]):
            a, b = x + u * s, y + v * s
            col = ink if on else prev
            if dia and i:
                dot(a, b, w * s / 2, col)
            else:
                box(a - w * s / 2, b - h * s / 2, w * s, h * s, col)
            if dia:
                dot(a, b, dia * s / 2, white)
        if names and on and r.startswith("J") and len(k["pads"]) == 3:
            u, v = k["xy"]
            sideways(x + u * s, y + (v + (9.3 if v > 0 else -9.3)) * s, r, 6.6)
    return lambda u, v: (x + u * s, y + v * s)
