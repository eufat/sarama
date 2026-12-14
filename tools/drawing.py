# SPDX-License-Identifier: GPL-3.0-only
import ctypes, math, os, subprocess
from pathlib import Path
import numpy as np, trimesh as tr
from PIL import Image
from reportlab.lib.utils import ImageReader
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A4
from reportlab.pdfbase import pdfmetrics as fm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import Color


def HexColor(color):
    # Keep all line art neutral. Mesh materials bypass this path.
    tones = {
        "#172E40": 0,
        "#006D70": 36,
        "#2D4655": 49,
        "#C74723": 75,
        "#24588D": 82,
        "#16BAA5": 176,
        "#FFBE28": 223,
        "#F57937": 142,
        "#62849B": 104,
        "#D74A22": 48,
    }
    y = (
        tones.get(color, sum(a * b for a, b in zip(bytes.fromhex(color[1:]), (0.25, 0.65, 0.1))))
        / 255
    )
    return Color(y, y, y)


os.chdir(Path(__file__).resolve().parents[1])
Path("build").mkdir(exist_ok=True)
libpath = "build/raster.so"
subprocess.run(["g++", "-fPIC", "-O3", "-shared", "tools/raster.cpp", "-o", libpath], check=True)
lib = ctypes.CDLL(libpath)
G = tr.load_scene("models/sarama.glb").geometry
for name, fn in [
    ("R", "inter/Inter_400Regular"),
    ("B", "inter/Inter_700Bold"),
    ("D", "barlow-condensed/BarlowCondensed_700Bold"),
]:
    fm.registerFont(TTFont(name, "tools/fonts/" + fn + ".ttf"))
W, H = A4
c = canvas.Canvas("build/pages.pdf", pagesize=A4)
ink = "#172E40"
sea = "#006D70"
gold = "#FFBE28"
dark = "#2D4655"
pale = "#E5F2F1"
white = "#FFFFFF"
red = "#C74723"
line = "#B9CBCF"
mist = "#F0F4F5"


def box(x, y, w, h, col, r=0):
    c.setFillColor(HexColor(col))
    c.roundRect(x, H - y - h, w, h, r, stroke=0, fill=1)


def txt(x, y, s, size=10, font="R", col=ink, align="left"):
    c.setFillColor(HexColor(col))
    c.setFont(font, size)
    getattr(
        c, {"left": "drawString", "right": "drawRightString", "mid": "drawCentredString"}[align]
    )(x, H - y, s)


def note(y, s, col=sea, fill=pale):
    box(34, y, 527, 40, fill, 4)
    box(34, y, 4, 40, col)
    para(47, y + 16, s, 501, 9.3, 13, "B", col)


def para(x, y, s, w=520, size=10, dy=14, font="R", col=ink):
    a = ""
    for word in s.split() + [""]:
        if not word or fm.stringWidth((a + " " + word).strip(), font, size) > w:
            txt(x, y, a, size, font, col)
            y += dy
            a = ""
        a = (a + " " + word).strip()
    return y


def stroke(x, y, u, v, col=ink, width=1):
    c.setLineWidth(width)
    c.setStrokeColor(HexColor(col))
    c.line(x, H - y, u, H - v)


def arrow(src, dst):
    x, y = src
    u, v = dst
    l = math.hypot(x - u, y - v)
    if l < 8:
        return
    a, b = (u - x) / l, (v - y) / l
    for co, wid in [(white, 4.5), (red, 2.2)]:
        stroke(x, y, u, v, co, wid)
        for i in [-1, 1]:
            stroke(u, v, u - 6 * a + i * 3 * b, v - 6 * b - i * 3 * a, co, wid)


def end():
    c.showPage()


def unit(x):
    return x / np.linalg.norm(x)


def render(S, x, y, w, h, eye=(0.64, -1, 0.48), labels={}, arrows=[], pad=83):
    E = unit(np.array(eye))
    R = unit(np.cross([0, 0, 1] if abs(E[2]) < 0.999 else [0, 1, 0], E))
    P = np.array([R, np.cross(R, E), E]).T
    pix = 3.0
    ww, hh = int(w * pix), int(h * pix)
    V = {n: (G[n].vertices + off) @ P for n, (off, col) in S.items()}
    full = np.concatenate(list(V.values()))
    scale = 0.975 * min(
        (ww - 2 * pad * pix) / max(np.ptp(full[:, 0]), 1), hh / max(np.ptp(full[:, 1]), 1)
    )
    offset = np.array([ww / 2, hh / 2, 0]) - scale * (full.max(0) + full.min(0)) * 0.5

    def project(a):
        return ((np.array(a) @ P * scale + offset) / pix)[:2] + (x, y)

    ts = []
    names = list(S)
    for i, (n, (off, col)) in enumerate(S.items()):
        m = G[n]
        if col is None:
            col = m.visual.material.baseColorFactor[:3]
        if isinstance(col, str):
            col = bytes.fromhex(col[1:])
            col = list(col)
        tri = (V[n] * scale + offset)[m.faces].reshape(-1, 9)
        src = unit(0.75 * E - 0.5 * R + 0.9 * np.array([0, 0, 1]))
        ts.append(
            np.column_stack(
                [
                    tri,
                    np.tile(col, (len(tri), 1)),
                    0.76 + 0.29 * abs(m.face_normals @ src),
                    np.full(len(tri), i + 1),
                ]
            )
        )
    tris = np.ascontiguousarray(np.concatenate(ts), dtype=np.float64)
    img = np.full((hh, ww, 3), 255, np.uint8)
    ids = np.zeros((hh, ww), np.int32)
    lib.paint(ww, hh, len(tris), *[ctypes.c_void_p(a.ctypes.data) for a in (tris, img, ids)])
    c.drawImage(ImageReader(Image.fromarray(img)), x, H - y - h, w, h)
    for a, b in arrows:
        arrow(project(a), project(b))
    pts = []
    for n, s in labels.items():
        ys, xs = np.where(ids == 1 + names.index(n))
        if not len(xs):
            print("hidden", pg, n, s)
            continue
        i = ((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2).argmin()
        pts.append((x + xs[i] / pix, y + ys[i] / pix, s))
    pts.sort()
    for side in [0, 1]:
        l = len(pts) // 2
        arr = sorted(pts[l:] if side else pts[:l], key=lambda a: a[1])
        prev = y - 16
        for j, (a, b, s) in enumerate(arr):
            t = max(prev + 24, min(b, y + h - 10 - (len(arr) - 1 - j) * 24))
            prev = t
            lx = x + w - pad + 4 if side else x
            u = lx if side else lx + pad - 4
            for co, width in [(white, 2.5), (sea, 1)]:
                stroke(u, t, a, b, co, width)
            c.setFillColor(HexColor(sea))
            c.setStrokeColor(HexColor(white))
            c.circle(a, H - b, 2.6, stroke=1, fill=1)
            box(lx, t - 9, pad - 4, 18, sea, 3)
            txt(
                lx + (pad - 4) / 2,
                t + 3,
                s,
                min(9, 8.8 * (pad - 10) / fm.stringWidth(s, "B", 8.8)),
                "B",
                white,
                "mid",
            )
    return project


def group(keys, ofs=(0, 0, 0), col=None):
    if type(keys) == str:
        keys = keys.split()
    return {k: (ofs, col) for k in keys}


import json, csv

fm.registerFont(TTFont("M", "tools/fonts/dejavu/DejaVuSansMono.ttf"))
c.setTitle("sarama r0.1 • Assembly, wiring and commissioning")
MM = 72 / 25.4
blue = "#24588D"
hot = "#D74A22"
orange = "#F57937"
steel = "#62849B"
prev = "#B5C6CE"
arm = "#16BAA5"
mot = "#405768"
black = "#293944"
bg = "#EAF2F4"
slate = dark
light = mist
green = sea
text = txt
X = np.array([1.0, 0, 0])
Z = np.array([0.0, 0.0, 1.0])
O = 0 * X
ax = json.load(open("cad/axes.json"))
A, U, K = [np.array(ax["FR"][k][0]) for k in "AHK"]
Y = np.array(ax["FR"]["H"][1])
legs = ["FL", "FR", "RL", "RR"]
keys = "0123456789AB"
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
DEV = ["Main_DevKitC", "Main_WROOM", "Main_USB"]
imu = ["Main_GY521", "Main_IMUspacer"]
screws = parts("Main_screw")
deck = [k for k in M if k not in imu + DEV + screws]


def motor(j, d=O, q="FR", col=mot, bolts=True):
    t = q + j
    return group(t + "Servo", d, col) | (
        group([t + "Bolt1", t + "Bolt-1"], d, orange) if bolts else {}
    )


def heads(j, d=O):
    return group("FR" + j + "Head7 FR" + j + "Head14", d, orange)


def scale(x, y):
    stroke(x, y, x + 50 * MM, y, ink, 1.5)
    for i in range(11):
        stroke(x + i * 5 * MM, y - 4, x + i * 5 * MM, y + (7 if i % 2 == 0 else 3))
    txt(x + 25 * MM, y + 22, "50 mm", 10, "B", ink, "mid")


def dot(x, y, r, col, edge=None, width=0.8):
    c.setFillColor(HexColor(col))
    c.setStrokeColor(HexColor(edge or col))
    c.setLineWidth(width)
    c.circle(x, H - y, r, stroke=edge != None, fill=1)


def frame(x, y, w, h, col=line, ww=0.8):
    c.setStrokeColor(HexColor(col))
    c.setLineWidth(ww)
    c.rect(x, H - y - h, w, h, stroke=1, fill=0)


def mid(x, y, s, size=10, col=ink, font="B"):
    txt(x, y, s, size, font, col, "mid")


def tag(x, y, s, col=sea):
    dot(x, y, 10, col, white, 1.3)
    mid(x, y + 3.4, str(s), 9.2, white)


def link(rect, num):
    x, y, w, h = rect
    c.linkRect("", str(num), (x, H - y - h, x + w, H - y), relative=0, thickness=0)


pg = 0


def start(n, title, section="", desc=""):
    global pg
    assert n == pg + 1
    pg = n
    print("page", n, flush=True)
    c.bookmarkPage(str(pg))
    c.addOutlineEntry(f"{pg:02}   {title}", str(pg))
    frame(17, 12, W - 34, H - 24, ink, 0.6)
    txt(565, 29, "ASSEMBLY" if n == 1 else "sarama", 11, "B", ink, "right")
    txt(565, 43, "r0.1   /   A4", 8.5, "M", ink, "right")
    box(29, 22, 35, 24, ink)
    mid(46.5, 39, f"{pg:02}", 12, white)
    txt(75, 39, title, min(22, 22 * 417 / fm.stringWidth(title, "B", 22)), "B")
    stroke(29, 58, 566, 58, ink, 1.3)
    if desc:
        txt(30, 78, desc, min(10, 10 * 532 / fm.stringWidth(desc, "R", 10)), "R", dark)
    stroke(29, 807, 566, 807, line)
    txt(30, 824, "sarama  r0.1     /     " + section, 8.5, "B", dark)
    txt(
        565,
        824,
        "mm      •      INDEX    01       /       " + f"{pg:02}    OF    32",
        8.5,
        "B",
        sea,
        "right",
    )
    link((424, 809, 140, 25), 1)


def sub(y, s, q="", x=30, w=535):
    box(x, y, w, 25, bg)
    box(x, y, 3, 25, sea)
    txt(x + 10, y + 17, s, 11, "B", ink)
    if q:
        txt(x + w - 9, y + 17, q, 9, "B", sea, "right")


def foot(s, bad=False):
    col = red if bad else sea
    box(30, 751, 535, 42, "#FFF0E8" if bad else pale)
    box(30, 751, 4, 42, col)
    e = para(43, 768, s, 512, 9.5, 13, "B", col)
    if e > 795:
        print("foot too long", pg)
    end()


def table(y, cols, rows, h=24, sz=9.7):
    for j, row in enumerate(rows):
        box(30, y, 535, h, ink if j == 0 else mist if j % 2 else white)
        for i, v in enumerate(row):
            s = str(v)
            f = "B" if not j or i == 0 else "R"
            w = (cols + [565])[i + 1] - cols[i] - 5
            size = min(sz, sz * w / max(1, fm.stringWidth(s, f, sz)))
            if size < 7.65:
                print("small", pg, s, size)
            txt(
                cols[i],
                y + h * 0.5 + size * 0.34,
                s,
                size,
                f,
                white if j == 0 else sea if i == 0 else ink,
            )
        y += h
    return y


def steps(y, lines, x=30, w=535, first=1, gap=9, sz=10):
    for k, s in enumerate(lines):
        tag(x + 11, y + 5, k + first)
        y = para(x + 30, y + 9, s, w - 32, sz, 14, "R") + gap - 3
    if y > 763 and w > 500:
        print("step end", pg, y)
    return y


def check(x, y, s, size=9.5):
    frame(x, y - 9, 10, 10, sea)
    txt(x + 17, y, s, size, "R")


def dim(a, b, t, dy=-5, co=dark):
    x, y = a
    u, v = b
    stroke(x, y, u, v, co, 0.85)
    if abs(v - y) < 0.01:
        for i in [x, u]:
            stroke(i, y - 4, i, y + 4, co)
        mid((x + u) / 2, y + dy, t, 9, co)
    else:
        for i in [y, v]:
            stroke(x - 4, i, x + 4, i, co)
        c.saveState()
        c.translate(x, H - (v + y) / 2)
        c.rotate(90)
        c.setFillColor(HexColor(co))
        c.setFont("B", 9)
        c.drawCentredString(0, -dy, t)
        c.restoreState()


def tile(x, y, w, h, t, small="", col=ink):
    box(x, y, w, h, col, 3)
    mid(x + w / 2, y + h * 0.5 + (0 if small else 3.5), t, 10.4, white)
    if small:
        mid(x + w / 2, y + h * 0.5 + 13, small, 8.65, white, "R")


def call(x, y, tx, ty, s, align="left", col=sea):
    wid = fm.stringWidth(s, "B", 9.2) + 14
    xx = x - (wid if align == "right" else 0)
    for color, th in [(white, 3), (col, 1)]:
        stroke(x, y, tx, ty, color, th)
    dot(tx, ty, 2.8, col, white, 1)
    box(xx, y - 9, wid, 18, col, 2)
    mid(xx + wid / 2, y + 3, s, 9.2, white)


def pic(path, x, y, w, h):
    im = Image.open(path)
    ratio = min(w / im.width, h / im.height)
    a = im.width * ratio
    b = im.height * ratio
    c.drawImage(ImageReader(im), x + (w - a) / 2, H - y - (h + b) / 2, a, b, mask="auto")


def panel(y, t, q, S, labs, arr, s, eye=(0.72, -1, 0.45), pad=83, ht=203):
    sub(y, t, q)
    proj = render(S, 31, y + 33, 533, ht, eye, labs, arr, pad)
    a = para(33, y + ht + 52, s, 530, 10, 14)
    if a > y + 324:
        print("panel long", pg, t, a - y)
    return proj


def wire(pts, col=dark, w=2):
    for a, b in zip(pts, pts[1:]):
        stroke(*a, *b, col, w)


def bread(x, y, txts, w=74):
    for i, t in enumerate(txts):
        tile(x + i * (w + 20), y, w, 34, t, col=sea if i == len(txts) - 1 else ink)
        if i:
            arrow((x + i * (w + 20) - 17, y + 17), (x + i * (w + 20) - 3, y + 17))


def padat(r, i=0, n="Main"):
    return np.array(data(n)["parts"][r]["pads"][i][:2])


def mapxy(x, y, s):
    return lambda a, b: (x + s * a, y + s * b)


def placement(t, x, y, s, jig=False, subset=None):
    d = data(t)

    def P(u, v):
        return x + u * s, y + v * s

    p = c.beginPath()
    for i, (a, b) in enumerate(d["border"]):
        (p.lineTo if i else p.moveTo)(x + a * s, H - y - b * s)
    p.close()
    c.setFillColor(HexColor(white if jig else light))
    c.setStrokeColor(HexColor(slate))
    c.setLineWidth(0.7)
    c.drawPath(p, stroke=1, fill=1)

    def circ(x, y, r, col, stroke=False):
        c.setStrokeColor(HexColor(slate))
        c.setFillColor(HexColor(col))
        c.setLineWidth(0.5)
        c.circle(x, H - y, r, stroke=stroke, fill=1)

    for a, b, dia in d["holes"]:
        circ(*P(a, b), dia * s / 2, white, True)
    for r, o in d["parts"].items():
        if subset is not None and r not in subset:
            continue
        a, b = P(*o["xy"])
        pd = o["pads"]
        pth = pd[0][5]
        if pth:
            for i, (u, v, n, w, h, dia, fn) in enumerate(pd):
                xx, yy = P(u, v)
                col = (
                    slate
                    if jig
                    else ink if n == "GND" else red if n.startswith("V") or n == "3V3" else green
                )
                if i == 0:
                    box(xx - w * s / 2, yy - h * s / 2, w * s, h * s, col)
                else:
                    circ(xx, yy, w * s / 2, col)
                circ(xx, yy, dia * s / 2, white)
            continue
        if jig:
            for u, v, n, w, h, *_ in pd:
                xx, yy = P(u, v)
                box(xx - w * s / 2, yy - h * s / 2, w * s, h * s, slate)
            continue
        first = r[0]
        w, h = {
            "C": (4.15, 1.83) if "1206" in o["typ"] else (2.72, 1.18),
            "R": (2.72, 1.18),
            "U": (4.5, 2.48) if t == "Nose" else (3.7, 2.9),
            "L": (5.35, 5.35),
        }[first]
        col = {"C": blue, "R": slate, "U": green, "L": ink}[first]
        c.saveState()
        c.translate(a, H - b)
        c.rotate(-o["ang"] % 180)
        c.setFillColor(HexColor(col))
        c.roundRect(-w * s / 2, -h * s / 2, w * s, h * s, 0.8, stroke=0, fill=1)
        sz = min(13, h * s * 0.71, w * s * 0.47)
        c.setFont("D", sz)
        c.setFillColor(HexColor(white))
        c.drawCentredString(0, -0.35 * sz, r)
        c.restoreState()
        if first == "U":
            circ(*P(*pd[0][:2]), s * 0.21, gold)
    if jig or subset is not None:
        return
    if t == "Main":
        for r, p in d["parts"].items():
            if r.startswith("J") and r[1:].isdigit() and int(r[1:]) >= 10:
                u, v = p["xy"]
                xx, yy = P(u, v + (8.6 if u > 0 else -8.6))
                c.saveState()
                c.translate(xx, H - yy)
                c.rotate(90)
                c.setFillColor(HexColor(ink))
                c.setFont("B", 7.4)
                c.drawCentredString(0, -2.5, r)
                c.restoreState()
        for u, v, txt in [
            (0, 2, "A1    /    ESP32"),
            (0, 27, "USB"),
            (-43, 0, "GY-521"),
            (-43, -10, "J4"),
            (-43, 10, "J3"),
            (43, 16, "J2"),
            (42.3, 10, "JP1"),
            (-18.7, 30.3, "J1"),
        ]:
            text(*P(u, v), txt, 8.5, "B", ink, "mid")
    else:
        for i, k in enumerate(["3V3", "GND", "SCL", "SDA"]):
            text(*P(-3 + i * 2, 6.25), k, 8, "B", ink, "mid")
        text(*P(0, -8), "SARAMA   /   TOP", 11, "B", green, "mid")
        text(*P(0, 8.5), "J1   /   2.00 PITCH", 9, "B", slate, "mid")


def overview(x, y, s, show=(), idlabels=False):
    d = data("Main")
    P = mapxy(x, y, s)
    p = c.beginPath()
    for i, (u, v) in enumerate(d["border"]):
        (p.lineTo if i else p.moveTo)(x + u * s, H - y - v * s)
    p.close()
    c.setFillColor(HexColor("#EFF5F3"))
    c.setStrokeColor(HexColor(sea))
    c.setLineWidth(0.9)
    c.drawPath(p, stroke=1, fill=1)
    for u, v, a in d["holes"]:
        dot(*P(u, v), 1.25 * s, white, steel)
    for r, k in d["parts"].items():
        for i, (u, v, n, w, h, dia, fn) in enumerate(k["pads"]):
            xx, yy = P(u, v)
            col = "#BBCDCF"
            if r in show:
                col = dark if n == "GND" else red if n.startswith("V") or n == "3V3" else sea
            if dia and i > 0:
                dot(xx, yy, w * s / 2, col)
            else:
                box(xx - w * s / 2, yy - h * s / 2, w * s, h * s, col)
            if dia:
                dot(xx, yy, dia * s / 2, white)
        if idlabels and r in show and r.startswith("J") and len(k["pads"]) == 3:
            u, v = k["xy"]
            xx, yy = P(u, v + (9 if u > 0 else -9))
            c.saveState()
            c.translate(xx, H - yy)
            c.rotate(90)
            c.setFillColor(HexColor(ink))
            c.setFont("B", 8.2)
            c.drawCentredString(0, -2, r)
            c.restoreState()
    return P
