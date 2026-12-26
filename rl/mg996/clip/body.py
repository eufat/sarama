# SPDX-License-Identifier: GPL-3.0-only
"""The MG996R sarama with parts that click together. Millimetres.

    ~/.local/share/sarama-cad/bin/python rl/mg996/clip/body.py        writes print/, sarama-clip.glb, groups.json, printed.json

Made from cad/build.py of the release of 2026-12-24 (../../../, unchanged): every joint axis and both circuit boards stay
where they are. New is how the parts hold each other:

  fork   (12) slides across the ears of a servo through four lugs and clicks. No screw, nut or washer.
  disc   (12) bought, aluminium, 25 teeth. It replaces the white servo arm. Four screws M3 x 8 hold the leg part on it, all from outside.
              A wedge lock at this place (../wedge_version) bent three to six times more and carried half the force: see strength.py.
  door        battery door in the belly.
  bar    (2)  presses the battery down, tooth by tooth, like a cable tie.
  hooks       for the main board, hood, end covers and their lids; pegs for the side blades and hip caps.

Frames. Servo: u across the case, v along it, w out of the ear plane, shaft at (0, 0), case centre at v = 10.
Leg part: u across, v along the leg, z = 0 on the outer face of the disc, z > 0 away from the servo.
"""
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import cadquery as c
import numpy as np
import trimesh as tr

HERE = Path(__file__).resolve().parent
RELEASE = HERE.parents[2]

# The release's skeleton (cad/build.py)
L, FOOT, HIP, ROLL, EAR_A, EAR_H = 74.4, 78, 106, 30, 64, 49
CASE, WIDTH, GAP, OFFSET, BODY, CROWN = 40.7, 19.7, 0.4, 10.0, 26.6, 10.0
DECK, FLOOR, RAIL_TOP, HALF = 33, -20.5, 39, 44
A0, H0, K0 = -5.02838327, 29.35722205, 57.23753270

# The aluminium disc for 25 teeth (sold for the MG996R with four M3 x 6): diameter, thickness, hub, height with hub, circle of the four M3
# threads, bore.
DISC = dict(d=20.0, thick=2.0, hub=9.0, high=4.5, ring=14.0, bore=6.0)
# Bearing plane of the ears to the outer face of the disc. The servo: 42.7 to 42.9 high with its shaft, 26.6 to 26.8 below the ears, collar at 39
# (TowerPro). The disc's hub stands on the collar: 39 - 26.6 + 4.5 = 16.9. The release takes 21 for the white arm. Measure yours.
STACK = 17.0
# The release has its leg parts 21 mm from the ears. The ears of hip and knee servos move out by the difference, so all joints stay in place.
EAR_H, T = EAR_H + 21 - STACK, 5 + 21 - STACK
EAR = 2.5  # thickness of the servo's ears


# ------------------------------------------------------------------ small tools
def span(x0, x1, y0, y1, z0, z1, r=0):
    o = c.Workplane().box(x1 - x0, y1 - y0, z1 - z0)
    if r:
        o = o.edges("|Z").fillet(r)
    return o.val().translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def block(x, y, z, a, b, h, r=0):
    return span(x - a / 2, x + a / 2, y - b / 2, y + b / 2, z - h / 2, z + h / 2, r)


def cyl(x, y, z0, z1, d):
    return c.Solid.makeCylinder(d / 2, z1 - z0, (x, y, z0))


def poly(pts, z0, z1):
    return c.Workplane().polyline(pts).close().extrude(z1 - z0).val().translate((0, 0, z0))


def link(x, y, X, Y, r, z0, z1):
    return (c.Workplane().center((x + X) / 2, (y + Y) / 2).slot2D(math.hypot(Y - y, X - x) + 2 * r, 2 * r, math.degrees(math.atan2(Y - y, X - x)))
            .extrude(z1 - z0).val().translate((0, 0, z0)))


def slab(pts, plane, at, h):
    """A plate with outline pts in the XZ or YZ plane, from at to at + h along the missing axis."""
    s = c.Workplane(plane).polyline(pts).close().extrude(h if plane == "YZ" else -h).val()
    return s.translate((at, 0, 0) if plane == "YZ" else (0, at, 0))


def join(first, *more):
    for s in more:
        first = first.fuse(s)
    return first


def cut(first, *more):
    for s in more:
        first = first.cut(s)
    return first


def flip(s, plane):
    return s.mirror(plane)


def both(f):
    """f(1) and f(-1)"""
    return [f(1), f(-1)]


def rx(o, t):
    return o.rotate((0, 0, 0), (1, 0, 0), t)


def ry(o, t):
    return o.rotate((0, 0, 0), (0, 1, 0), t)


def rz(o, t):
    return o.rotate((0, 0, 0), (0, 0, 1), t)


def face(o):
    return rz(rx(o, 90), 90)  # u -> Y, v -> Z, out -> X


def side(o):
    return rx(o, -90)  # u -> X, v -> -Z, out -> Y


def profile(points, h):
    return c.Workplane().spline(points, periodic=True).close().extrude(h).val()


def mirrored(half, h, n=64):
    points = half + [(-x, y) for x, y in half[-2:0:-1]]
    e = c.Workplane().spline(points, periodic=True).val()
    q = [e.positionAt(k / n) for k in range(n)]
    return profile([((q[k].x - q[-k].x) / 2, (q[k].y + q[-k].y) / 2) for k in range(n)], h)


def letters(t, size, x, y, z, deep=.6):
    """Engraving for a face that looks up at height z."""
    f = RELEASE / "tools/fonts/barlow-condensed/BarlowCondensed_700Bold.ttf"
    return c.Workplane().text(t, size, deep + 1, fontPath=str(f)).val().translate((x, y, z - deep))


def bevel(s, r):
    return c.Workplane(obj=s).faces(">Z").edges().fillet(r).val()


# ------------------------------------------------------------------ the fork that holds a servo
# In the servo frame but centred on the case (v = 0 there). It is pushed in from +u.
def fork():
    s = span(14.4, 18, -24, 24, 2.9, 6.5)
    s = s.fuse(slab([(14.4, 2.9), (21, 2.9), (21, 4.4), (18, 6.5), (14.4, 6.5)], "XZ", -9, 18))  # to pull on
    for n in (1, -1):
        # the wedge over the ear, thinner at its tip
        t = slab([(-13, 2.95), (15, 2.65), (15, 6.5), (-12.2, 6.5), (-13, 5.7)], "XZ", 21.4, 3.6).cut(span(8, 14.4, 24.5, 26, 0, 9))
        for v in (21.9, 23.6):  # two thin ribs that give way until the ear sits tight
            t = t.fuse(slab([(-8, 2.95), (-5, EAR - .15), (9, EAR - .15), (9, 2.95)], "XZ", v, .9))
        arm = span(-13, -9, 24.8, 27.4, 2.95, 6.5).fuse(span(-12, 20.5, 26.1, 27.4, 2.95, 6.5), span(16.8, 20.5, 26.1, 28.4, 2.95, 6.5))
        arm = arm.fuse(poly([(7.6, 27.3), (10.35, 28.7), (10.35, 27.3)], 2.95, 6.5))
        t = t.fuse(arm)
        s = s.fuse(t if n > 0 else flip(t, "XZ"))
    return s.clean()


def lugs(near=1, foot=0.0, deep=30.4):
    """Four lugs round the ears, on the wall (w from foot). near: the side the fork comes from."""
    s = []
    for n in (1, -1):
        a, b = sorted((n * 18.6, n * deep))
        s += [span(*sorted((near * 10.5, near * 14)), a, b, foot, 9), span(*sorted((-near * 10.5, -near * 13.1)), a, b, foot, 9)]
    return s


def slots():
    return [span(-13.7, 15, *sorted((n * 21.2, n * 27.7)), 2.5, 6.6) for n in (1, -1)]


def window(depth, grip, ceiling=None):
    """Hole for the case and the thin ribs in it, grip long, that take up the last play: (cut, add).
    ceiling: the side that is on top while printing, "u-" or "v+". No ribs there, and higher ones opposite."""
    a, b = WIDTH / 2 + GAP, CASE / 2 + GAP
    h = span(-a, a, -b, b, -depth, 30)
    ribs = []
    high = lambda side: 0 if side == ceiling else .7 if ceiling and side[0] == ceiling[0] else .35
    for n in (1, -1):
        for v in (-14, 14):
            if t := high("u+" if n > 0 else "u-"):
                ribs.append(poly([(n * (a + .3), v - .7), (n * (a - t), v), (n * (a + .3), v + .7)], -grip + .6, -.6))
        for u in (-6, 6):
            if t := high("v+" if n > 0 else "v-"):
                ribs.append(poly([(u - .7, n * (b + .3)), (u, n * (b - t)), (u + .7, n * (b + .3))], -grip + .6, -.6))
    return h, ribs


def hold_servo(s, place, depth, grip, near=1, foot=0.0, trim=None, ceiling=None):
    """Put window, lugs and fork slots into a wall. place: servo frame (case centred) to the part's frame."""
    h, ribs = window(depth, grip, ceiling)
    for o in lugs(near, foot):
        s = s.fuse(place(o))
    s = s.cut(place(h))
    for o in slots():
        s = s.cut(place(o if near > 0 else rz(o, 180)))
    if trim is not None:
        s = s.cut(trim)
    for o in ribs:
        s = s.fuse(place(o))
    return s


# ------------------------------------------------------------------ the disc on a servo and the seat of a leg part on it
POCKET = 4.0  # room for the head of the centre screw and its washer
WEB, HEAD = 5.5, 6.1  # plate under the screw heads: M3 x 8 then goes through all 2 mm of the disc. Room for a head of 5.5


def ring():
    """u, v of the four screws."""
    a = DISC["ring"] / 2 * math.sqrt(.5)
    return [(a, a), (-a, a), (-a, -a), (a, -a)]


def horn():
    """The aluminium disc on the servo's shaft."""
    d = DISC
    s = cyl(0, 0, -d["thick"], 0, d["d"]).fuse(cyl(0, 0, -d["high"], 0, d["hub"]))
    return cut(s, cyl(0, 0, -20, 9, d["bore"]), *[cyl(u, v, -20, 9, 2.6) for u, v in ring()]).clean()


def seat():
    """What a leg part must lose: four screws with their heads, and a pocket for the head of the screw that holds the disc on the servo.
    The 2 mm hex key reaches that one through a small hole. The pocket's ceiling closes in three layers that each bridge from
    side to side (a slot, a square, the hole), so no line hangs in the air while printing."""
    d, z, t = 7.8, POCKET, .2
    pocket = cyl(0, 0, -9, z, d)
    steps = [cyl(0, 0, z - .01, z + t, d).intersect(span(-1.7, 1.7, -9, 9, 0, 9)), span(-1.7, 1.7, -1.7, 1.7, z, z + 2 * t), cyl(0, 0, z, 40, 3.4)]
    return join(pocket, *steps, *[cyl(u, v, -9, 40, 3.3) for u, v in ring()], *[cyl(u, v, WEB, 40, HEAD) for u, v in ring()])


# ------------------------------------------------------------------ body
def keel():
    s = block(0, 0, FLOOR + 1.3, 2 * EAR_A, 2 * HALF, 2.6, 2)
    s = s.cut(block(0, 0, FLOOR + 2.8, 104, 2 * HALF - 6, 2, 2))
    s = s.cut(span(-54, 54, -18.2, 18.2, -30, -10))  # battery door
    for y in (-11, 11):
        s = s.cut(slab([(-53.9, -17.8), (-55.3, -17.8), (-53.9, -19.2)], "XZ", y - 4.5, 9))
    for i in (1, -1):
        for x in (-37, 0, 37):
            s = s.cut(block(x, i * 32.5, FLOOR, 24, 13, 8, 4))
    end = c.Workplane(obj=block(0, (FLOOR + RAIL_TOP) / 2, -2.5, 2 * HALF, RAIL_TOP - FLOOR, 5)).val()
    end = end.cut(block(0, 18, 0, 24, 30, 12, 6))
    for i in (1, -1):
        s = s.fuse(rz(face(end).translate((EAR_A, 0, 0)), 90 - 90 * i))
        wall = block(0, -(FLOOR + RAIL_TOP) / 2, 0, 2 * EAR_A - 6, RAIL_TOP - FLOOR, 2)
        for x in (-38, 0, 38):
            wall = wall.cut(block(x, -10, 0, 30, 40, 8, 6))
        s = s.fuse(side(wall).translate((0, (HALF - 1) * i, 0)))
        s = s.fuse(span(-59, 59, *sorted((i * 18.2, i * 20)), FLOOR, -11))  # rail beside the pack: guide and stiffener
    # one corner, front left, then its mirror images
    corner = block(EAR_A - 7.3, 31, 9.5, 5.4, 26, 59)
    corner = corner.fuse(slab([(59.2, -19), (59.2, -2), (54.2, -2), (40, -18.3), (40, -19)], "XZ", 41.7, 2.6))
    # wedges below the upper lugs, so that nothing hangs in the air while printing
    for u0, u1 in ((10.5, 14), (-13.1, -10.5)):
        corner = corner.fuse(slab([(EAR_A - .1, OFFSET + 18.7), (EAR_A + 9, OFFSET + 18.7), (EAR_A - .1, OFFSET + 9.6)], "XZ", ROLL + u0, u1 - u0))
        corner = corner.fuse(span(EAR_A - .1, EAR_A + 9, ROLL + u0, ROLL + u1, FLOOR, -8.6))
    # post with its tie to the wall, teeth for the bar, spring hook for the main board
    x = 18.3
    post = block(x, 27.3, (FLOOR + DECK) / 2, 7.4, 7.4, DECK - FLOOR).fuse(span(14.6, 17, 30, 43.5, FLOOR, 31), span(x - 3.7, x + 3.7, 18.2, 24, FLOOR, -4))
    post = post.cut(cyl(23.1, 24.2, DECK - 3.5, DECK + 9, 4.6))  # solder of the leg feeds J6 to J9
    post = post.cut(span(17.4, 30, 29.6, 31.2, 15, 40)).fuse(span(17.6, 22, 29, 32.35, 6, 15), span(17.6, 22, 30.75, 32.35, 6, 36.4))
    post = post.fuse(slab([(30.9, 34.75), (29.85, 34.75), (29.85, 35.2), (30.9, 36.4)], "YZ", 17.6, 4.4))
    post = post.fuse(cyl(x, 27.3, DECK - 1, DECK + 1.5, 2.3))
    for k in range(10):
        z = 10.2 + 2 * k  # flat on top: the bar can go down and not up
        post = post.cut(slab([(23.5, z), (24.5, z + 1), (24.5, z + 1.3), (23.5, z + 1.4)], "YZ", x - 5.5, 11))
    corner = corner.fuse(post)
    corner = corner.fuse(side(cyl(19, 0, 0, 3.4, 4)).translate((0, HALF - .1, 6)))  # peg for the side blade, on a 45 degree foot
    corner = corner.fuse(slab([(HALF - .1, 5.5), (HALF + 3.3, 5.5), (HALF + 3.3, 4.4), (HALF - .1, 1.0)], "YZ", 17.8, 2.4))
    for m in (lambda o: o, lambda o: flip(o, "YZ")):
        s = s.fuse(m(corner), m(flip(corner, "XZ")))
    for f in (1, -1):
        for k in (1, -1):
            def place(o, f=f, k=k):
                o = face(o).translate((EAR_A, ROLL, OFFSET))
                o = o if k > 0 else flip(o, "XZ")
                return o if f > 0 else flip(o, "YZ")
            trim = span(EAR_A - .2, EAR_A + 1.9, 10, 50, 38.95, 45)  # the hood's end stands here
            trim = trim if k > 0 else flip(trim, "XZ")
            s = hold_servo(s, place, 10.4, 10, 1, -.1, trim if f > 0 else flip(trim, "YZ"), "v+")
            name = letters("FR"[f < 0] + "LR"[k < 0], 7.5, 0, 0, 0, .5)
            s = s.cut((rx(name, 90) if k < 0 else rz(rx(name, 90), 180)).translate((f * 51, k * HALF, 34.4)))
    return s.clean()


def door():
    """Hook the two tongues in at the tail, push up at the nose, it clicks. A fingernail opens it."""
    s = span(-53.7, 47.6, -17.9, 17.9, FLOOR, FLOOR + 2.4, 2)
    for x in range(-42, 40, 12):
        s = s.cut(link(x, -10, x, 10, 1.8, -30, 0))
    for y in (-11, 11):
        s = s.fuse(span(-53.7, -51.5, y - 4, y + 4, FLOOR, -16.25), span(-56.6, -51.5, y - 4, y + 4, -17.75, -16.25), slab([(-52.5, -17.74), (-54.7, -17.74), (-53.7, -18.74), (-52.5, -18.74)], "XZ", y - 4, 8))
    s = s.fuse(span(47, 53.6, 13.5, 17.9, FLOOR, -16.5), span(51.6, 53.6, -7, 17, FLOOR, -16.5))
    hook = slab([(53.5, -17.75), (55.1, -17.75), (55.1, -17.3), (54.2, -16.2), (53.2, -16.2), (53.2, -17.75)], "XZ", -7, 11)
    s = s.fuse(hook).cut(span(50, 52.6, -5, 2, -30, FLOOR + 1.6))
    return s.cut(rx(letters("FRONT >", 7, 0, 0, 0, .4), 180).translate((26, 14.4, FLOOR))).clean()


def bar():
    """Two of these hold the battery down and carry the two fuse holders of the battery and the boards. Drawn for a battery 20 mm high."""
    z = PACK[3] + PACK[2] / 2 + .2
    pts = [(-22.9, z), (22.9, z), (22.9, 21.8), (24.2, 23.05), (24.2, 23.4), (22.9, 23.5), (22.9, 27.5), (21.7, 27.5), (21.7, z + 3.4), (20.9, z + 2.6)]
    s = slab(pts + [(-u, v) for u, v in pts[:1:-1]], "YZ", -4.5, 9)
    return s.clean()


PACK = (101, 30, 20, -6.1)  # LiFe battery, two cells, 2100 mAh: length, width, height, height of its middle
LEVER = (18.8, 30.1, 8.6)  # WAGO 221-415 with .2 mm of room: depth, width, height
LEVER_Z = 9  # height of its middle
ALARM = (24.6, 39.6, 11)  # battery alarm for 1 to 8 cells
BUTTON, BUTTON_V = 7.2, -8  # hole for a small push button with a 7 mm thread, and its height
SWITCH, SWITCH_V = (28.6, 22.0), 16.8  # hole for a KCD4 rocker switch, and its height


def cradle():
    """Fills the window in the side wall and holds a lever connector for five wires, levers outside. Hook it in below, press above.
    Drawn in the robot, on the left; it fits the right side turned round."""
    y, z, mid = HALF, 10, LEVER_Z
    s = span(-14.5, 14.5, y - 2, y, z - 19.7, z + 19.7).fuse(span(-14.4, 7.2, y - 3, y - 1.9, mid - 17.5, mid + 17.5))
    s = s.intersect(side(block(0, -z, 0, 29, 39.4, 20, 5.7)).translate((0, y, 0)))
    s = s.fuse(span(-14.4, -13, y - 10.5, y - 2.9, mid - 11, mid + 11))  # its back stop
    for n in (1, -1):
        s = s.fuse(span(-14.4, 1.4, y - 8, y - 2.9, *sorted((mid + n * LEVER[1] / 2, mid + n * (LEVER[1] / 2 + 1.7)))))
        s = s.cut(span(2.8, 5.8, y - 9, y + 1, *sorted((mid + n * (LEVER[1] / 2 + .1), mid + n * (LEVER[1] / 2 + 1.8)))))  # cable tie
        a, b = sorted((n * 2, n * 9.5))
        s = s.fuse(span(a, b, y - 4, y - 1.9, z - 19.6, z - 18.2), slab([(y - 2.3, z - 18.2), (y - 2.3, z - 21.6), (y - 3.4, z - 21.6), (y - 4, z - 21), (y - 4, z - 18.2)], "YZ", a, b - a))  # tongues behind the wall
    # a spring arm along the top edge, free at its right end, with the tooth that catches behind the wall and a nick to press it down again
    s = s.fuse(span(-12, 9.4, y - 4, y - 1.9, z + 18.2, z + 19.65), slab([(y - 2.2, z + 19.4), (y - 2.2, z + 20.5), (y - 2.55, z + 20.5), (y - 4, z + 19.2)], "YZ", 2, 6.5))
    s = s.cut(span(-10, 10.4, y - 5, y + 1, z + 17.2, z + 18.2), span(9.4, 10.4, y - 5, y + 1, z + 17.2, z + 21), span(5.4, 9.5, y - .9, y + 1, z + 18.9, z + 21))
    s = s.cut(span(2.8, 5.8, y - 1.5, y + 1, mid - LEVER[1] / 2 - 1.8, mid + LEVER[1] / 2 + 1.8))  # the tie lies in the face
    return s.cut(span(-12.2, 1.2, y - 5, y + 1, mid - 14, mid + 14)).clean()  # room for the levers


def hood():
    s = bevel(block(0, 0, RAIL_TOP + 8.6, 2 * EAR_A + 3, 2 * HALF + 2, 17, 12), 9)
    s = s.cut(bevel(block(0, 0, RAIL_TOP + 4.7, 2 * EAR_A - 1, 2 * HALF - 2, 21.6, 10.4), 7.4))
    for x in (-36, -28, -20, -12, 12, 20, 28, 36):
        s = s.cut(link(x, -14, x, 14, 1.8, RAIL_TOP + 5, RAIL_TOP + 40))
    inside = bevel(block(0, 0, RAIL_TOP + 4.7, 2 * EAR_A - .4, 2 * HALF - 1.4, 22, 10.6), 7.6)  # nothing may show outside
    for n in (1, -1):
        for x in (-33, 33):
            tab = slab([(40.3, 29.6), (40.3, 46.2), (37.6, 48.6), (37.6, 53), (43.4, 53), (43.4, 44.6), (41.7, 42.6), (41.7, 29.75), (42.75, 29.75), (42.75, 29.4), (41.6, 27.6), (40.3, 27.6)], "YZ", x - 4, 8)
            tab = tab.intersect(join(inside, span(-60, 60, -43.4, 43.4, 20, 40)))
            s = s.fuse(tab if n > 0 else flip(tab, "XZ"))
    return s.clean()


def blade():
    pts = [(-59, 3), (-55, -10), (-28, -13), (-12, -4), (15, -4), (39, -13), (55, -10), (59, 3), (52, 13), (0, 15), (-51, 13)]
    s = bevel(profile(pts, 4.6), 2.6)
    for x in (-19, 19):
        h = cyl(x, 2, -1, 3.6, 4.35)
        for a in (-90, 30, 150):  # three thin ribs grip the peg
            h = h.cut(block(x + 2.1 * math.cos(math.radians(a)), 2 + 2.1 * math.sin(math.radians(a)), 1.5, .7, .7, 9))
        s = s.cut(h, slab([(2, -1), (7.5, -1), (7.5, 0), (3.9, 3.6), (2, 3.6)], "YZ", x - 1.5, 3))  # room for the peg's foot, below
    return s.clean()


POD, LENS, PODZ, BACK = 34, 29.6, 11.5, 1.9  # shell depth in the release, camera height, centre height; it now reaches the wall


def shell(front=True):
    s = block(0, PODZ, (POD - BACK) / 2, 33, 62, POD + BACK, 4).cut(block(0, PODZ, POD / 2, 29.4, 58, POD + 9, 1))
    bar_ = block(0, 6, 7, 31, 10, 3.6).fuse(block(0, 6, 12, 23, 10, 10))
    for n in (1, -1):
        bar_ = bar_.cut(link(n * 8, 4, n * 8, 8, 1.6, -9, 40))
        for v in (-3, 27):  # grooves the lids click into
            s = s.cut(poly([(n * 14.6, 27.0), (n * 15.2, 27.6), (n * 15.2, 28.4), (n * 14.6, 29.0)], -5, 5).rotate((0, 0, 0), (1, 0, 0), 90).translate((0, v, 0)))
    s = s.fuse(bar_ if front else join(block(0, 3.5, 7, 31, 5, 3.6), *[slab([(n * 15, 8.7), (n * 15, 13.4), (n * 10.3, 8.7)], "XZ", 1, 5) for n in (1, -1)])).cut(block(0, PODZ - 31, 21, 24, 12, 16, 3))
    # stiff tongue below: over the lower edge of the wall's window
    s = s.fuse(span(-.6, 4, 1.2, 5.4, .6, 5.3), span(-.6, 4, -18, 5.4, -BACK, .7), slab([(-.6, .7), (4, .7), (4, -9.2), (-4, -9.2), (-4, -2.7)], "XZ", 3.3, 2.1), span(-4, 4, 1.2, 5.4, -9.2, -7.4))
    # spring above: snaps behind its upper edge
    arm = span(-1.5, 6, 31.2, 32.6, -9.0, 19).fuse(span(-1.5, 6, 31.2, 41, 15.5, 19))
    arm = arm.fuse(slab([(32.5, -7.15), (33.7, -7.15), (33.7, -7.5), (32.5, -9.0)], "YZ", -1.5, 7.5))
    s = s.cut(span(-20, 20, 38.9, 50, -4, -.1))  # the hood's edge
    s = s.cut(span(-11.8, 11.8, -18.6, -17, 20, 50))  # lets the USB sockets of the camera board pass
    return s.fuse(arm).clean()


def lid(front):
    s = bevel(block(0, PODZ, 1.25, 32, 61, 2.5, 3.5), 1.3)
    for n in (1, -1):
        for v in (-3, 27):
            leg = span(13.3, 14.5, v - 4, v + 4, -9.4, .5).fuse(slab([(14.4, -5.2), (14.95, -5.8), (14.95, -6.2), (14.4, -7.4)], "XZ", v - 4, 8))
            s = s.fuse(leg if n > 0 else flip(leg, "YZ"))
    if not front:
        return s.cut(block(0, SWITCH_V, 1, SWITCH[1], SWITCH[0], 8), cyl(0, BUTTON_V, -5, 7, BUTTON)).clean()  # the switch clicks in from outside
    s = s.cut(block(-.4, TOF, 1, 11.6, 14.6, 8, 2)).cut(cyl(0, LENS, -5, 7, 10.5)).cut(c.Solid.makeCone(5.25, 7.2, 1.95, (0, LENS, .56)))
    for y, z in ((8, -14.5), (6.7, 19)):
        for n in (1, -1):
            s = s.fuse(block(n * y, z, -4, 4.4, 4.4, 10))
    for n in (1, -1):  # slots for the nose clip
        s = s.cut(block(n * 8.35, -4.4, 1, 1.9, 6.4, 8))
    return s.clean()


TOF = -4.4  # height of the middle of the distance sensor's board on the front lid


def tof_board(gap=0.0):
    """Outline of the ready-made GY-530 board (VL53L0X, version 2): 10.7 to 11.9 wide, 15.5 high, an ear with a hole above and below, 25.1 in all."""
    b = block(0, TOF, .8 + gap / 2, 11.9 + gap, 15.5 + gap, 1.6 + gap, .4)
    for n in (1, -1):
        b = b.fuse(link(0, TOF + n * 5, 0, TOF + n * 10.05, 2.5 + gap / 2, 0, 1.6 + gap))
    return b


def nose_clip():
    """Holds the distance sensor's board on the front lid. Local frame of the lid, whose face is at 2.5."""
    s = block(0, TOF, 4.1, 18.6, 28.4, 3.2, 1.5).cut(tof_board(.4).translate((0, 0, 2.4)), block(-.6, TOF, 5, 11.0, 13.6, 9, 1))
    for n in (1, -1):
        leg = span(7.7, 9, -7.2, -1.6, -1.2, 3).fuse(slab([(8.9, -.1), (9.75, -.1), (9.75, -.4), (8.9, -1.2)], "XZ", -7.2, 5.6))
        s = s.fuse(leg if n > 0 else flip(leg, "YZ"))
    return s.clean()


# ------------------------------------------------------------------ legs
PLATE = EAR_A + STACK  # inner face of the carrier


def carrier(left=True):
    """Front left (the same part serves rear right), or its mirror image. Drawn in the robot. Plate on the shoulder's disc, frame for the hip servo.
    Its four screws go in before the hip servo does."""
    z0, zh, E, p = -21.5, 63, EAR_H, PLATE
    s = poly([(p, 22), (p + 11, 22), (p + 11, E - 13), (p + 15, E - 5), (120.2, E - 5), (120.2, E), (p + 7, E), (p, E - 7)], z0, z0 + zh)
    s = s.fuse(face(cyl(0, 0, 0, 11, 23)).translate((p, ROLL, 0)))
    for z in (z0, z0 + zh - 3):
        s = s.fuse(poly([(p + 5, 21.999), (p + 11, 21.999), (120.2, E - 5.1), (120.2, E - 4), (p + 5, E - 4)], z, z + 3))
    s = s.fuse(span(p + 10, 101, 22, E - 4.5, -21.5, OFFSET - CASE / 2 - .5))  # rib below the hip servo
    for z in (OFFSET - 30.4, OFFSET + 18.6):  # wedge under the inner lugs, for printing without supports there
        s = s.fuse(poly([(93, E - 7), (93, E + 9), (92.9, E + 9), (p, E + 9 - 92.9 + p), (p, E - 7)], z, z + 11.8))
    hip = lambda o: side(rz(o, 180)).translate((HIP, EAR_H, OFFSET))
    s = hold_servo(s, hip, 30, 5, -1, -.1, None, "u-")
    s = s.cut(slab([(21, 16), (21, 42), (28, 42)], "YZ", p - 5, 20), at_shoulder(seat()))  # room beside the end cover
    s = s if left else flip(s, "XZ")
    return s.cut(letters("FL+RR" if left else "FR+RL", 8, 104.5, (E - 7.5) * (1 if left else -1), z0 + zh)).clean()


def at_shoulder(o):  # leg part frame -> robot, front left, shoulder straight
    return face(rz(o, -90)).translate((EAR_A + STACK, ROLL, 0))


THIGH_IN = 0  # inner face of the thigh
HUB_T = 10.4  # its thickness at the hip


def thigh(left=True):
    z0, z1, rim = THIGH_IN, HUB_T, T + 2.5
    half = [(12, -11.5), (17, -4), (17.4, 14), (17.4, 28), (17.6, 40), (16.6, 62), (15, 80)]
    out = mirrored([(0, -14)] + half + [(0, 97)], 30).intersect(join(span(-30, 30, -30, 78, -5, 30), block(0, 74.2, 5, 28, 40, 60, 5)))
    s = out.intersect(slab([(-40, z0), (120, z0), (120, rim), (34.2, rim), (34.2 - rim + z1, z1), (-40, z1)] if rim > z1 else [(-40, z0), (120, z0), (120, rim), (34.2, rim), (34.2 - z1 + rim, z1), (-40, z1)], "YZ", -40, 80))
    s = s.fuse(block(0, 74.2, 2.5, 28, 40, 60, 5).intersect(span(-30, 30, 70, 120, z0, rim)))  # under the rear lugs
    s = s.cut(span(-10.45, 10.45, 34.2, 120, T, 30), span(-10.45, 10.45, 32.9, 35, z1, 30))  # trough at the height of the ears
    knee = lambda o: rz(o, 180).translate((0, L - OFFSET, T))
    # the fork comes from the tail side, so the lowest corner of a folded leg is the smooth one
    s = hold_servo(s, knee, T - z0 + 1, T - z0, 1, 2)
    s = s.intersect(join(span(-30, 30, -30, 80, -5, 30), block(0, 74.7, 5, 28.2, 41, 60, 2.6)))
    for n in (1, -1):
        s = s.cut(link(n * 9.5, 32.4, n * 9.5, 33.6, 1.5, -5, 30))  # cable tie
    s = s.cut(seat())
    for v in COWL_PEGS:
        s = s.fuse(cyl(0, v, z1 - .5, z1 + 3, 3.4))
    s = s.cut(dimple(*MARK, z0))
    s = s if left else flip(s, "YZ")
    return s.cut(letters("L" if left else "R", 9, -13 if left else 13, 15, z1)).clean()


COWL_PEGS = (-10.6, 24)


def cowl():
    cap = [(0, -20), (16, -11), (19.5, 4), (15, 24), (9, 32), (0, 35)]
    s = bevel(mirrored(cap, 9), 6.4)
    core = mirrored([(x * .88, 7.5 + (y - 7.5) * .92) for x, y in cap], 7.2)
    s = s.cut(c.Workplane(obj=core).faces(">Z").edges().chamfer(4.6).val())
    whole = bevel(mirrored(cap, 9), 6.4)
    for y in COWL_PEGS:
        boss = cyl(0, y, 0, 9, 7.4).intersect(whole)
        h = cyl(0, y, -1, 3.6, 3.75)
        for a in range(3):
            h = h.cut(block(1.85 * math.cos(a * 2.0944), y + 1.85 * math.sin(a * 2.0944), 1.5, .6, .6, 9))
        s = s.fuse(boss).cut(h)
    return s.clean()


SHIN_T = 9.0  # its thickness at the knee: the screw heads end half a millimetre below the face


def shin():
    z1 = SHIN_T
    half = [(11.5, -11.5), (17, -4.5), (17.4, 12), (16.4, 27), (11, 40), (7.2, 58), (7.8, 78)]
    e = c.Workplane().spline([(0, -13.5)] + half + [(0, 86)] + [(-x, y) for x, y in half[::-1]], periodic=True).val()
    s = poly([(p.x, p.y) for p in (e.positionAt(k / 90) for k in range(90))], 0, z1)
    s = s.intersect(slab([(-40, 0), (-40, z1), (29, z1), (36, 3), (110, 3), (110, 0)], "YZ", -40, 80))
    h = [(1.6, 74), (2.8, 46), (9, 31), (9, 21)]
    spine = poly(h + [(-x, y) for x, y in h[::-1]], 0, 14).intersect(slab([(20, 0), (20, z1), (40, z1), (74, 6), (74, 0)], "YZ", -40, 80))
    s = s.fuse(spine).cut(seat())
    s = s.fuse(cyl(0, FOOT, 0, 10, 16)).cut(dimple(0, FOOT, 0))
    groove_ = cyl(0, FOOT, 4, 6, 30).cut(cyl(0, FOOT, 0, 10, 14))  # the sole's rib sits here
    return s.cut(groove_.cut(span(-30, 30, 0, FOOT - 3.4, 0, 10))).clean()


def sole():
    """Soft tread, printed in TPU 95A. Pull it over the foot, its rib snaps into the groove."""
    s = cyl(0, FOOT, 0, 10, 20).cut(cyl(0, FOOT, -1, 11, 15.8)).fuse(cyl(0, FOOT, 4.1, 5.9, 17).cut(cyl(0, FOOT, -1, 11, 14.2)))
    return s.cut(poly([(0, FOOT + 3), (-30, FOOT - 14), (-30, FOOT - 60), (30, FOOT - 60), (30, FOOT - 14)], -1, 11)).clean()


# ------------------------------------------------------------------ a tool: the gauge that shows the exact middle of the servos
MARK = (9, 89.5)  # u, v of the dimple on the inside of a thigh. The other one is in the middle of the foot


def dimple(u, v, z):
    return c.Solid.makeCone(2.3, .9, 1.2, c.Vector(u, v, z), c.Vector(0, 0, 1))


def marks():
    """Where the dimples of a front left leg are when all three servos stand in their middle: thigh, foot."""
    a, h, k = (math.radians(q) for q in (A0, H0, K0))
    u, x = np.array([0, math.cos(a), math.sin(a)]), np.array([1.0, 0, 0])
    down = np.array([0, math.sin(a), -math.cos(a)])
    thigh_, shin_ = down * math.cos(h) - x * math.sin(h), down * math.cos(h - k) - x * math.sin(h - k)
    at = np.array([HIP, ROLL, 0]) + (EAR_H - ROLL + STACK) * u
    return at + MARK[0] * np.cross(thigh_, u) + MARK[1] * thigh_ + THIGH_IN * u, at + L * thigh_ + (T + STACK) * u + FOOT * shin_


def gauge(left=True):
    """For the legs FL and RR, or FR and RL. The robot lies on its back, the tab goes into a slot of the belly, the tips point at the dimples of
    thigh and foot with the thickness of a bank card between them. Drawn as it prints: x along the robot, y away from its belly, z to its side."""
    lo, up, belly, far = 20.4, 25.4, -FLOOR, 40.6
    (tx, ty, tz), (fx, fy, fz) = marks()
    near, foot, rear = (tx, -tz), (fx, -fz), (2 * HIP - tx, -tz)  # a rear thigh leans the other way in the gauge
    s = span(14, 58, belly + .02, belly + 6.5, lo, far)
    tab = block(0, 0, 0, 23.5, 12.5, 9, 3.8).translate((37, 32.5, 0))  # x, z of the slot
    tab = c.Workplane(obj=tab).val().rotate(c.Vector(0, 32.5, 0), c.Vector(1, 32.5, 0), 90)
    tab = tab.translate((0, belly - 32.5 + 1.0, 32.5)).intersect(span(20, 54, belly - 2.3, belly + 2, 0, 60))
    tab = tab.cut(slab([(belly + .01, 26), (belly - 2.4, 26), (belly - 2.4, 28.7)], "YZ", 20, 34))  # 45 degrees underneath, to print it
    s = s.fuse(tab)
    for p, q in (((20, belly + 5.1), near), ((53, belly + 5.1), near), (near, foot), (foot, rear), (near, rear)):
        s = s.fuse(link(*p, *q, 5, lo, up))
    for (x, y), top, steps in ((near, ty - .8, ((up, 6.5), (40, 3))), (rear, ty - .8, ((up, 6.5), (40, 3))), (foot, fy - 1, ((up, 8), (55, 4)))):
        steps = [*steps, (top, 1.5)]
        s = s.fuse(cyl(x, y, lo, up, 2 * steps[0][1]))
        for (z0, r0), (z1, r1) in zip(steps, steps[1:]):
            s = s.fuse(c.Solid.makeCone(r0, r1, z1 - z0, c.Vector(x, y, z0), c.Vector(0, 0, 1)))
    s = s if left else flip(s, "YZ")
    n = 1 if left else -1  # beside each short tip the leg it belongs to; one foot serves both
    return s.cut(letters("FL" if left else "FR", 7, n * (near[0] + 13), near[1], up)).cut(letters("RR" if left else "RL", 7, n * (rear[0] - 13), rear[1], up)).clean()


def ribs_carrier(left=True):
    """In the servo's window, and two combs between the inner and the outer lugs. They only touch: snap them out after printing."""
    E = EAR_H
    x0, x1 = HIP - 10.25 + .22, HIP + 10.25 - .22
    q = span(x0, x1, E - 2.9, E - 2.05, OFFSET - 19.5, OFFSET + 19.5)
    for z in (-16.5, -8, 0, 8, 16.5):
        q = q.fuse(span(x0, x1, E - 4.7, E - .3, OFFSET + z - .42, OFFSET + z + .42))
    q = cut(q, *[block(HIP - n * 10, E - 2.5, OFFSET + v, 3, 9, 3) for n in (1, -1) for v in (-14, 14)])
    s = [q if left else flip(q, "XZ")]
    x0, x1 = HIP - 10.5 + .22, HIP + 10.5 - .22
    for n in (1, -1):
        a, b = sorted((OFFSET + n * 19, OFFSET + n * 30))
        q = span(x0, x1, E + 7.4, E + 8.25, a, b)
        for z in np.linspace(a, b - .85, 4):
            q = q.fuse(span(x0, x1, E + .6, E + 8.25, z, z + .85))
        s.append(q if left else flip(q, "XZ"))
    return s


def ribs_shell():
    """Under the rest of the camera board and under the root of the upper spring."""
    q = span(-.4, .4, 1.4, 10.6, 17.22, POD)
    for y in np.linspace(1.4, 9.8, 4):
        q = q.fuse(span(-9.6, 9.6, y, y + .8, 17.22, POD))
    r = span(1.85, 2.65, 31.4, 39.6, 19.22, POD)
    for y in (31.4, 35, 38.6):
        r = r.fuse(span(-1.3, 5.8, y, y + .8, 19.22, POD))
    return [q, r]


def tags():
    """Twelve marks for the servo cables, the same as beside their sockets on the main board: 0 to 9, A, B. Raised digits, so that no small
    islands stand inside them while printing. 6 and 9 are underlined. The flat cable goes in sideways, wire by wire."""
    f, s = str(RELEASE / "tools/fonts/barlow-condensed/BarlowCondensed_700Bold.ttf"), []
    for n in range(12):
        t = span(0, 21, 0, 12, 0, 2.4, 1.5).cut(span(15.2, 17.1, 3.4, 8.6, -1, 4), span(16.5, 24, 3.4, 5, -1, 4))
        t = t.fuse(c.Workplane().text("0123456789AB"[n], 9 if n in (6, 9) else 11, .85, fontPath=f).val().translate((7.2, 7 if n in (6, 9) else 6, 2.35)))
        if n in (6, 9):
            t = t.fuse(span(4.4, 10, 1.2, 2.2, 2.3, 3.2))
        s.append(t.translate((n % 4 * 24, n // 4 * 15, 0)))
    return c.Compound.makeCompound(s)


# ------------------------------------------------------------------ first things to print
def test_frame():
    s = block(0, 0, -2.5, 34, 64, 5, 3)
    return hold_servo(s, lambda o: o, 6, 5, 1, -.1).clean()


def test_seat():
    """For the first disc: do the four screws find their threads, are their heads below the face, does the disc run free?"""
    return cyl(0, 0, 0, SHIN_T, 27).cut(seat()).clean()


# name: (maker, how many, turn that puts it flat on the bed, thin ribs printed along with it)
flat, over, none = (lambda o: o), (lambda o: rx(o, 180)), (lambda: [])
PARTS = {
    "00_test_frame": (test_frame, 1, flat, none), "00_test_seat": (test_seat, 1, flat, none),
    "01_keel": (keel, 1, flat, none), "02_door": (door, 1, flat, none), "02_bar": (bar, 2, lambda o: ry(o, -90), none), "02_cradle": (cradle, 2, lambda o: rx(o, -90), none),
    "03_carrier_FL_RR": (carrier, 2, lambda o: ry(o, -90), ribs_carrier),
    "04_carrier_FR_RL": (lambda: carrier(False), 2, lambda o: ry(o, -90), lambda: ribs_carrier(False)),
    "05_thigh_left": (thigh, 2, flat, none), "05_thigh_right": (lambda: thigh(False), 2, flat, none),
    "06_cowl": (cowl, 4, flat, none), "07_shin": (shin, 4, flat, none), "07_sole": (sole, 4, flat, none),
    "08_hood": (hood, 1, over, none), "09_blade": (blade, 2, lambda o: rz(o, 90), none), "10_front_shell": (shell, 1, over, ribs_shell), "10_rear_shell": (lambda: shell(False), 1, over, lambda: ribs_shell()[1:]),
    "11_front_lid": (lambda: lid(True), 1, over, none), "12_rear_lid": (lambda: lid(False), 1, over, none), "13_nose_clip": (nose_clip, 1, over, none),
    "14_fork": (fork, 12, over, none), "15_cable_tags": (tags, 1, flat, none),
    "16_gauge_FL_RR": (gauge, 1, flat, none), "16_gauge_FR_RL": (lambda: gauge(False), 1, flat, none),
}


def mesh(s, fine=.03, turn=.15):
    v, f = s.tessellate(fine, turn)
    m = tr.Trimesh([a.toTuple() for a in v], f)
    m.merge_vertices()
    return m


def make(name):
    f, n, turn, ribs = PARTS[name]
    try:
        s = f()
    except Exception as e:  # say which part, a pool hides it
        raise RuntimeError(f"{name}: {e!r}") from e
    want = 12 if "tags" in name else 1
    k = len(s.Solids())
    ok = s.isValid() and k == want
    ribs = ribs()
    assert all(r.intersect(s).Volume() < 1e-6 for r in ribs), name + ": a rib touches the part"
    p = turn(c.Compound.makeCompound([*s.Solids(), *ribs]) if ribs else s)
    b = p.BoundingBox()
    p = p.translate((-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))
    path = HERE / "print" / f"{name}.stl"
    p.exportStl(str(path), tolerance=.02, angularTolerance=.12)
    m = tr.load_mesh(path)
    c.exporters.export(c.Workplane(obj=turn(s)), str(HERE / "step" / f"{name}.step"))
    good = m.is_watertight and m.body_count == want + len(ribs)
    return name, dict(count=n, size=np.round(m.extents, 1).tolist(), cm3=round(float(s.Volume()) / 1000, 2), solids=k, ok=bool(ok and good))


def main():
    names = sys.argv[1:] or list(PARTS)
    for d in ("print", "step"):
        (HERE / d).mkdir(exist_ok=True)
    known = json.loads((HERE / "printed.json").read_text()) if (HERE / "printed.json").exists() else {}
    with Pool(6) as pool:
        for name, r in pool.imap_unordered(make, names):
            known[name] = r
            print(f"{name:18s} {r['count']:2d} x {r['cm3']:7.2f} cm3  {r['size']}  {'ok' if r['ok'] else 'BROKEN, solids ' + str(r['solids'])}", flush=True)
    (HERE / "printed.json").write_text(json.dumps({k: known[k] for k in sorted(PARTS) if k in known}, indent=1))


if __name__ == "__main__":
    main()
