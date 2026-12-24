# SPDX-License-Identifier: GPL-3.0-only
"""sarama r0.1 print set, millimetres. Run with Python 3.12 + cadquery 2.7 + trimesh 5.
Printable geometry is separate from nominal purchase envelopes. Rerunning replaces exports.
"""

import cadquery as c, math, json, trimesh as tr, numpy as np
from pathlib import Path

D = Path(__file__).resolve().parent
P = D.parent / "print"
P.mkdir(exist_ok=True)
# Joint layout. Links 74.4 and 78 mm (1.2 times the SG90 frame, so the home angles carry over),
# hip axes at X +-106, roll axes at Y +-30, ear planes at X +-64.
L = 74.4
FOOT = 78
HIP = 106
ROLL = 30
EAR_A = 64
EAR_H = 49
# MG996R, from the maker's drawing. Case 40.7 x 19.7, ears 2.5 thick on a 49.5 x 10 pattern.
CASE = 40.7
WIDTH = 19.7
GAP = 0.4
PITCH = 49.5
ACROSS = 10
OFFSET = 10.0
BODY = 26.6  # below the ear bearing plane
CROWN = 10.0  # above it
# Flange bearing plane to outside face of fitted nylon horn.
STACK = 21.0
T = 5
EARS = {-1: (-1, -1), 1: (1, -1), -2: (-1, 1), 2: (1, 1)}  # end along the case, side across it

def block(x, y, z, a, b, h, r=0):
    obj = c.Workplane().box(a, b, h)
    if r:
        obj = obj.edges("|Z").fillet(r)
    return obj.val().translate((x, y, z))


def cyl(x, y, z, d, h):
    return c.Solid.makeCylinder(d * 0.5, h, (x, y, z - h * 0.5))


def link(x, y, X, Y, r, h):
    return (
        c.Workplane()
        .center((x + X) / 2, (y + Y) / 2)
        .slot2D(math.hypot(Y - y, X - x) + 2 * r, 2 * r, math.degrees(math.atan2(Y - y, X - x)))
        .extrude(h)
        .val()
    )


def slot(x, y, X, Y, r, h=20, z=-3):
    return link(x, y, X, Y, r, h).translate((0, 0, z))


def rot(s, a):
    return s.rotate((0, 0, 0), (1, 0, 0), a)


def servoCut(s, x, y, vert=False):
    a = CASE + GAP * 2
    b = WIDTH + GAP * 2
    s = s.cut(block(x, y, 0, b if vert else a, a if vert else b, 60))
    for n, m in EARS.values():
        i, j = n * PITCH * 0.5, m * ACROSS * 0.5
        s = s.cut(cyl(x + (j if vert else i), y + (i if vert else j), 0, 3.4, 60))
    return s


def rz(o, t):
    return o.rotate((0, 0, 0), (0, 0, 1), t)


def ry(o, t):
    return o.rotate((0, 0, 0), (0, 1, 0), t)


def face(o):
    return rz(rot(o, 90), 90)  # u -> Y, v -> Z, extrusion -> X


def side(o):
    return rot(o, -90)  # u -> X, v -> -Z, extrusion -> Y


def profile(points, h):
    return c.Workplane().spline(points, periodic=True).close().extrude(h).val()


def mirrored(half, h, n=64):
    """Closed outline from its right half, listed from the lower to the upper centre point.

    The periodic spline is slightly lopsided. Averaging it with its mirror image makes one
    print fit both hands.
    """
    points = half + [(-x, y) for x, y in half[-2:0:-1]]
    e = c.Workplane().spline(points, periodic=True).val()
    q = [e.positionAt(k / n) for k in range(n)]
    even = [((q[k].x - q[-k].x) / 2, (q[k].y + q[-k].y) / 2) for k in range(n)]
    return profile(even, h)


def bevel(s, r):
    return c.Workplane(obj=s).faces(">Z").edges().fillet(r).val()


# Two end bulkheads and a light floor. Stock is concentrated in the four servo frames.
def prism(plane, pts, at, h):
    return c.Workplane(plane, origin=at).polyline(pts).close().extrude(h).val()


# The pack runs lengthwise between the four roll servos, the 6 V converter lies on it and
# Main spans the servo cases above both.
DECK = 33  # underside of Main
FLOOR = -20.5
RAIL_TOP = 39
HALF = 44  # keel half width
tub = block(0, 0, FLOOR + 1.3, 2 * EAR_A, 2 * HALF, 2.6, 2)
# Thin the floor to 1.8 mm between the frames
tub = tub.cut(block(0, 0, FLOOR + 2.8, 104, 2 * HALF - 6, 2, 2))
bulk = block(0, (FLOOR + RAIL_TOP) / 2, -2.5, 2 * HALF, RAIL_TOP - FLOOR, 5)
for i in [-1, 1]:
    bulk = servoCut(bulk, i * ROLL, OFFSET, True)
    for j in [-1, 1]:
        # One strap at each side holds the pack and the converter together
        tub = tub.cut(block(i * 27, j * 20.6, FLOOR, 12, 3, 8, 1.2))
        tub = tub.cut(block(i * 37, j * 33, FLOOR, 24, 13, 8, 4))
        tub = tub.cut(block(0, j * 33, FLOOR, 24, 13, 8, 4))
    tub = tub.cut(block(i * 13, 0, FLOOR, 16, 24, 8, 5))
    tub = tub.cut(block(i * 43, 0, FLOOR, 14, 24, 8, 5))
bulk = bulk.cut(block(0, 18, 0, 24, 30, 12, 6))
for i in [-1, 1]:
    tub = tub.fuse(rz(face(bulk).translate((EAR_A, 0, 0)), 90 - 90 * i))
    # Local v points down once side() has stood the wall up.
    wall = block(0, -(FLOOR + RAIL_TOP) / 2, 0, 2 * EAR_A - 6, RAIL_TOP - FLOOR, 2)
    for x in [-38, 0, 38]:
        wall = wall.cut(block(x, -10, 0, 30, 40, 8, 6))
    tub = tub.fuse(side(wall).translate((0, (HALF - 1) * i, 0)))
    for j in [-1, 1]:
        x = 18.3 * i
        y = j * 27.3
        # Tied to the side wall over its full height, so the tall post cannot sway
        post = block(x, y, (FLOOR + DECK) / 2, 7.4, 7.4, DECK - FLOOR, 1.2)
        post = post.fuse(block(x, j * 36.5, (FLOOR + DECK) / 2 - 1, 2.4, 13, DECK - FLOOR - 2))
        tub = tub.fuse(post).cut(cyl(x, y, DECK - 4, 1.7, 11))
        # Room for the solder of the leg feeds J6 to J9
        tub = tub.cut(cyl(23.1 * i, 24.2 * j, DECK, 4.6, 7))
# One servo frame, front left: 5 mm more stock behind the bulkhead around the case window.
frame = block(EAR_A - 7.3, 31, 9.5, 5.4, 26, 59).cut(
    block(EAR_A - 7, ROLL, OFFSET, 12, WIDTH + 2 * GAP, CASE + 2 * GAP)
)
for j in [-1, 1]:
    # One pocket takes both nuts of an ear. The seat stays 5 mm thick.
    v = OFFSET + j * PITCH / 2
    pocket = link(ROLL - 5, v, ROLL + 5, v, 4.1, 12)
    frame = frame.cut(face(pocket).translate((EAR_A - 17, 0, 0)))
    if j > 0:  # open to the top, no thin bridge
        frame = frame.cut(block(EAR_A - 11, ROLL, v + 5, 12, 18.2, 10))
    for m in [-1, 1]:
        frame = frame.cut(face(cyl(ROLL + m * ACROSS / 2, v, EAR_A - 5, 3.4, 12)))
# Floor gussets at the wall, clear of the lower nuts
web = [(59.2, -19), (59.2, -2), (54.2, -2), (40, -18.3), (40, -19)]
for s in [frame, prism("XZ", web, (0, 43, 0), 2.6)]:
    for t in [s, s.mirror("YZ")]:
        tub = tub.fuse(t, t.mirror("XZ"))
# The lower nuts dip 1 mm into the floor
pocket = link(ROLL - 5, OFFSET - PITCH / 2, ROLL + 5, OFFSET - PITCH / 2, 4.1, 12)
pocket = face(pocket).translate((EAR_A - 17, 0, 0))
for t in [pocket, pocket.mirror("YZ")]:
    tub = tub.cut(t, t.mirror("XZ"))
# Shell. The two thin mounting lips sit on the longitudinal rails.
hood = bevel(block(0, 0, RAIL_TOP + 8.5, 2 * EAR_A + 3, 2 * HALF + 2, 17, 12), 9)
hood = hood.cut(bevel(block(0, 0, RAIL_TOP + 4.6, 2 * EAR_A - 1, 2 * HALF - 2, 21.6, 10.4), 7.4))
for x in [-33, -25, -17, -9, 9, 17, 25, 33]:
    hood = hood.cut(slot(x, -14, x, 14, 1.8, RAIL_TOP + 5, 40))
# side blades sit over lower half of rails
blade = bevel(
    profile(
        [
            (-59, 3),
            (-55, -10),
            (-28, -13),
            (-12, -4),
            (15, -4),
            (39, -13),
            (55, -10),
            (59, 3),
            (52, 13),
            (0, 15),
            (-51, 13),
        ],
        2.4,
    ),
    1.3,
)
# End fairings. Back is open. Adhesive pads at bulkhead above and below cable window.
# Local z extrusion maps to x. Print with distal pad on bed.
POD = 34
LENS = 29.6  # camera axis height
PODZ = 11.5  # centre height
pod = block(0, PODZ, POD / 2, 33, 62, POD, 4)
pod = pod.cut(block(0, PODZ, POD / 2, 29.4, 58, POD + 4, 1))
# Cross bar behind camera board A. The board rests on its foam pad. Part 11 clamps it from the front.
# The bar passes behind the header pins, the boss between the two rows. A tie through the
# slots anchors both leads.
bar = block(0, 6, 7, 31, 10, 3.6).fuse(block(0, 6, 12, 20, 10, 10))
for n in [-1, 1]:
    bar = bar.cut(slot(n * 8, 4, n * 8, 8, 1.6, 40, 0))
pod = pod.fuse(bar)
# USB opening under the camera board, also the lower vent
pod = pod.cut(block(0, PODZ - 31, 21, 24, 12, 16, 3))
lid = bevel(block(0, PODZ, 1.25, 32, 61, 2.5, 3.5), 1.3)
front = lid.cut(block(0, -6, 1, 10.6, 13.6, 8, 2.2))
# Camera window above the range sensor
front = front.cut(cyl(0, LENS, 1, 10.5, 12))
front = front.cut(c.Solid.makeCone(5.25, 7.2, 1.95, (0, LENS, 0.56)))
# Four posts press board A onto its rear pad: the lower pair on the USB shells, the upper pair on
# the module shield beside the camera ribbon. Each carries 0.5 mm foam.
POST = 9
for y, z in [(8, -14.5), (6.7, 19)]:
    for n in [-1, 1]:
        front = front.fuse(block(n * y, z, -POST / 2 + 0.5, 4.4, 4.4, POST + 1))
front = front.clean()
rear = lid.cut(block(0, PODZ, 1, 16, 28, 8, 4))


# L-shaped roll carrier, absolute in the unrotated FL frame. One XY outline, extruded over Z.
# Prints pad down, so the horn seat is the first layer. Gussets carry the corner load past the layer lines.
def plan(z, h, *points):
    return c.Workplane().polyline(points).close().extrude(h).val().translate((0, 0, z))


Z0, ZH = -21.5, 63
br = plan(
    Z0,
    ZH,
    (85, 23),
    (94, 23),
    (94, 38),
    (95, 44),
    (119.5, 44),
    (119.5, 49),
    (91, 49),
    (85, 43),
)
# two flanges carry the roll moment from the horn pad to the ears
for z in [Z0, Z0 + ZH - 3.0]:
    br = br.fuse(plan(z, 3.0, (90, 23), (94, 23), (119.5, 44), (90, 44)))
br = side(
    servoCut(rot(br, 90).translate((0, 0, -EAR_H + 2.5)), HIP, -OFFSET, True)
).translate((0, EAR_H - 2.5, 0))
br = br.cut(face(cyl(ROLL, 0, EAR_A + STACK, 10, 40)))
# Arm screw heads stay on the 5 mm seat. One open slot takes holes from 8.8 to 17.2 mm.
br = br.cut(face(link(ROLL, 8.8, ROLL, 17.4, 3.1, 20).translate((0, 0, EAR_A + STACK + T))))
br = br.clean()
# Wing, cap, shank. Rounded load-bearing outlines with one spline access per link.
RAIL = 3  # raised on the outer face, 0.5 mm below the cowl
half = [(12, -11), (17.5, 4), (19.2, 18), (18.6, 40), (17.2, 62), (16.4, 80), (13, 92)]
wing = mirrored([(0, -17)] + half + [(0, 97)], T + RAIL)
# 45 degree rail ends. The horn end and the servo tip stay at T.
ends = [
    (-40, 0),
    (180, 0),
    (180, T),
    (39, T),
    (39 - RAIL, T + RAIL),
    (6 + RAIL, T + RAIL),
    (6, T),
    (-40, T),
]
wing = wing.intersect(c.Workplane("YZ").polyline(ends).close().extrude(40, both=True).val())
# Open centre for foam and tie, horn screw heads and driver, knee servo ears.
wing = wing.cut(block(0, 32, T + 10, 22, 18, 20, 4)).cut(slot(0, 8.8, 0, 17.4, 3.1, 20, T))
wing = wing.cut(cyl(0, 0, T + 10, 10, 20))
flare = [(-10.9, 31), (10.9, 31), (12.6, 40), (12.6, 100), (-12.6, 100), (-12.6, 40)]
wing = wing.cut(c.Workplane().polyline(flare).close().extrude(20).val().translate((0, 0, T)))
wing = servoCut(wing, 0, L - OFFSET, True).cut(cyl(0, 0, 1, 10, 24))
for n in [-1, 1]:
    wing = wing.cut(slot(n * 9, 23, n * 9, 30, 1.7))
cap = [
    (0, -20),
    (16, -11),
    (19.5, 4),
    (15, 24),
    (9, 32),
    (0, 35),
]
crown = bevel(mirrored(cap, 9), 6.4)
# Hollow from the seat side. 2 mm walls close over a 45 degree shoulder.
core = mirrored([(x * 0.88, 7.5 + (y - 7.5) * 0.92) for x, y in cap], 7.2)
crown = crown.cut(c.Workplane(obj=core).faces(">Z").edges().chamfer(4.6).val())


# The cowl's flat underside rests on 0.5 mm removable foam tape along the two thigh rails.
def poly(points, h):
    return c.Workplane().polyline(points).close().extrude(h).val()


def elevation(points):  # v, w outline swept across the full width
    return face(poly(points, 80)).translate((-40, 0, 0))


def ease(s, r, z, l):  # round the long top edges only
    return s.fillet(
        r, [e for e in s.Edges() if e.BoundingBox().zmin > z and e.BoundingBox().ylen > l]
    )


half = [(8.6, -7), (11, 4), (11.4, 20), (9.2, 42), (7.2, 62), (7.8, 78)]
outline = [(0, -11)] + half + [(0, 86)] + [(-x, y) for x, y in half[::-1]]
# 6 mm seat under both horn screws, then a 3 mm flange to the foot
SEAT = 6
shin = profile(outline, SEAT).intersect(
    elevation([(-40, 0), (-40, SEAT), (24, SEAT), (30, 3), (110, 3), (110, 0)])
)
shin = ease(shin.clean(), 0.6, 2.9, 20)
# Fork carries the load past the screw heads and closes into one spine at v 38.
# Never start the spine behind the second head: that seam peels between layers.
half = [(1.6, 74), (2.6, 38), (7.4, 21), (7.4, 9)]
spine = poly(half + [(-x, y) for x, y in half[::-1]], 14).intersect(
    elevation([(9, 0), (9, SEAT), (13, 10), (27, 10), (74, 6), (74, 0)])
)
shin = shin.fuse(ease(spine.clean(), 0.6, 5.9, 10))
# Head channel follows the purchased horn's true hole positions
shin = shin.cut(link(0, 5, 0, 17.4, 3.1, 20).translate((0, 0, SEAT))).cut(cyl(0, 0, 20, 12, 28))
shin = shin.fuse(cyl(0, FOOT, 5, 16, 10)).cut(cyl(0, 0, 2, 10, 20)).clean()
shin = shin.Solids()[0]
coupon = servoCut(block(0, 0, T / 2, 64, 32, T, 3), 0, 0)
pad = link(0, 0, 0, 18, 9, T).cut(cyl(0, 0, 0, 10, 20))
parts = {
    "00_fit_frame": (coupon, 0),
    "00_fit_arm": (pad, 0),
    "01_keel": (tub, 1),
    "03_carrier_FL_RR": (ry(br, -90), 2),
    "04_carrier_FR_RL": (ry(br.mirror("XZ"), -90), 2),
    "05_thigh": (wing, 4),
    "06_cowl": (crown, 4),
    "07L_shin_FL_RL": (shin, 2),
    "07R_shin_FR_RR": (shin.mirror("YZ"), 2),
    "08_hood": (rot(hood, 180), 1),
    "09_blade": (rot(blade, 90), 2),
    "10_ends": (rot(pod, 180), 2),
    "11_sensor_mount": (rot(front, 180), 1),
    "12_tail": (rear, 1),
}
report = {}
SPACING = 200  # between solids in Printables.step, read again by stepcheck.py
pr = c.Assembly(name="sarama_printables")
for name, (s, n) in parts.items():
    print(name, flush=True)
    s = s.clean()
    bb = s.BoundingBox()
    s = s.translate((-bb.xmin, -bb.ymin, -bb.zmin))
    assert s.isValid() and len(s.Solids()) == 1, name
    path = P / (name + ".stl")
    s.exportStl(str(path), tolerance=0.012, angularTolerance=0.1)
    mesh = tr.load_mesh(path)
    assert mesh.is_volume and mesh.is_watertight and mesh.body_count == 1, name
    # Use the watertight export for print volume. Verify against a second STEP tessellation.
    report[name] = [n, mesh.extents.round(3).tolist(), round(float(mesh.volume) / 1000, 3)]
    pr.add(s, name=name, loc=c.Location(c.Vector(0, len(report) * SPACING, 0)))
print("volume in cm3", sum(v[0] * v[2] for v in report.values()), flush=True)
(D / "print-check.json").write_text(json.dumps(report, indent=1))
pr.export(str(D / "Printables.step"))

asm = c.Assembly(name="sarama")
groups = {}
objects = {}
colors = {
    "ink": "#171b21",
    "black": "#0d1013",
    "gold": "#ffb600",
    "slate": "#353c44",
    "silver": "#899199",
    "jade": "#46dbbf",
    "blue": "#176965",
    "red": "#da572f",
}


def add(name, s, col, g="base"):
    s = s.clean()
    rgb = bytes.fromhex(colors[col][1:])
    asm.add(s, name=name, color=c.Color(*(i / 255 for i in rgb)))
    vertices, faces = s.tessellate(0.025, 0.13)
    mesh = tr.Trimesh([p.toTuple() for p in vertices], faces)
    mesh.visual = tr.visual.TextureVisuals(
        material=tr.visual.material.PBRMaterial(
            baseColorFactor=list(rgb) + [255], metallicFactor=0.05, roughnessFactor=0.42
        )
    )
    groups[name] = g
    objects[name] = mesh


add("Keel", tub, "ink")
add("Hood", hood.translate((0, 0, 0.45)), "gold")
# Nominal envelopes: 2S or 3S 2200 mAh pack and the 6 V servo converter
add("Battery", block(0, 0, -4.1, 106, 34, 24, 3), "red")
add("UBEC", block(0, 0, 18.9, 70, 41, 20, 2), "slate")
for n, id in [(1, "Front"), (-1, "Rear")]:
    add(id + "Shell", rz(face(pod).translate((EAR_A + 2, 0, 0)), 90 - 90 * n), "gold")
    add(
        id + "Insert", rz(face(front if n > 0 else rear).translate((EAR_A + 2 + POD, 0, 0)), 90 - 90 * n), "ink"
    )
    add(id + "Blade", rz(side(blade).translate((0, HALF + 0.3, 8)), 90 - 90 * n), "gold")


def roll(obj, t):
    return obj.rotate((0, ROLL, 0), (1, ROLL, 0), t)


a = -5.02838327
h = 29.35722205
k = 57.23753270
for f in [1, -1]:
    for s in [1, -1]:
        key = ("F" if f == 1 else "R") + ("L" if s == 1 else "R")

        def mirror(o):
            return o if s == 1 else o.mirror("XZ")

        def end(o):
            return o if f == 1 else o.mirror("YZ")

        def put(name, obj, col, group):
            add(
                key + name,
                mirror(roll(obj, a) if group else obj),
                col,
                key + group if group else "base",
            )

        put("Carrier", end(br), "ink", "A")
        X = f * HIP
        KX = X - L * math.sin(math.radians(h))
        KZ = -L * math.cos(math.radians(h))

        def H(o):
            return ry(side(o), h).translate((X, EAR_H + STACK, 0))

        def K(o):
            return ry(side(o), h - k).translate((KX, EAR_H + STACK * 2 + T, KZ))

        put("Thigh", H(wing), "gold", "H")
        put("Cowl", H(crown.translate((0, 0, T + RAIL + 0.5))), "gold", "H")
        put("Shin", K(shin), "ink", "K")
        tread = (
            cyl(0, FOOT, 5, 20, 10)
            .cut(cyl(0, FOOT, 5, 16, 20))
            .intersect(block(0, FOOT + 6, 5, 30, 16, 20))
        )
        put("Sole", K(tread.cut(shin)), "black", "K")
        for j, g in enumerate("AHK"):

            def servoWorld(o):
                if j == 0:
                    return end(face(o).translate((EAR_A, ROLL, 0)))
                if j == 1:
                    return side(rz(o, 180)).translate((X, EAR_H, 0))
                return H(rz(o, 180).translate((0, L, T)))

            def drive(o):
                if j == 0:
                    return end(face(o).translate((EAR_A + STACK, ROLL, 0)))
                return (H if j == 1 else K)(o)

            case = block(0, OFFSET, (CROWN - BODY) / 2, WIDTH, CASE, CROWN + BODY, 1.2)
            flange = block(0, OFFSET, 1.25, WIDTH, 53.6, 2.5, 1)
            boss = cyl(0, 0, CROWN + 1.6, 14, 3.4).fuse(cyl(0, 0, 14.8, 6, 3.2))
            put(
                g + "Servo",
                servoWorld(case.fuse(flange, boss)),
                "black",
                ["", "A", "H"][j],
            )
            for b, (n, m) in EARS.items():
                put(
                    g + "Bolt" + str(b),
                    servoWorld(cyl(m * ACROSS / 2, OFFSET + n * PITCH / 2, 4.02, 5.5, 3.0)),
                    "silver",
                    ["", "A", "H"][j],
                )
            horn = link(0, 0, 0, 16.5, 3, 2.2).fuse(cyl(0, 0, 0, 9, 4.4)).translate((0, 0, -2.2))
            put(g + "Horn", drive(horn), "slate", g)
            put(g + "Hub", drive(cyl(0, 0, 0.9, 6, 1.8)), "silver", g)

# Combine the machine and PCB solids in the same millimetre frame.
ROOT = D.parent
import cadquery as cq
from pose import legs, a0, h0, k0

M = {}
G = objects


def mesh(o):
    v, f = o.tessellate(0.032, 0.17)
    return tr.Trimesh([a.toTuple() for a in v], f)


whole = cq.Assembly(name="sarama_Boards")


def add(key, o, clr="2D485A"):
    if name == "Nose":
        o = (
            o.rotate((0, 0, 0), (1, 0, 0), 90)
            .rotate((0, 0, 0), (0, 0, 1), 90)
            .translate((EAR_A + 2 + POD + 2.75, 0, -6))
        )
    else:
        o = o.translate((0, 0, DECK))
    whole.add(o, name=name + "_" + key, color=cq.Color(*[a / 255 for a in bytes.fromhex(clr)]))
    # lift off coplanar mounting surfaces for contact detection
    q = mesh(o)
    if key == "FR4" and name == "Main":
        q.apply_translation([0, 0, 0.003])
    M[name + "_" + key] = q


def block(k, x, y, w, h, b, t, clr="2D485A"):
    add(k, cq.Workplane().box(w, h, t - b).val().translate((x, -y, (t + b) / 2)), clr)


for name in ["Main", "Nose"]:
    data = json.load(open(ROOT / "electronics" / (name + ".json")))
    parts = data["parts"]
    board = cq.Workplane("XY").polyline([(x, -y) for x, y in data["border"]]).close().extrude(1.6)
    holes = data["holes"] + [
        [x, y, d] for p in parts.values() for x, y, _, _, _, d, _ in p["pads"] if d
    ]
    for dia in set(r[2] for r in holes):
        board = (
            board.faces(">Z")
            .workplane()
            .pushPoints([(x, -y) for x, y, d in holes if d == dia])
            .hole(dia)
        )
    add("FR4", board.val(), "11785A")
    print(name, "substrate before via drilling", round(board.val().Volume() / 1000, 2), "cm3")
    for r, p in parts.items():
        x, y = p["xy"]
        typ = p["typ"]
        if r == "A1":
            for i in [-1, 1]:
                block("socket" + str(i), i * 12.7, 2.86, 2.54, 50.8, 1.6, 10.1)
            block("S3CAM", 0, 2.86, 28.1, 50.9, 12.64, 14.24, "162733")
            block("WROOM", 0, -16, 18, 25.5, 14.24, 17.45, "B3BEC4")
            for i in [-1, 1]:
                block("USB" + str(i), i * 6.6, 25.8, 9, 7.4, 14.24, 17.45, "B3BEC4")
            # GY-521 soldered flat on its own 8-pin header. X points away from the pins, Y toward VCC.
            block("IMUpins", -6.7, 16.5, 2.54, 20.3, 1.6, 4.1)
            block("IMUspacer", 5.2, 16.5, 3, 16, 1.6, 4.1)
            block("GY521", 0.25, 16.5, 16.4, 21.2, 4.1, 7.2, "176FA7")
            for i, (u, v, d) in enumerate(data["holes"]):
                # clearance for M2 heads. M2 x 8, underside of head on FR4
                add("screw" + str(i), cq.Solid.makeCylinder(1.9, 1.7, (u, -v, 1.6)), "808080")
            continue
        if typ == "Cap_Radial":
            add(r, cq.Solid.makeCylinder(4, 12, (x, -y, 1.6)), "2A3B52")
            continue
        if r.startswith("J"):
            if name == "Main" and (r == "JP1" or int(r[1:]) >= 10 or r in ("J2", "J4", "J5")):
                if r == "JP1":
                    block(r, x - 1.27, y, 5.1, 2.54, 1.6, 11.6, "9C4F21")
                elif typ.startswith("JST_XH"):  # with its plug, 9.8 high when mated
                    n = len(p["pads"])
                    block(r, x + 0.525, y - 1.25 * (n - 1), 5.75, 2.5 * n + 2.4, 1.6, 11.4)
                elif r == "J4":
                    block(r, x, y - 1.27, 2.54, 5.1, 1.6, 16.1)
                else:
                    block(r, x, y + (p["pads"][2][1] - y) / 2, 2.52, 7.6, 1.6, 16.1)
            continue
        a, b, h = {
            "U": (
                (4.4, 2.4, 1.15)
                if name == "Nose"
                else (6.4, 9.7, 1.1) if typ == "TSSOP28" else (2.9, 3.0, 1.2)
            ),
            "L": (5.4, 5.4, 4.2),
            "C": (3.2, 1.65, 1.9) if "1206" in typ else (1.6, 0.83, 0.9),
            "R": (1.6, 0.83, 0.6),
        }[r[0]]
        if p["ang"] % 180:
            a, b = b, a
        block(r, x, y, a, b, 1.6, 1.6 + h, "B67826" if r[0] == "C" else "253746")

asm.add(whole, name="electronics")
asm.export(str(ROOT / "models/sarama.step"))
G2 = {**G, **M}
for key in M:
    groups[key] = "base"


def addmesh(k, m, g="base"):
    G2[k] = m
    groups[k] = g


for k in M:
    groups[k] = "base"


def pin(p, d, a, b, rad):
    return tr.creation.cylinder(segment=np.array([p + d * a, p + d * b]), radius=rad, sections=32)


def box(pos, dims):
    return tr.creation.box(extents=dims).apply_translation(pos)


# Add underside solder, tail insulation, gauge spacers, battery pad and straps
main = json.load(open(ROOT / "electronics/Main.json"))
for r, P in main["parts"].items():
    for j, (x, y, n, w, h, dr, fn) in enumerate(P["pads"]):
        if dr:
            addmesh(
                "tail_" + r + "_" + str(j),
                pin(
                    np.array([x, -y, float(DECK)]),
                    np.array([0, 0, 1]),
                    -1.5,
                    -0.01,
                    0.82 if dr < 1.2 else 1.6,
                ),
            )
for i in [-1, 1]:
    addmesh("strap" + str(i), box([i * 27, 0, 29.5], [10, 41, 1]))
addmesh("pad", box([0, 0, -17.4], [100, 32, 2.5]))
addmesh("pad2", box([0, 0, 8.4], [66, 32, 0.9]))
# Camera board A, upright in the front pod: antenna up, USB down, lens through part 11
for k, pos, dims in [
    ("BoardA_PCB", [86.5, 0, 8.5], [1.6, 28.1, 50.9]),
    ("BoardA_WROOM", [88.9, 0, 27.4], [3.2, 18, 25.5]),
    ("BoardA_USB1", [88.9, 6.6, -14.5], [3.2, 9, 7.4]),
    ("BoardA_USB2", [88.9, -6.6, -14.5], [3.2, 9, 7.4]),
    ("BoardA_Camera", [93.2, 0, LENS], [3.4, 8.5, 8.5]),
    ("BoardA_pins1", [80.7, 12.7, 8.5], [9.9, 2.5, 50.8]),
    ("BoardA_pins2", [80.7, -12.7, 8.5], [9.9, 2.5, 50.8]),
    ("BoardA_foam", [84.35, 0, 6], [2.6, 20, 9]),
]:
    addmesh(k, box(pos, dims))
addmesh("BoardA_Lens", pin(np.array([94.9, 0, LENS]), np.array([1.0, 0, 0]), 0.01, 3.6, 4))
for i, z in enumerate([-14.5, 19]):
    for n in [-1, 1]:
        y = [8, 6.7][i] * n
        addmesh(f"BoardA_foam{2 * i + (n > 0)}", box([90.76, y, z], [0.46, 4.4, 4.4]))
# Crimped single sockets on the four used pins, 14 mm long behind the pin spacer
for i, (y, z) in enumerate([(-12.7, -15.63), (12.7, -15.63), (12.7, 27.55), (12.7, 22.47)]):
    addmesh(f"BoardA_plug{i}", box([76.2, y, z], [14, 2.5, 2.5]))


def lead(k, r, *points):
    """One lead as capsules along its route. Prints the length to buy."""
    q = np.array(points, float)
    n = np.linalg.norm(np.diff(q, axis=0), axis=1)
    m = [tr.creation.cylinder(segment=q[i : i + 2], radius=r, sections=16) for i in range(len(n))]
    m += [tr.creation.icosphere(2, r).apply_translation(v) for v in q[1:-1]]
    addmesh(k, tr.util.concatenate(m))
    print("lead", k, round(n.sum()), "mm nominal route")


# Leads pass from the shell through the front keel window, over the pack and up in front of Main.
lead(
    "lead_nose", 1.6,
    (99.6, 0, -10.45), (95.6, -4, -9), (94.6, -12.3, -4), (94.6, -12.3, 34), (91, -12, 37.2),
    (74, -12, 37.2), (69, -8.5, 28), (56, -6, 27), (46, -4, 38), (41, -1.5, 47), (28, 0, 48.6), (26.1, 0, 44.6),
)  # fmt: skip
lead(
    "lead_camera", 1.9,
    (68, 9, 25), (56, 4, 26), (47, 4, 38), (42.5, 2.5, 47), (36.5, 0, 48.8), (34.1, 0, 44.7),
)  # fmt: skip
# Single wires from the crimped sockets to the bundle
for k, *q in [
    ("5V", (69, -12.7, -15.6), (67.6, -11, -12), (67.6, 6, 20), (68, 9, 25)),
    ("GND", (69, 12.7, -15.6), (67.6, 11.5, -12), (67.6, 9, 20), (68, 9, 25)),
    ("RX", (69, 12.7, 27.5), (68, 9, 25)),
    ("TX", (69, 12.7, 22.5), (68, 9, 25)),
]:
    lead("lead_" + k, 0.65, *q)
# 4 sensor lead barrels from the outer board inward to the pod cavity
for i in [-3, -1, 1, 3]:
    at = np.array([EAR_A + 2 + POD + 2.75, i, -10.45])
    addmesh("wire" + str(i), pin(at, np.array([1, 0, 0]), -5, -0.01, 0.7))
for l in legs:
    f = 1 if l[0] == "F" else -1
    s = 1 if l[1] == "L" else -1
    u = np.array([0, s * math.cos(a0), math.sin(a0)])
    down = np.array([0, s * math.sin(a0), -math.cos(a0)])
    X = np.array([1.0, 0, 0])
    p = np.array([HIP * f, ROLL * s, 0])
    kp = p + L * (down * math.cos(h0) - X * math.sin(h0))
    ear = EAR_H - ROLL  # hip ear plane from the roll axis
    for j, a in enumerate("AHK"):
        t = l + a
        v = X * f if j == 0 else u
        flange = [np.array([EAR_A * f, ROLL * s, 0]), p + ear * u, kp + (ear + STACK + T) * u][j]
        drv = flange + STACK * v
        ax = [
            -down,
            down * math.cos(h0) - X * math.sin(h0),
            down * math.cos(h0 - k0) - X * math.sin(h0 - k0),
        ][j]
        g = ["base", l + "A", l + "H"][j]
        for b in EARS:
            B = G2[t + "Bolt" + str(b)].center_mass - 4.02 * v
            addmesh(t + "Nut" + str(b), pin(B, v, -T - 2.93, -T - 0.53, 3.15), g)
            addmesh(t + "W" + str(b), pin(B, v, -T - 0.51, -T - 0.01, 3.5), g)
            addmesh(t + "Tip" + str(b), pin(B, v, -9.5, -T - 2.94, 1.5), g)
        for radius in [9.5, 16.7]:
            D = drv + ax * radius
            th = SEAT if j == 2 else T
            addmesh(t + "Head" + str(round(radius)), pin(D, v, th + 0.01, th + 2.01, 2.5), t)
            # material surrounding transfer holes
            piece = G2[l + ["Carrier", "Thigh", "Shin"][j]]
            assert piece.contains(
                np.array(
                    [
                        D + th * 0.5 * v + 1.3 * (ax * math.cos(x) + np.cross(v, ax) * math.sin(x))
                        for x in np.arange(16) * math.pi / 8
                    ]
                )
            ).all()
print(
    "All 24 nominal horn hole centres have printed stock around a 2.6 mm bore at mid-depth. Actual nylon must match."
)

scene = tr.Scene()
palette = {
    "FR4": "0C7154",
    "socket": "212933",
    "U": "1F242B",
    "C": "BFA071",
    "R": "363D44",
    "L": "465059",
    "GY521": "164C83",
    "J": "373B45",
    "S3CAM": "202D32",
    "screw": "ABB4BE",
    "WROOM": "A5B1B7",
    "USB": "B4BCC4",
    "PCB": "202D32",
    "Camera": "1F242B",
    "Lens": "14181D",
    "pins": "212933",
    "foam": "20242B",
    "plug": "14181D",
    "nose": "3D9BE0",
    "camera": "E06A3D",
    "5V": "C8352B",
    "GND": "30353B",
    "RX": "E0C23D",
    "TX": "4FA36A",
}
for key, m in G2.items():
    if key in M or key not in G or key in ["Keel", "FrontShell", "RearShell", "FrontInsert"]:
        col = next(
            (v for k, v in palette.items() if key.split("_")[-1].startswith(k)),
            (
                "FFBA00"
                if key.endswith("Shell")
                else (
                    "20242B"
                    if key in ["FrontInsert", "Keel", "pad", "pad2"] or key.startswith("strap")
                    else "ACB6BC"
                )
            ),
        )
        m.visual = tr.visual.TextureVisuals(
            material=tr.visual.material.PBRMaterial(
                baseColorFactor=list(bytes.fromhex(col)) + [255],
                metallicFactor=0.12,
                roughnessFactor=0.44,
            )
        )
    scene.add_geometry(m, geom_name=key, node_name=key)
scene.apply_transform(tr.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0]))
scene.apply_scale(0.001)
scene.export(str(ROOT / "models/sarama.glb"))
(ROOT / "cad/groups.json").write_text(json.dumps(groups, indent=1))
