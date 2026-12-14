# SPDX-License-Identifier: GPL-3.0-only
"""sarama r0.1 print set, millimetres. Run with Python 3.12 + cadquery 2.7 + trimesh 5.
Printable geometry is separate from nominal purchase envelopes. Rerunning replaces exports.
"""

import cadquery as c, math, json, trimesh as tr, numpy as np
from pathlib import Path

D = Path(__file__).resolve().parent
P = D.parent / "print"
P.mkdir(exist_ok=True)
L = 62
CASE = 22.8
WIDTH = 12.2
GAP = 0.35
PITCH = 27.8
OFFSET = 5.3
# Flange bearing plane to outside face of fitted nylon horn.
STACK = 12.5
T = 3.2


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
    s = s.cut(block(x, y, 0, b if vert else a, a if vert else b, 30))
    for n in [-1, 1]:
        i = n * PITCH * 0.5
        s = s.cut(cyl(x + (0 if vert else i), y + (i if vert else 0), 0, 2.35, 30))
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


def bevel(s, r):
    return c.Workplane(obj=s).faces(">Z").edges().fillet(r).val()


# Two end bulkheads and a light floor
tub = block(0, 0, -13, 112, 80, 2, 1)
bulk = block(0, 6, -1.6, 80, 40, 3.2)
for n in [-1, 1]:
    bulk = servoCut(bulk, n * 29, OFFSET, True)
    for j in [-1, 1]:
        tub = tub.cut(block(n * 15, j * 18, -13, 11, 3.4, 6, 0.9))
        tub = tub.cut(block(n * 23, j * 29, -13, 34, 12, 6, 4))
    tub = tub.cut(block(n * 42, 0, -13, 14, 17, 6, 4))
bulk = bulk.cut(block(0, 8, 0, 25, 22, 10, 4))
for n in [-1, 1]:
    tub = tub.fuse(rz(face(bulk).translate((56, 0, 0)), 90 - 90 * n))
    wall = block(0, -5.5, 0, 108, 35, 2.4)
    for x in [-35, 35]:
        wall = wall.cut(block(x, -6, 0, 21, 19, 6, 4))
    wall = wall.cut(block(0, -15, 0, 19, 11, 6, 3))
    tub = tub.fuse(side(wall).translate((0, 38.8 * n, 0)))
    for j in [-1, 1]:
        x = 35 * n
        y = j * 12
        tub = tub.fuse(block(x, y, -1, 7, 7, 22, 1.5)).cut(cyl(x, y, 6, 1.7, 11))
        # r0.1. Set the outer face back 1.15 mm over the top 3 mm on all four posts.
        tub = tub.cut(block(39.35 * n, y, 9, 4, 9, 4))
# Shell. The two thin mounting lips sit on the longitudinal rails.
hood = bevel(block(0, 0, 30, 115, 82, 14, 12), 9)
hood = hood.cut(bevel(block(0, 0, 26, 111, 78, 18, 10), 7))
# Relieve transverse bulkhead tops at Z26.
for n in [-1, 1]:
    hood = hood.cut(block(n * 55, 0, 23.2, 19, 86, 6.6))
for x in [-29, -22, -15, -8, 8, 15, 22, 29]:
    hood = hood.cut(slot(x, -11, x, 11, 1.55, 16, 25))
# side blades sit over lower half of rails
blade = bevel(
    profile(
        [
            (-52, 2),
            (-49, -7),
            (-25, -9),
            (-11, -3),
            (13, -3),
            (34, -9),
            (49, -7),
            (52, 2),
            (46, 9),
            (0, 10),
            (-45, 9),
        ],
        2.8,
    ),
    1.5,
)
# End fairings. Back is open. Adhesive pads at bulkhead above and below cable window.
# Local z extrusion maps to x. Print with distal pad on bed.
pod = block(0, 8, 22, 26, 43, 44, 8).cut(block(0, 8, 18, 21, 38, 48, 6))
pod = pod.cut(block(0, 8, 44, 10.6, 13.6, 9, 2.2))
# vent the underside and lighten the shell
pod = pod.cut(block(0, -13, 18, 12, 8, 28, 2))
lid = bevel(block(0, 8, 1.15, 23, 37, 2.3, 6), 1.25)
front = lid.cut(block(0, 8, 1, 10.6, 13.6, 8, 2.2))
rear = lid.cut(block(0, 8, 1, 9, 12, 8, 2))
# L-shaped roll carrier, absolute in the unrotated FL frame
padA = block(29, 5, 70.1, 20, 37, 3.2, 3).cut(cyl(29, 0, 70, 6.8, 10))
wallH = servoCut(block(81.75, -5.3, 0, 26.5, 38, T, 2), 83, -OFFSET, True)
br = face(padA).fuse(side(wallH).translate((0, 37.4, 0)))
# Wing, cap, shank. Rounded load-bearing outlines with one spline access per link.
wing = profile(
    [
        (0, -14),
        (12, -8),
        (14, 5),
        (11, 26),
        (11.8, 49),
        (11.4, 65),
        (8.3, 73),
        (0, 76),
        (-8.3, 73),
        (-11.4, 65),
        (-11.8, 49),
        (-11, 26),
        (-14, 5),
        (-12, -8),
    ],
    T,
)
wing = servoCut(wing, 0, L - OFFSET, True).cut(cyl(0, 0, 1, 6.8, 12))
for n in [-1, 1]:
    wing = wing.cut(slot(n * 7, 25, n * 7, 31, 1.2))
crown = bevel(
    profile(
        [
            (0, -14),
            (10, -9),
            (13, 3),
            (10, 23),
            (7, 32),
            (0, 36),
            (-7, 32),
            (-10, 23),
            (-13, 3),
            (-10, -9),
        ],
        6.2,
    ),
    5.4,
)
# flat underside rests on strips of 2.5 mm removable foam tape clear of screws
shin = bevel(
    profile(
        [
            (0, -10),
            (9, -4),
            (8, 9),
            (3, 26),
            (0.7, 42),
            (4.9, 57),
            (6.3, 65),
            (0, 71),
            (-6.3, 65),
            (-7, 56),
            (-10, 40),
            (-9, 28),
            (-7, 14),
            (-10, 1),
            (-8, -6),
        ],
        4,
    ),
    1.6,
)
shin = shin.fuse(cyl(0, 65, 4, 14, 8)).cut(cyl(0, 0, 2, 6.8, 10))
coupon = servoCut(block(0, 0, 1.6, 38, 20, 3.2, 2), 0, 0)
pad = link(0, 0, 0, 16, 7, T).cut(cyl(0, 0, 0, 6.8, 10))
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
    "09_blade": (blade, 2),
    "10_ends": (rot(pod, 180), 2),
    "11_sensor_mount": (front, 1),
    "12_tail": (rear, 1),
}
report = {}
pr = c.Assembly(name="sarama_printables")
for name, (s, n) in parts.items():
    print(name, flush=True)
    s = s.clean()
    bb = s.BoundingBox()
    s = s.translate((-bb.xmin, -bb.ymin, -bb.zmin))
    assert s.isValid() and len(s.Solids()) == 1, name
    path = P / (name + ".stl")
    s.exportStl(str(path), tolerance=0.025, angularTolerance=0.13)
    mesh = tr.load_mesh(path)
    assert mesh.is_volume and mesh.is_watertight and mesh.body_count == 1, name
    # Use the watertight export for print volume. Verify against a second STEP tessellation.
    report[name] = [n, mesh.extents.round(3).tolist(), round(float(mesh.volume) / 1000, 3)]
    pr.add(s, name=name, loc=c.Location(c.Vector(0, len(report) * 80, 0)))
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
    vertices, faces = s.tessellate(0.035, 0.16)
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
add("Battery", block(0, 0, -3.5, 58, 30, 15, 2), "red")
for n, id in [(1, "Front"), (-1, "Rear")]:
    add(id + "Shell", rz(face(pod).translate((58, 0, 0)), 90 - 90 * n), "gold")
    add(
        id + "Insert", rz(face(front if n > 0 else rear).translate((102, 0, 0)), 90 - 90 * n), "ink"
    )
    add(id + "Blade", rz(side(blade).translate((0, 40.3, -1)), 90 - 90 * n), "gold")


def roll(obj, t):
    return obj.rotate((0, 29, 0), (1, 29, 0), t)


a = -5.01119756
h = 29.36034393
k = 57.24359077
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
        X = f * 83
        KX = X - L * math.sin(math.radians(h))
        KZ = -L * math.cos(math.radians(h))

        def H(o):
            return ry(side(o), h).translate((X, 39 + STACK, 0))

        def K(o):
            return ry(side(o), h - k).translate((KX, 39 + STACK * 2 + T, KZ))

        put("Thigh", H(wing), "gold", "H")
        put("Cowl", H(crown.translate((0, 0, T + 2.5))), "gold", "H")
        put("Shin", K(shin), "ink", "K")
        tread = (
            cyl(0, 65, 4, 16, 8).cut(cyl(0, 65, 4, 14, 10)).intersect(block(0, 68.6, 4, 18, 10, 11))
        )
        put("Sole", K(tread.cut(shin)), "black", "K")
        for j, g in enumerate("AHK"):

            def servoWorld(o):
                if j == 0:
                    return end(face(o).translate((56, 29, 0)))
                if j == 1:
                    return side(rz(o, 180)).translate((X, 39, 0))
                return H(rz(o, 180).translate((0, L, T)))

            def drive(o):
                if j == 0:
                    return end(face(o).translate((56 + STACK, 29, 0)))
                return (H if j == 1 else K)(o)

            case = block(0, OFFSET, -4.5, WIDTH, CASE, 23, 0.9)
            flange = block(0, OFFSET, 1.15, 12.2, 32.4, 2.3, 1)
            put(
                g + "Servo",
                servoWorld(case.fuse(flange, cyl(0, 0, 7.9, 10, 1.8))),
                "black",
                ["", "A", "H"][j],
            )
            for b in [-1, 1]:
                put(
                    g + "Bolt" + str(b),
                    servoWorld(cyl(0, OFFSET + b * PITCH * 0.5, 3.25, 3.7, 1.9)),
                    "silver",
                    ["", "A", "H"][j],
                )
            horn = link(0, 0, 0, 15, 2.6, 1.8).fuse(cyl(0, 0, 0, 7, 3.6)).translate((0, 0, -1.8))
            put(g + "Horn", drive(horn), "slate", g)
            put(g + "Hub", drive(cyl(0, 0, 0.6, 4.5, 1.2)), "silver", g)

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
            .translate((104.55, 0, 8))
        )
    else:
        o = o.translate((0, 0, 10))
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
                block("socket" + str(i), i * 12.7, 2.86, 2.54, 48.3, 1.6, 10.1)
            block("DevKitC", 0, 2.86, 28, 55, 12.64, 14.24, "162733")
            block("WROOM", 0, -10, 18, 25.5, 14.24, 17.65, "B3BEC4")
            block("USB", 0, 28, 8.1, 6.7, 14.24, 17.45, "B3BEC4")
            block("IMUspacer", -43.4, 0, 10, 18, 1.6, 4.6)
            block("GY521", -44.35, 0, 16, 22, 4.6, 9.4, "176FA7")
            for i, (u, v, d) in enumerate(data["holes"]):
                # clearance for M2 heads. M2 x 8, underside of head on FR4
                add("screw" + str(i), cq.Solid.makeCylinder(1.9, 1.7, (u, -v, 1.6)), "808080")
            continue
        if r.startswith("J"):
            if name == "Main" and (r == "JP1" or int(r[1:]) >= 10):
                if r == "JP1":
                    block(r, x + 1.27, y, 5.1, 2.54, 1.6, 11.6, "9C4F21")
                else:
                    block(r, x, y + (p["pads"][2][1] - y) / 2, 2.52, 7.6, 1.6, 16.1)
            continue
        a, b, h = {
            "U": (4.4, 2.4, 1.15) if name == "Nose" else (2.9, 3.0, 1.2),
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
                    np.array([x, -y, 10.0]),
                    np.array([0, 0, 1]),
                    -1.5,
                    -0.01,
                    0.82 if dr < 1.2 else 1.55,
                ),
            )
for i in [-1, 1]:
    addmesh("strap" + str(i), box([i * 15, 0, 4.55], [10, 31, 1.08]))
addmesh("pad", box([0, 0, -11.50], [56, 28, 0.98]))
# 4 sensor lead barrels from the outer board inward to the pod cavity
for i in [-3, -1, 1, 3]:
    addmesh("wire" + str(i), pin(np.array([104.55, i, 3.55]), np.array([1, 0, 0]), -6, -0.01, 0.7))
for l in legs:
    f = 1 if l[0] == "F" else -1
    s = 1 if l[1] == "L" else -1
    u = np.array([0, s * math.cos(a0), math.sin(a0)])
    down = np.array([0, s * math.sin(a0), -math.cos(a0)])
    X = np.array([1.0, 0, 0])
    p = np.array([83 * f, 29 * s, 0])
    kp = p + 62 * (down * math.cos(h0) - X * math.sin(h0))
    for j, a in enumerate("AHK"):
        t = l + a
        v = X * f if j == 0 else u
        flange = [np.array([56 * f, 29 * s, 0]), p + 10 * u, kp + 25.7 * u][j]
        drv = flange + 12.5 * v
        ax = [
            -down,
            down * math.cos(h0) - X * math.sin(h0),
            down * math.cos(h0 - k0) - X * math.sin(h0 - k0),
        ][j]
        g = ["base", l + "A", l + "H"][j]
        for b in [-1, 1]:
            B = G2[t + "Bolt" + str(b)].center_mass - 3.25 * v
            addmesh(t + "Nut" + str(b), pin(B, v, -5.09, -3.51, 2.025), g)
            addmesh(t + "W" + str(b), pin(B, v, -3.49, -3.21, 2.25), g)
            addmesh(t + "Tip" + str(b), pin(B, v, -5.7, -5.10, 1), g)
        for radius in [7, 14]:
            D = drv + ax * radius
            th = 4 if j == 2 else 3.2
            addmesh(t + "Head" + str(radius), pin(D, v, th + 0.01, th + 1.61, 1.9), t)
            # material surrounding transfer holes
            piece = G2[l + ["Carrier", "Thigh", "Shin"][j]]
            E = pin(D, v, -0.5, th + 0.5, 1.05)
            assert piece.contains(
                np.array(
                    [
                        D + th * 0.5 * v + 1.06 * (ax * math.cos(x) + np.cross(v, ax) * math.sin(x))
                        for x in np.arange(16) * math.pi / 8
                    ]
                )
            ).all()
print(
    "All 24 nominal horn hole centres have printed stock around a 2.1 mm bore at mid-depth. Actual nylon must match."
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
    "DevKitC": "202D32",
    "screw": "ABB4BE",
    "WROOM": "A5B1B7",
    "USB": "B4BCC4",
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
                    if key in ["FrontInsert", "Keel", "pad"] or key.startswith("strap")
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
