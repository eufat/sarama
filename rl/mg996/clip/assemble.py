# SPDX-License-Identifier: GPL-3.0-only
"""The whole clip-on robot in its home pose: new printed parts (body.py) and the bought parts of the release.

    ~/.local/share/sarama-cad/bin/python rl/mg996/clip/assemble.py     writes sarama-clip.glb (mm) and groups.json
"""
import json
from multiprocessing import Pool

import numpy as np
import trimesh as tr
from trimesh.transformations import rotation_matrix as rot, translation_matrix as move

import body as B

DROP = ("Bolt", "Nut", "Tip", "Head", "Horn", "Hub", "Carrier", "Thigh", "Shin", "Cowl", "Sole", "Keel", "Hood", "Shell", "Insert", "Blade", "strap", "Main_screw", "pad", "FLAW", "FLHW", "FLKW", "Battery", "UBEC", "Nose_", "wire", "lead")
BLACK, YELLOW, CLICK, RUBBER, WHITE, STEEL = "20242B", "FFBA00", "FF6A13", "3A3F47", "F2F2EE", "B9C0C6"
LEGS = ("FL", "FR", "RL", "RR")
A0, H0, K0 = np.radians([B.A0, B.H0, B.K0])


def paint(m, col):
    m.visual = tr.visual.TextureVisuals(material=tr.visual.material.PBRMaterial(baseColorFactor=[*bytes.fromhex(col), 255], metallicFactor=.1, roughnessFactor=.5))
    return m


def screw():  # M3 x 8 with a washer, presses the disc on the servo's shaft. And the four M3 x 8 of the leg part
    hexa = lambda z: B.c.Workplane().polygon(6, 2.31).extrude(9).val().translate((0, 0, z))  # a 2 mm hex key
    dome = B.c.Workplane("XZ").polyline([(0, 0), (2.85, 0), (2.85, .3), (2.6, .75), (2.15, 1.15), (1.6, 1.45), (1.1, 1.65), (0, 1.65)]).close().revolve(360, (0, 0), (0, 1)).val()  # round head, ISO 7380
    s = B.cyl(0, 0, .03, .53, 7).fuse(dome.translate((0, 0, .5)), B.cyl(0, 0, -7.5, .6, 2.9)).cut(hexa(1.1))
    one = dome.translate((0, 0, B.WEB + .03)).fuse(B.cyl(0, 0, B.WEB - 8, B.WEB + .1, 2.55)).cut(hexa(B.WEB + .6))
    return B.c.Compound.makeCompound([s, *[one.translate((u, v, 0)) for u, v in B.ring()]])


SHAPES = dict(keel=B.keel, door=B.door, bar=B.bar, hood=B.hood, blade=B.blade, shell=B.shell, shell_b=lambda: B.shell(False), cradle=B.cradle, front=lambda: B.lid(True), rear=lambda: B.lid(False),
              clip=B.nose_clip, carrier=B.carrier, carrier_b=lambda: B.carrier(False), thigh=B.thigh, thigh_b=lambda: B.thigh(False), cowl=B.cowl, shin=B.shin, sole=B.sole, fork=B.fork, horn=B.horn, screw=screw)


def one(k):
    return k, B.mesh(SHAPES[k]())


def frame(x, y, z, p):
    M = np.eye(4)
    M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = x, y, z, p
    return M


FACE = np.array([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])  # body.face()
SIDE = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])  # body.side()
TURN = np.diag([-1, -1, 1, 1.0])
MX, MY = np.diag([-1, 1, 1, 1.0]), np.diag([1, -1, 1, 1.0])


def places():
    """name: (shape, matrix from the shape's frame to the robot, group, colour)."""
    P = {"Keel": ("keel", np.eye(4), "base", BLACK), "Door": ("door", np.eye(4), "base", CLICK), "Hood": ("hood", np.eye(4), "base", YELLOW)}
    for i, x, k in ((0, 18.3, "bar"), (1, -18.3, "bar")):
        P[f"Bar{i}"] = (k, move([x, 0, 0]), "base", CLICK)
    P["LeftCradle"], P["RightCradle"] = ("cradle", np.eye(4), "base", CLICK), ("cradle", TURN, "base", CLICK)
    top = move([B.EAR_A + 2, 0, 0]) @ FACE
    end = move([B.EAR_A + 2 + B.POD, 0, 0]) @ FACE
    P.update(FrontShell=("shell", top, "base", YELLOW), RearShell=("shell_b", TURN @ top, "base", YELLOW), FrontLid=("front", end, "base", BLACK),
             RearLid=("rear", TURN @ end, "base", BLACK), NoseClip=("clip", end, "base", CLICK))
    for k, m in (("LeftBlade", np.eye(4)), ("RightBlade", TURN)):
        P[k] = ("blade", m @ move([0, B.HALF, 8]) @ SIDE, "base", YELLOW)
    for leg in LEGS:
        f, s = (1 if leg[0] == "F" else -1), (1 if leg[1] == "L" else -1)
        mir = (np.eye(4) if f > 0 else MX) @ (np.eye(4) if s > 0 else MY)
        a = rot(s * A0, [1, 0, 0], [0, s * B.ROLL, 0])
        P[leg + "AFork"] = ("fork", mir @ move([B.EAR_A, B.ROLL, B.OFFSET]) @ FACE, "base", CLICK)
        sh = a @ mir @ move([B.EAR_A + B.STACK, B.ROLL, 0]) @ FACE @ rot(-np.pi / 2, [0, 0, 1])
        for k in ("horn", "screw"):
            P[leg + "A" + k.title()] = (k, sh, leg + "A", dict(horn=STEEL, screw="6B7280")[k])
        P[leg + "Carrier"] = ("carrier", a @ mir, leg + "A", BLACK) if f * s > 0 else ("carrier_b", a @ mir @ MY, leg + "A", BLACK)
        P[leg + "HFork"] = ("fork", a @ mir @ move([B.HIP, B.EAR_H, B.OFFSET]) @ SIDE, leg + "A", CLICK)
        u = np.array([0, s * np.cos(A0), np.sin(A0)])
        down, X = np.array([0, s * np.sin(A0), -np.cos(A0)]), np.array([1.0, 0, 0])
        h = down * np.cos(H0) - X * np.sin(H0)
        k = down * np.cos(H0 - K0) - X * np.sin(H0 - K0)
        p = np.array([B.HIP * f, B.ROLL * s, 0])
        at = p + (B.EAR_H - B.ROLL + B.STACK) * u
        F = frame(np.cross(h, u), h, u, at)
        G = frame(np.cross(k, u), k, u, at + B.L * h + (B.T + B.STACK) * u)
        m = np.eye(4) if s > 0 else MX
        P[leg + "Thigh"] = ("thigh" if s > 0 else "thigh_b", F, leg + "H", BLACK)
        P[leg + "Cowl"] = ("cowl", F @ move([0, 0, B.HUB_T + .02]), leg + "H", YELLOW)
        P[leg + "KFork"] = ("fork", F @ m @ move([0, B.L - B.OFFSET, B.T]) @ TURN, leg + "H", CLICK)
        P[leg + "Shin"] = ("shin", G, leg + "K", YELLOW)
        P[leg + "Sole"] = ("sole", G, leg + "K", RUBBER)
        for M, j in ((F, "H"), (G, "K")):
            for q in ("horn", "screw"):
                P[leg + j + q.title()] = (q, M, leg + j, dict(horn=STEEL, screw="6B7280")[q])
    return P


def tube(p, r, sides=10):
    """A smooth cable along the points p."""
    p = np.array(p, float)
    t = np.gradient(p, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    u = np.cross(t[0], [0, 0, 1] if abs(t[0][2]) < .9 else [1, 0, 0])
    ring, a = [], np.linspace(0, 2 * np.pi, sides, endpoint=False)
    for q, d in zip(p, t):
        u = u - d * (u @ d)
        u /= np.linalg.norm(u)
        ring.append(q + r * (np.cos(a)[:, None] * u + np.sin(a)[:, None] * np.cross(d, u)))
    n, k = len(p), np.arange(sides)
    j = (k + 1) % sides
    f = [np.stack([i * sides + k, i * sides + j, i * sides + sides + j], 1) for i in range(n - 1)] + [np.stack([i * sides + k, i * sides + sides + j, i * sides + sides + k], 1) for i in range(n - 1)]
    f += [np.stack([np.full(sides, n * sides), j, k], 1), np.stack([np.full(sides, n * sides + 1), (n - 1) * sides + k, (n - 1) * sides + j], 1)]
    return tr.Trimesh(np.vstack([*ring, p[:1], p[-1:]]), np.vstack(f), process=False)


def cables():
    """What wires.py found, as shapes. A servo's cable shows its three strands side by side in one colour."""
    f = B.HERE / "wires.json"
    return {"cable_" + k: paint(tube(w["path"], w["d"] / 2), w["color"]) for k, w in json.loads(f.read_text()).items()} if f.exists() else {}


def power():
    """The bought parts between battery and servos, as plain shapes. Sizes: WAGO's data sheet; fuse holder and switch are usual ones, measure yours."""
    c = lambda s, col: paint(B.mesh(s, .05, .25), col)
    l, w, h, z = B.PACK
    P = {"Battery": c(B.block(0, 0, z, l, w, h, 3), "C8322B")}
    d, wide, high = [v - .2 for v in B.LEVER]
    y = B.HALF - 3.05 - high / 2
    for name, s in (("plus", 1), ("minus", -1)):
        turn = lambda o: o if s > 0 else B.rz(o, 180)
        body = B.span(-13 + .1, -13 + .1 + d, y - high / 2, y + high / 2, B.LEVER_Z - wide / 2, B.LEVER_Z + wide / 2)
        P["Lever_" + name] = c(turn(body), "C9CED3")
        P["Lever_" + name + "_levers"] = c(turn(B.join(*[B.span(-11.5, .6, y + high / 2 - .01, y + high / 2 + 1.2, B.LEVER_Z + 5.7 * k - 2, B.LEVER_Z + 5.7 * k + 2) for k in range(-2, 3)])), "F07C1E")
    hold = B.span(-17, 17, -10.4, 10.4, 0, 14)
    top = z + h / 2 + 2.85
    for name, s in (("main", 1), ("board", -1)):
        P["Fuse_" + name] = c(hold.translate((0, s * 10.45, top)), "24272B")
    for leg in LEGS:
        f, s = (1 if leg[0] == "F" else -1), (1 if leg[1] == "L" else -1)
        P["Fuse_" + leg] = c(B.span(*sorted((f * 23, f * 37)), *sorted((s * 20.4, s * 41.4)), -17.4, 16.6), "24272B")
    P["Alarm"] = c(B.block(-49.4, 0, 40.8 + B.ALARM[2] / 2, *B.ALARM, 1), "2E6FB7")
    P["Alarm_display"] = c(B.block(-49.4, 6, 40.8 + B.ALARM[2], 10, 15, .6), "0E0E10")
    P["XT60"] = c(B.span(-44, -28, -8, 8.5, 4.9, 12.9).fuse(B.span(-42, -30, -17, 17, 5.9, 11.9)), "F2B705")
    P["Nose_FR4"] = c(B.tof_board().cut(*[B.cyl(0, B.TOF + n * 10.05, -1, 3, 3) for n in (1, -1)], *[B.cyl(-4.7, B.TOF + 2.54 * (n - 2.5), -1, 3, 1) for n in range(6)]).translate((0, 0, 2.55)), "4B2A73")
    P["Nose_chip"] = c(B.span(-.5, 3.9, B.TOF - 1.2, B.TOF + 1.2, 4.15, 5.15), "111214")
    P["Nose_pads"] = c(B.join(*[B.cyl(-4.7, B.TOF + 2.54 * (n - 2.5), 2.45, 4.25, 1.8).cut(B.cyl(-4.7, B.TOF + 2.54 * (n - 2.5), 2, 5, 1)) for n in range(6)]), "D8B24A")
    for k in ("FR4", "chip", "pads"):
        P["Nose_" + k].apply_transform(move([B.EAR_A + 2 + B.POD, 0, 0]) @ FACE)
    P["XH_plug"] = c(B.span(-52, -46, -9, 9, 5, 13), "EFECE2")
    M = TURN @ move([B.EAR_A + 2 + B.POD, 0, 0]) @ FACE
    for k, s, col in (("", B.cyl(0, B.BUTTON_V, 2.5, 4.3, 10).fuse(B.cyl(0, B.BUTTON_V, -4, 2.6, 6.9), B.cyl(0, B.BUTTON_V, -2.6, -.05, 10.6), B.cyl(0, B.BUTTON_V, -13, -3.9, 9), B.block(0, B.BUTTON_V, -15, 4, .6, 5)), "1B1D20"), ("_cap", B.cyl(0, B.BUTTON_V, 4.2, 7.4, 6), "2B9A4B")):
        P["Button" + k] = c(s, col)
        P["Button" + k].apply_transform(M)
    # the switch in the rear cover: frame, body, rocker, four tabs
    w, h = B.SWITCH[1] - .4, B.SWITCH[0] - .4
    M = TURN @ move([B.EAR_A + 2 + B.POD, 0, 0]) @ FACE
    for k, s, col in (("", B.block(0, B.SWITCH_V, 3.4, 25.4, 31, 1.8, 1).fuse(B.block(0, B.SWITCH_V, -7.5, w, h, 20.1)), "1B1D20"), ("_rocker", B.block(0, B.SWITCH_V, 5.4, 16, 22, 3), "D3261F"),
                      ("_tabs", B.join(*[B.span(u - .4, u + .4, B.SWITCH_V + v - 3.1, B.SWITCH_V + v + 3.1, -28, -17.4) for u in (-5, 5) for v in (-7, 7)]), "C9A24A")):
        m = c(s, col)
        m.apply_transform(M)
        P["Switch" + k] = m
    return P


def build():
    with Pool(4) as pool:
        S = dict(pool.map(one, SHAPES, chunksize=1))
    old = tr.load_scene(B.RELEASE / "models/sarama.glb").geometry
    was = json.loads((B.RELEASE / "cad/groups.json").read_text())
    parts, groups = {}, {}
    for k, m in old.items():
        if any(d in k for d in DROP) or (k[2:4] in ("AW", "HW", "KW")):
            continue
        if k.endswith(("HServo", "KServo")):  # their ears move out, because the metal disc is lower than the white arm
            m = m.copy()
            s = 1 if k[1] == "L" else -1
            m.apply_translation(np.array([0, s * np.cos(A0), np.sin(A0)]) * (21 - B.STACK))
        parts[k], groups[k] = m, was[k]
    parts.update(cables()), groups.update({k: "base" for k in cables()})
    parts.update(power()), groups.update({k: "base" for k in power()})
    for k, (shape, M, g, col) in places().items():
        m = S[shape].copy()
        m.apply_transform(M)  # trimesh turns the faces round for a mirror image
        parts[k], groups[k] = paint(m, col), g
    return parts, groups


if __name__ == "__main__":
    parts, groups = build()
    sc = tr.Scene()
    for k, m in parts.items():
        if m.volume < 0:
            print("inside out:", k)
        sc.add_geometry(m, geom_name=k, node_name=k)
    sc.export(B.HERE / "sarama-clip.glb")
    (B.HERE / "groups.json").write_text(json.dumps(groups, indent=1))
    print(len(parts), "parts", np.round(sc.bounds, 1).tolist())
