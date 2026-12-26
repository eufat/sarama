# SPDX-License-Identifier: GPL-3.0-only
"""guide/parts.json for guide/index.html: every shape once, and where and when each piece moves while the robot is put together.
    ~/.local/share/sarama-cad/bin/python rl/mg996/clip/guide_data.py      after wires.py and assemble.py
The film (film/build.py) reads the same list, so page and film show the same order."""
import base64
import json
from multiprocessing import get_context

import numpy as np
import trimesh as tr

import assemble as A
import body as B

LEGS = A.LEGS
X, Z = np.array([1.0, 0, 0]), np.array([0, 0, 1.0])
SERVO, MID, FOUR = "2b2f36", "screw_mid", "screw_four"
# The battery door: step, from, to, a point on its hinge line (across the body), degrees open. It comes up open and swings shut.
(ROLL, POWER, BOARD, FRAMES, HIPS, KNEES, THIGHS, SHINS, PLUGS, BATTERY, ENDS, SIDES, SET, STAND) = range(14)
SWING = [BATTERY, .80, 1, [-54, 0, -18], 16]
HELD = np.array([62.0, 0, -48])  # where a hand holds the battery while its plugs go in


def col(m):
    return "%02x%02x%02x" % tuple(int(c) for c in m.visual.material.baseColorFactor[:3])


def leg_ways(l):
    f, s = (1 if l[0] == "F" else -1), (1 if l[1] == "L" else -1)
    a0, h0, k0 = A.A0, A.H0, A.K0
    u, down = np.array([0, s * np.cos(a0), np.sin(a0)]), np.array([0, s * np.sin(a0), -np.cos(a0)])
    h, k = down * np.cos(h0) - X * np.sin(h0), down * np.cos(h0 - k0) - X * np.sin(h0 - k0)
    return f, s, X * f, u, h, k, -np.cross(h, u) * s  # the last one points to the tail


def plan(G, P):
    """Every piece: name, shape, matrix, colour, first step, moves [(step, from, to, offset)], kind, and more."""
    out = []
    color = {k: v[3] for k, v in P.items()}

    def piece(name, sh, M, c, show, moves=(), kind="", **more):
        out.append(dict(id=name, shape=sh, M=np.asarray(M, float), c=c, show=show, moves=[(s, a, b, np.asarray(v, float)) for s, a, b, v in moves], kind=kind, **{k: v for k, v in more.items() if v is not None}))

    def printed(k, *a, **q):
        piece(k, P[k][0], P[k][1], color[k], *a, **q)

    def bought(tag, keys, show, moves=()):
        keys = [k for k in keys if k in G]
        assert keys, tag
        by = {}
        for k in keys:
            by.setdefault(col(G[k]), []).append(k)
        for c, ks in by.items():
            piece(f"{tag}-{c}", ("glb", tuple(ks)), np.eye(4), c, show, moves, "bought")

    starts = lambda *p: [k for k in G if k.startswith(p)]
    printed("Keel", 0)
    for l in LEGS:
        f, s, out_, u, h, k, back = leg_ways(l)
        thi = (THIGHS, .05, .45, u * 70)
        side = np.array([0, s * 1.0, 0])
        for j, step, axis, ride, up in (("A", ROLL, out_, [], None), ("H", HIPS, u, [], None), ("K", KNEES, u, [thi], None)):
            n, S = l + j, P[l + j + "Fork"][1]
            fork = {"A": side * 48, "H": out_ * 48, "K": back * 48}[j]
            a, b, c = ((0, .4, .7), (0, .33, .55), (0, .33, .55))["AHK".index(j)]
            piece(n + "Servo", "servo", S, SERVO, step, [(step, a, b, axis * 60), *ride], "bought")
            printed(n + "Fork", step, [(step, b, c, fork), *ride], "click")
            d = (.7, .84, 1) if j == "A" else (.57, .75, 1)
            hs = P[n + "Horn"][1]
            piece(n + "Horn", "horn", hs, A.STEEL, step + d[0], [(step, d[0], d[1], axis * 30), *ride], "bought")
            piece(n + "Mid", MID, hs, "8b939a", step + d[0], [(step, d[1], d[2], axis * 44), *ride], "screw")
        # the four screws of each leg part come from outside, after the part
        for j, step, part, a, b in (("A", FRAMES, "Carrier", .1, .55), ("H", THIGHS, "Thigh", .05, .45), ("K", SHINS, "Shin", .3, .6)):
            axis = out_ if j == "A" else u
            piece(l + j + "Four", FOUR, P[l + j + "Horn"][1], "8b939a", step + b, [(step, b + .02, 1 if j != "H" else .78, axis * 46)], "screw")
        printed(l + "Carrier", FRAMES, [(FRAMES, .1, .55, out_ * 74)])
        printed(l + "Thigh", KNEES, [thi])
        printed(l + "Cowl", THIGHS + .78, [(THIGHS, .8, 1, u * 40)])
        printed(l + "Shin", SHINS, [(SHINS, .3, .6, u * 64)])
        printed(l + "Sole", SHINS, [(SHINS, 0, .25, k * 24), (SHINS, .3, .6, u * 64)])
        # power: the leg's fuse hangs on the main board's wires
        bought("Fuse_" + l, ["Fuse_" + l], POWER, [(POWER, 0, .3, Z * 90)])
    for n, s in (("plus", 1), ("minus", -1)):
        way = [(POWER, .62, 1, np.array([0, s * 60.0, 0]))]
        bought("Lever_" + n, starts("Lever_" + n), POWER + .6, way)
        printed({"plus": "LeftCradle", "minus": "RightCradle"}[n], POWER + .6, way, "click")
    for n in ("main", "board"):
        bought("Fuse_" + n, ["Fuse_" + n], POWER + .25, [(POWER, .3, .62, Z * 80)])
    for i in "01":
        printed("Bar" + i, POWER + .25, [(POWER, .3, .62, Z * 80)], "click")
    bought("board", starts("Main_", "tail"), BOARD, [(BOARD, 0, .5, Z * 80)])
    bought("battery", ["Battery"], BATTERY, [(BATTERY, 0, .2, -Z * 60), (BATTERY, .44, .6, HELD)])
    bought("plug", ["XT60"], POWER + .78)
    bought("white", ["XH_plug"], BATTERY)
    printed("Door", BATTERY + .62, [(BATTERY, .62, .80, -Z * 45)], "click", swing=SWING)
    for n, sg in (("Front", 1), ("Rear", -1)):
        printed(n + "Shell", ENDS, [(ENDS, 0, .25, X * sg * 60)])
        printed(n + "Lid", ENDS + .55, [(ENDS, .72, 1, X * sg * 76)])
    bought("camera", [k for k in starts("BoardA") if "plug" not in k], ENDS + .2, [(ENDS, .25, .5, X * 84)])
    bought("plugs", starts("BoardA_plug"), ENDS + .5, [(ENDS, .5, .6, -X * 12)])
    nose = [(ENDS, .72, 1, X * 76)]
    printed("NoseClip", ENDS + .55, [(ENDS, .6, .7, X * 26), *nose], "click")
    bought("nose", starts("Nose_"), ENDS + .55, [(ENDS, .6, .7, X * 13), *nose])
    bought("switch", starts("Switch"), ENDS + .55, [(ENDS, .6, .7, -X * 40), (ENDS, .72, 1, -X * 76)])
    bought("button", starts("Button"), ENDS + .55, [(ENDS, .6, .7, -X * 30), (ENDS, .72, 1, -X * 76)])
    bought("alarm", starts("Alarm"), SIDES, [(SIDES, 0, .3, Z * 60)])
    for n, sg in (("LeftBlade", 1), ("RightBlade", -1)):
        printed(n, SIDES, [(SIDES, .3, .6, np.array([0, sg * 44.0, 0]))])
    printed("Hood", SIDES + .3, [(SIDES, .62, 1, Z * 60)])
    # cables: they grow from the part that is there first
    wires = json.loads((B.HERE / "wires.json").read_text())
    when = {}
    for i, l in enumerate(LEGS):
        when |= {l + "_plus": (BOARD, .5, .7), l + "_feed": (BOARD, .7, .85), l + "_minus": (BOARD, .7, .95)}
        for n, j in enumerate("AHK"):
            when[l + j] = (PLUGS, .02 + .3 * n + .04 * i, .26 + .3 * n + .04 * i)
    when |= dict(board_plus=(BOARD, .5, .6), pack_plus=(BATTERY, .6, .62), pack_minus=(BATTERY, .6, .62), cells=(BATTERY, .6, .62), plug_plus=(POWER, .8, .95), plug_minus=(POWER, .8, .95),
                 fuse_switch=(ENDS, .55, .7), switch_plus=(ENDS, .55, .72), switch_2A=(ENDS, .55, .7), button=(ENDS, .55, .72), nose=(ENDS, .5, .7), cam_5V=(ENDS, .5, .62), cam_GND=(ENDS, .5, .62),
                 cam_to=(ENDS, .5, .62), cam_from=(ENDS, .5, .62), cells_up=(SIDES, .1, .3))
    assert set(when) == set(wires), set(when) ^ set(wires)
    ends_first = {"switch_plus", "switch_2A"}  # drawn from the robot to the switch
    for k, w in wires.items():
        s, a, b = when[k]
        p = np.array(w["path"])[::-1 if k in ends_first else 1]
        lead = len(k) == 3
        piece("cable_" + k, ("cable", tuple(map(tuple, p.round(2))), w["d"], bool(lead)), np.eye(4), "8a4a22" if lead else w["color"].lower(), s + a, [], "cable", grow=[s, a, b], line=k)
        if k in ("pack_plus", "pack_minus", "cells"):  # the same wire while the battery is still outside
            a = {"pack_plus": .20, "pack_minus": .24, "cells": .32}[k]
            p0, p3 = p[0] + HELD, p[-1]
            b0, b1, x = p0 - X * 30, p3 + (p[-3] - p3) * 2.5 - Z * 8, np.linspace(0, 1, 24)[:, None]
            q = (1 - x) ** 3 * p0 + 3 * x * (1 - x) ** 2 * b0 + 3 * x * x * (1 - x) * b1 + x ** 3 * p3
            piece("held_" + k, ("cable", tuple(map(tuple, q.round(2))), w["d"], False), np.eye(4), w["color"].lower(), BATTERY + a, [], "cable", grow=[BATTERY, a, a + .08], line=k, until=BATTERY + .44)
    # the gauge comes to the belly from below, stays while the legs are set, and leaves again
    piece("Gauge", "gauge", np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, -80], [0, 0, 0, 1.0]]), "f2f2ee", SET + .3, [(SET, .35, .9, -Z * 80), (STAND, 0, .3, Z * 80)], until=STAND + .32)
    return out


def cable_mesh(path, d, sides=7, step=3.2):
    """A tube whose triangles follow its way, so that a part of the list is a part of the cable."""
    p = np.array(path)
    l = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    s = np.linspace(0, l[-1], max(int(l[-1] / step), 6) + 1)
    p = np.stack([np.interp(s, l, p[:, i]) for i in range(3)], 1)
    m = A.tube(p, d / 2, sides)
    n = len(p) - 1
    f = m.faces[:2 * n * sides].reshape(2, n, sides, 3).transpose(1, 0, 2, 3).reshape(-1, 3)
    v = np.asarray(m.vertices)[:len(p) * sides]
    return v, (v.reshape(len(p), sides, 3) - p[:, None]).reshape(-1, 3) / (d / 2), f


def solids():
    """Shapes that body.py and assemble.py do not have on their own."""
    s = B.c.Workplane(obj=A.screw()).solids().vals()
    near = [q for q in s if np.hypot(*q.Center().toTuple()[:2]) < 3]
    far = [q for q in s if np.hypot(*q.Center().toTuple()[:2]) >= 3]
    assert len(near) == 1 and len(far) == 4, (len(near), len(far))
    return {MID: near[0], FOUR: B.c.Compound.makeCompound(far)}


def cad(k):
    """fine triangles for the page"""
    return B.mesh(B.gauge() if k == "gauge" else solids()[k] if k in (MID, FOUR) else A.SHAPES[k](), .05, .22)


def servo_mesh(G, P):
    m = tr.Trimesh(G["FLAServo"].vertices, G["FLAServo"].faces)
    m.apply_transform(np.linalg.inv(P["FLAFork"][1]))
    return m


def main():
    P = A.places()
    G = tr.load_scene(B.HERE / "sarama-clip.glb").geometry
    pieces = plan(G, P)
    need = {p["shape"] for p in pieces if isinstance(p["shape"], str)} - {"servo"}
    with get_context("fork").Pool(5) as pool:
        S = dict(zip(sorted(need), pool.map(cad, sorted(need), chunksize=1)))
    S["servo"] = servo_mesh(G, P)
    shapes, names, rows = [], {}, []
    b64 = lambda a: base64.b64encode(a.tobytes()).decode()

    def shape(name, v, n, f):
        lo, hi = v.min(0), v.max(0)
        k = 65535 / (hi - lo).max()
        q = np.round((v - lo) * k).astype("<u2")
        f = f.astype("<u2" if len(q) < 65536 else "<u4")
        shapes.append(dict(id=name, lo=lo.round(4).tolist(), k=round(1 / k, 9), wide=f.dtype.itemsize == 4, v=b64(q), n=b64(np.round(np.nan_to_num(n) * 127).astype("i1")), f=b64(f)))

    def smooth(name, m):
        m = m.copy()
        m.merge_vertices(merge_tex=True, merge_norm=True)
        m = tr.graph.smooth_shade(m, angle=.55)
        shape(name, np.asarray(m.vertices), np.asarray(m.vertex_normals), m.faces)

    for p in pieces:
        s = p["shape"]
        if s not in names:
            names[s] = s if isinstance(s, str) else p["id"]
            if isinstance(s, str):
                smooth(s, S[s])
            elif s[0] == "glb":
                smooth(names[s], tr.util.concatenate([tr.Trimesh(G[k].vertices, G[k].faces) for k in s[1]]))
            else:
                shape(names[s], *cable_mesh(s[1], s[2]))
        more = {k: p[k] for k in ("swing", "until", "grow") if k in p}
        rows.append(dict(id=p["id"], shape=names[s], m=np.round(p["M"].T.ravel(), 5).tolist(), c=p["c"], show=round(p["show"], 3), kind=p["kind"], moves=[[s_, a, b, v.round(2).tolist()] for s_, a, b, v in p["moves"]], **more))
    shown = {k for p in pieces if isinstance(p["shape"], tuple) and p["shape"][0] == "glb" for k in p["shape"][1]}
    left = [k for k in G if k not in shown and k not in P and not k.startswith("cable_") and not k.endswith(("Servo", "Screw", "Horn"))]
    assert not left, left
    (B.HERE / "guide/parts.json").write_text("[\n" + ",\n".join(json.dumps(dict(t=t, **r), separators=(",", ":")) for t, rs in (("shape", shapes), ("piece", rows)) for r in rs) + "\n]\n")
    print(len(shapes), "shapes", len(rows), "pieces", (B.HERE / "guide/parts.json").stat().st_size // 1000, "KB")


if __name__ == "__main__":
    main()
