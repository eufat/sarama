# SPDX-License-Identifier: GPL-3.0-only
"""Does everything fit? At rest, over the whole joint range of all four legs, and along the way each part takes to its place.

    ~/.local/share/sarama-cad/bin/python rl/mg996/clip/check_fit.py [rest] [legs] [moves] [gauge]
"""
import itertools
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh as tr

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "cad"))
from pose import legs, transforms  # noqa: E402

G = tr.load_scene(HERE / "sarama-clip.glb").geometry
for _m in G.values():
    _m.merge_vertices(merge_tex=True, merge_norm=True)
groups = json.loads((HERE / "groups.json").read_text())
ANGLES = [[-13, -10, -7, -5, -2, 2, 7], [6, 14, 21, 29, 36, 42, 46], [20, 35, 47, 57, 70, 80, 88]]  # the firmware's joint range
# Pairs that are meant to press on each other: grip ribs and wedges. Depth allowed, mm.
PRESS = [("Fork", "Servo", .35), ("Keel", "Servo", .4), ("Carrier", "Servo", .4), ("Thigh", "Servo", .4),
         ("Screw", "Servo", 99), ("Screw", "Horn", 99), ("Horn", "Servo", 99), ("Blade", "Keel", .3), ("Cowl", "Thigh", .3), ("Sole", "Shin", .3), ("Bar", "Keel", .3), ("Switch", "RearLid", .3), ("cable", "", .5)]  # a cable gives way by itself


def manager(keys, T=None):
    m = tr.collision.CollisionManager()
    for k in keys:
        m.add_object(k, G[k], T)
    return m


def allowed(n):
    for a, b, d in PRESS:
        if (a in n[0] and b in n[1]) or (a in n[1] and b in n[0]):
            return d
    return .12


def same_bought(n):  # inside a circuit board or a cable the release's own shapes touch
    b = lambda k: k.startswith(("Main_", "Nose_", "BoardA", "lead", "tail", "wire", "cable", "Lever", "Fuse", "Switch", "Battery", "Alarm", "Button", "X"))
    return b(n[0]) and b(n[1])


def solid(k):
    if k not in SOLID:
        m = G[k]
        SOLID[k] = mf.Manifold(mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))
        if SOLID[k].status() != mf.Error.NoError:  # some of the release's drawings are several shells in one
            SOLID[k] = sum((mf.Manifold(mf.Mesh(np.asarray(q.vertices, np.float32), np.asarray(q.faces, np.uint32))) for q in m.split()), mf.Manifold())
    return SOLID[k]


SOLID = {}


def depth(n, Ts):
    """How thick is the overlap of two parts, and where? Twice volume over surface: right for thin slivers, careful for blocks."""
    a, b = (solid(k).transform(np.asarray(Ts.get(k, np.eye(4)))[:3]) for k in n)
    worst, spot = 0, None
    for q in (a ^ b).decompose():
        if q.volume() > .02:
            t = 2 * q.volume() / q.surface_area()
            if t > worst:
                box = q.bounding_box()
                worst, spot = t, [round((box[i] + box[i + 3]) / 2, 1) for i in range(3)]
    return worst, spot


def overlaps(data, Ts={}, more=lambda n: 0):
    bad = {}
    for n in {tuple(sorted(d.names)) for d in data}:
        lim = max(allowed(n), more(n))
        if lim < 9 and not same_bought(n):
            v, at = depth(n, Ts)
            if v > lim:
                bad[n] = (round(float(v), 2), at)
    return bad


base = [k for k in G if groups[k] == "base"]


def rest(_=0):
    out = []
    for tag in ["base"] + [l + j for l in legs for j in "AHK"]:
        m = manager([k for k in G if groups[k] == tag])
        _, _, data = m.in_collision_internal(return_names=True, return_data=True)
        bad = overlaps(data)
        out += [f"  {tag:4s} {n[0]} into {n[1]}: {v[0]} mm at {v[1]}" for n, v in sorted(bad.items(), key=lambda e: -e[1][0])]
    return "at rest: " + ("clean" if not out else "\n" + "\n".join(out))


def leg(i):
    l = legs[i]
    # Without the cables: they bend with the leg. wires.py checks that they are long enough in every pose.
    sets = [[k for k in groups if groups[k] == l + j and not k.startswith("cable")] for j in "AHK"]
    skip = lambda k: k.endswith(("Horn", "Screw"))  # they sit on the shaft of the servo before
    arm = [manager(s) for s in sets]
    free = [manager([k for k in s if not skip(k)]) for s in sets]
    fixed = manager([k for k in base if not k.startswith("cable")])
    bad, low = {}, {}
    for q in itertools.product(*ANGLES):
        Ts = transforms(i, np.radians(q))
        for m, f, s, T in zip(arm, free, sets, Ts):
            for k in s:
                m.set_transform(k, T)
                if not skip(k):
                    f.set_transform(k, T)
        for a, b in itertools.combinations(range(4), 2):
            A, Z = ([fixed] + arm)[a], ([fixed] + arm)[b]
            if A.in_collision_other(Z):
                _, _, data = A.in_collision_other(Z, return_names=True, return_data=True)
                at = {k: T for keys, T in zip(sets, Ts) for k in keys}
                for n, v in overlaps(data, at).items():
                    bad[n] = max(bad.get(n, (0,)), (v[0], q))
            A, Z = ([fixed] + free)[a], ([fixed] + free)[b]
            v, n = A.min_distance_other(Z, return_names=True)
            n = tuple(sorted(n))
            if n not in low or low[n][0] > v:
                low[n] = (round(float(v), 2), q)
    near = sorted(low.items(), key=lambda e: e[1][0])[:8]
    return f"{l}: {7 ** 3} poses, " + ("no collision" if not bad else "COLLISIONS " + "; ".join(f"{a}/{b} {v}" for (a, b), v in bad.items())) + "\n" + "\n".join(f"    {v[0]:5.2f} mm {a} to {b} at {v[1]}" for (a, b), v in near)


def slide(name, moving, still, way, far, bend=(), step=.5):
    """Move parts out along way (robot frame) and report what they would cut through. bend: allowed overlap of the clips, which give way."""
    bad = {}
    B, A = manager(still), manager(moving)
    way = np.asarray(way, float) / np.linalg.norm(way)

    def more(n):
        return max([x for a, b, x in bend if (a in n[0] and b in n[1]) or (a in n[1] and b in n[0])] + [0])

    for t in np.arange(0, far + 1e-9, step):
        T = tr.transformations.translation_matrix(way * t)
        for k in moving:
            A.set_transform(k, T)
        hit, names, data = A.in_collision_other(B, return_names=True, return_data=True)
        if hit:
            for n, v in overlaps(data, {k: T for k in moving}, more).items():
                bad[n] = max(bad.get(n, (0,)), (v[0], round(float(t), 1), v[1]))
    return f"  {name}: " + ("free" if not bad else "; ".join(f"{a}/{b} {v[0]} mm after {v[1]} at {v[2]}" for (a, b), v in sorted(bad.items(), key=lambda e: -e[1][0])[:6]))


def gauge(_=0):
    """The gauge on the belly (body.gauge), at all four legs in their middle: does it go in from below, and how close do its tips come to thigh and foot?"""
    import body as B
    out, S = [], np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])
    cad = {True: B.mesh(B.gauge()), False: B.mesh(B.gauge(False))}
    near_by = manager([k for k in G if not k.startswith(("lead", "wire", "cable", "Main_", "tail", "BoardA", "Nose_", "Bar", "Fuse", "Lever", "Switch"))])  # what is outside
    for l in legs:
        M = (S if l[1] == "L" else np.diag([-1, -1, 1, 1.0]) @ S)
        m = tr.collision.CollisionManager()
        m.add_object("gauge", cad[l in ("FL", "RR")])
        hit = {}
        for t in np.arange(0, 70, .5):
            m.set_transform("gauge", tr.transformations.translation_matrix([0, 0, -t - .02]) @ M)
            for a, b in m.in_collision_other(near_by, return_names=True)[1]:
                hit.setdefault(b, round(float(t), 1))
        m.set_transform("gauge", M)
        tips = [round(float(manager([l + k]).min_distance_other(m)), 2) for k in ("Thigh", "Shin")]
        near = sorted((round(float(manager([k]).min_distance_other(m)), 1), k) for k in G if k[:3] in (l + "A", l + "H", l + "K") or k == l + "Sole")[:3]
        out.append(f"gauge at {l}: " + ("goes in free" if not hit else f"HITS {hit}") + f", tips {tips[0]} mm from the thigh, {tips[1]} mm from the foot; next: " + ", ".join(f"{k} {v} mm" for v, k in near))
    return "\n".join(out)


def tool(j, n=None):
    """The hex key and the fingers behind it, in line with a screw of joint j: the four of the leg part (n = 0 to 3) or the one in the middle."""
    import assemble as A
    import body as B
    u, v = (0, 0) if n is None else B.ring()[n]
    z = 2.3 if n is None else B.WEB + 1.4
    m = B.mesh(B.cyl(u, v, z, z + 58, 2.8).fuse(B.cyl(u, v, z + 58, z + 90, 9)))
    m.apply_transform(A.places()["FL" + j + "Horn"][1])
    k = f"Key_{j}{'' if n is None else n}"
    G[k], groups[k] = m, "tool"
    return [k]


def ways():
    a0 = np.radians(-5.02838327)
    u, down = np.array([0, np.cos(a0), np.sin(a0)]), np.array([0, np.sin(a0), -np.cos(a0)])
    X = np.array([1.0, 0, 0])
    h0, k0 = np.radians([29.35722205, 57.23753270])
    h, k = down * np.cos(h0) - X * np.sin(h0), down * np.cos(h0 - k0) - X * np.sin(h0 - k0)
    g = lambda *t: [q for q in G if groups[q] in t]
    main = [q for q in G if q.startswith("Main_") or q.startswith("tail")]
    nose = [q for q in G if q.startswith("Nose_")]
    board = [q for q in G if q.startswith("BoardA") and "plug" not in q and "foam" not in q]
    servos = [q for q in base if q.endswith("AServo")]
    front = np.cross(h, u)
    disc = lambda j: ["FL" + j + "Horn", "FL" + j + "Screw"]
    body_ = [q for q in base if q not in ("Hood", "LeftBlade", "RightBlade")]
    power = [q for q in base if q.startswith(("Bar", "Fuse_main", "Fuse_board"))]
    cradle = ["LeftCradle", "Lever_plus", "Lever_plus_levers"]
    keys = []
    # the screws of each joint, with the parts that are there when they go in
    for j, there in (("A", body_ + g("FLA")), ("H", body_ + g("FLA", "FLH")), ("K", body_ + g("FLA", "FLH", "FLK"))):
        there = [q for q in there if q not in ("FLHServo", "FLHFork", "FLCowl", "FL" + j + "Screw") and not (j == "A" and q[:3] == "FLH")]
        keys += [(f"hex key to screw {n + 1} of {dict(A='the shoulder', H='the hip', K='the knee')[j]}", tool(j, n), there, X if j == "A" else u, 1) for n in range(4)]
        keys += [(f"hex key to the middle screw of {dict(A='the shoulder', H='the hip', K='the knee')[j]}, leg part on", tool(j), there, X if j == "A" else u, 1)]
    return [
        ("shoulder servo into the body", ["FLAServo"], ["Keel"], (1, 0, 0), 45),
        ("shoulder fork", ["FLAFork"], ["Keel", "FLAServo", "Hood", "FrontShell", "LeftBlade"], (0, 1, 0), 40, [("Fork", "Keel", 1.6)]),
        ("carrier onto the shoulder's disc", ["FLCarrier"], disc("A")[:1] + ["FLAServo", "FLAFork", "Keel", "FrontShell"], X, 40),
        ("hip servo into the carrier on the robot", ["FLHServo"], ["FLCarrier", "Keel", "FrontShell"] + disc("A") + ["FLAServo", "FLAFork"], u, 45),
        ("hip fork", ["FLHFork"], ["FLCarrier", "FLHServo", "Keel", "FrontShell"] + disc("A") + ["FLAServo", "FLAFork"], X, 40, [("Fork", "Carrier", 1.6)]),
        ("knee servo into the thigh", ["FLKServo"], ["FLThigh"], u, 45),
        ("knee fork", ["FLKFork"], ["FLThigh", "FLKServo"], -front, 40, [("Fork", "Thigh", 1.6)]),
        ("thigh onto the hip's disc", ["FLThigh", "FLKServo", "FLKFork"], disc("H")[:1] + ["FLHServo", "FLHFork", "FLCarrier"] + body_, u, 60),
        ("shin onto the knee's disc", ["FLShin", "FLSole"], disc("K")[:1] + ["FLKServo", "FLKFork", "FLThigh"], u, 40),
        ("hip cap", ["FLCowl"], ["FLThigh", "FLKFork", "FLKServo"] + disc("H"), u, 14),
        *keys,
        ("main board into the body", main, ["Keel"] + power + servos, (0, 0, 1), 34, [("Main_FR4", "Keel", 1.2)]),
        ("bars with their fuses", power, ["Keel", "Battery"] + servos, (0, 0, 1), 40, [("Bar", "Keel", 1.6)]),
        ("lever connector into the side, from outside", cradle, ["Keel"] + power + main + [q for q in base if q.startswith("Fuse")], (0, 1, 0), 30, [("Cradle", "Keel", 1.4)]),
        ("leg fuse past the lever connector's window", ["Fuse_FL"], ["Keel"] + power + servos, (0, 0, 1), 60),
        ("switch into the rear cover", [q for q in base if q.startswith("Switch")], ["RearLid", "RearShell"], (-1, 0, 0), 40),
        ("hood", ["Hood"], ["Keel"] + main + servos + ["FLAFork", "FRAFork"], (0, 0, 1), 26, [("Hood", "Keel", 1.4)]),
        ("battery in from below", ["Battery"], ["Keel"] + power, (0, 0, -1), 40),
        ("nose board into its clip", nose, ["NoseClip"], (-1, 0, 0), 10),
        ("nose clip onto the lid", ["NoseClip"] + nose, ["FrontLid"], (1, 0, 0), 12, [("NoseClip", "FrontLid", 1.0)]),
        ("camera board into the end cover", board, ["FrontShell"], (1, 0, 0), 40),
        ("front lid", ["FrontLid", "NoseClip"] + nose, ["FrontShell"] + board, (1, 0, 0), 12, [("Lid", "Shell", .7)]),
        ("blade", ["LeftBlade"], ["Keel", "FLAFork", "RLAFork", "Hood", "LeftCradle"], (0, 1, 0), 10),
        ("end cover with the legs on", ["FrontShell"], [q for q in G if groups[q][:2] in ("FL", "FR")] + ["Hood"], X, 60),
        ("front lid with the legs on", ["FrontLid", "NoseClip"] + nose + board, [q for q in G if groups[q][:2] in ("FL", "FR")], X, 60),
        ("side with the legs on", ["LeftBlade"], [q for q in G if groups[q][:2] in ("FL", "RL")], (0, 1, 0), 14),
        ("door with the legs on", ["Door", "Battery"], [q for q in G if groups[q] not in ("base", "tool")], (0, 0, -1), 60),
        ("sole over the foot (stretches)", ["FLSole"], ["FLShin"], k, 12, [("Sole", "Shin", 3.0)]),
    ]


def door():
    """Tongues hooked in at the tail, nose swung up. The latch, which bends 1.6 mm, is left out."""
    body = solid("Keel") + solid("Battery")
    lid = solid("Door") - mf.Manifold.cube([9, 60, 9]).translate([48.5, -30, -18.0])
    way, here = [], None
    for tilt in np.arange(16, -0.1, -1.0):
        best = None
        for dx in np.arange(-1, 6.1, .25):
            for dz in np.arange(-3, .26, .25):
                if here is not None and max(abs(dx - here[0]), abs(dz - here[1])) > 1.01:
                    continue
                T = tr.transformations.translation_matrix([dx, 0, dz]) @ tr.transformations.rotation_matrix(np.radians(tilt), [0, 1, 0], [-54, 0, -18])
                cost = abs(dx) + abs(dz)
                if (best is None or cost < best[0]) and (lid.transform(T[:3]) ^ body).volume() < 1.5:
                    best = (cost, float(dx), float(dz))
        if best is None:
            if way:
                break
            continue
        here = best[1:]
        way.append((float(tilt), *here))
    door.way = way
    return "  battery door swung in: " + (f"free from {way[0][0]:.0f} to {way[-1][0]:.0f} degrees, ends {way[-1][1:]} mm from closed" if way else "NO free way")


def way(i):
    return door() if i < 0 else slide(*ways()[i])


if __name__ == "__main__":
    what = sys.argv[1:] or ["rest", "legs", "moves", "gauge"]
    with Pool(3) as pool:
        a = pool.apply_async(rest) if "rest" in what else None
        b = pool.imap(leg, (0, 3)) if "legs" in what else []  # the other two are their mirror images
        d = pool.imap(way, range(-1, len(ways()))) if "moves" in what else []
        if a:
            print(a.get(), flush=True)
        if "moves" in what:
            print("on the way in:")
        for r in d:
            print(r, flush=True)
        for r in b:
            print(r, flush=True)
        if "gauge" in what:
            print(gauge(), flush=True)
