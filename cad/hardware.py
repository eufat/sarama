# SPDX-License-Identifier: GPL-3.0-only
"""Measure every fastener seat, bore and tool path on the released meshes, then replay the assembly order.

Joint frames come from cad/axes.json, not from build.py. In a joint frame x runs from the shaft to
the far end of the servo case, z is the drive direction and z = 0 is the ear bearing plane.
"""

import contextlib, io, json, os, sys
from itertools import product
from multiprocessing import Pool
from pathlib import Path
import numpy as np, trimesh as tr

os.chdir(Path(__file__).resolve().parents[1])
from pose import a0, h0, k0, legs

G = tr.load_scene("models/sarama.glb").geometry
AX = json.load(open("cad/axes.json"))
groups = json.load(open("cad/groups.json"))
STACK, OFFSET, PITCH, ACROSS = 21.0, 10.0, 49.5, 10.0
# Purchased hardware, mm. M3 nut across corners, Ø7 washer and Ø5 horn screw head as in the manual.
EAR, WASHER, NUT = 2.5, 0.5, 2.4
R_WASHER, R_NUT, R_HEAD = 3.5, 3.18, 2.5
R_BORE, R_HUB = 1.7, 5.0
DECK = 33.0  # Main underside
# Screw name to the end of the case (x) and the side across it (y)
EARS = {-1: (-1, -1), 1: (1, -1), -2: (-1, 1), 2: (1, 1)}


def ear_xy(b):
    n, m = EARS[int(b)]
    return OFFSET + n * PITCH / 2, m * ACROSS / 2


# host part, driven part, their stock at the screws, horn screw length
JOINTS = dict(
    A=("Keel", "Carrier", 5, 5, 8),
    H=("Carrier", "Thigh", 5, 5, 8),
    K=("Thigh", "Shin", 5, 6, 8),
)
# Usable horn hole radii. The inner limit keeps 2.5 mm of stock beside the hub opening.
HOLES = (8.8, 9.5, 11, 12.8, 14.5, 16.7, 17.3)
fails = []


def need(ok, *what):
    if not ok:
        fails.append(" ".join(map(str, what)))


def unit(v):
    return v / np.linalg.norm(v)


def frame(leg, j):
    """Rows x, y, z of the joint frame and its origin on the ear plane."""
    p, z = [np.array(q, float) for q in AX[leg][j]]
    z = unit(z)
    s = 1 if leg[1] == "L" else -1
    down = np.array([0, s * np.sin(a0), -np.cos(a0)])
    X = np.array([1.0, 0, 0])
    x = {
        "A": np.array([0, 0, 1.0]),
        "H": -down,
        "K": -down * np.cos(h0) + X * np.sin(h0),
    }[j]
    horn = {
        "A": -down,
        "H": down * np.cos(h0) - X * np.sin(h0),
        "K": down * np.cos(h0 - k0) - X * np.sin(h0 - k0),
    }[j]
    x = unit(x - z * (x @ z))
    horn = unit(horn - z * (horn @ z))
    F = np.array([x, np.cross(z, x), z])
    return F, p - STACK * z, F @ horn


class Probe:
    """Rays against one mesh in one joint frame."""

    def __init__(self, mesh, F, o):
        t = (mesh.triangles - o) @ F.T
        near = (t.min(1) < [60, 60, 70]).all(1) & (t.max(1) > [-60, -60, -70]).all(1)
        self.t = t if o.any() == 0 else t[near]

    def ray(self, p, d):
        """Sorted distances of all surface crossings."""
        p, d = np.array(p, float) + [1.7e-5, 2.3e-5, 1.1e-5], np.array(d, float)
        a, e, f = self.t[:, 0], self.t[:, 1] - self.t[:, 0], self.t[:, 2] - self.t[:, 0]
        h = np.cross(d, f)
        det = (e * h).sum(1)
        ok = abs(det) > 1e-12
        inv = np.where(ok, 1 / np.where(ok, det, 1), 0)
        s = p - a
        u = inv * (s * h).sum(1)
        q = np.cross(s, e)
        v = inv * (q @ d)
        r = inv * (f * q).sum(1)
        hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (r > 0)
        return np.unique(r[hit].round(5))

    def solid(self, x, y, z=-60.0):
        """Material intervals along the drive direction."""
        r = self.ray([x, y, z], [0, 0, 1]) + z
        return [] if len(r) % 2 else r.reshape(-1, 2)

    def radii(self, x, y, z, n=48):
        """Distance from an axis to the first wall in every direction."""
        out = []
        for t in np.arange(n) * 2 * np.pi / n:
            r = self.ray([x, y, z], [np.cos(t), np.sin(t), 0])
            out.append(r[0] if len(r) else 99.0)
        return np.array(out)


def ring(x, y, r, n=24):
    return [(x + r * np.cos(t), y + r * np.sin(t)) for t in np.arange(n) * 2 * np.pi / n]


def seat(p, x, y, radii, near, far, name):
    """The wall must span near to far under a whole annulus. Returns the least seat fraction."""
    pts = [q for r in radii for q in ring(x, y, r)]
    good = 0
    for q in pts:
        spans = [s for s in p.solid(*q) if s[0] < (near + far) / 2 < s[1]]
        good += bool(spans) and abs(spans[0][0] - near) < 0.02 and abs(spans[0][1] - far) < 0.02
    need(good == len(pts), name, "seat", good, "of", len(pts))
    return good / len(pts)


def servo_mounts(leg):
    """Ear bores, washer seats, room beside the nuts and the case window."""
    for j, (host, _, stock, _, _) in JOINTS.items():
        F, o, _ = frame(leg, j)
        part = G[host if host == "Keel" else leg + host]
        P = Probe(part, F, o)
        servo = Probe(G[leg + j + "Servo"], F, o)
        row = []
        for b in EARS:
            x, y = ear_xy(b)
            name = f"{leg}{j} ear{b:+d}"
            bore = np.array([P.radii(x, y, z) for z in (-0.2, -2.5, 0.2 - stock)])
            need(abs(bore - R_BORE).max() < 0.02, name, "bore", bore.min(), bore.max())
            seat(P, x, y, (2.1, 2.8, 3.4), -stock, 0, name + " washer")
            # Open radius beside the washer and nut. 99 means no print beside them.
            nut = min(P.radii(x, y, -stock - WASHER - d).min() for d in (0.05, 1.2, 2.35))
            wash = P.radii(x, y, -stock - 0.25).min()
            need(wash > R_WASHER, name, "washer room", wash)
            need(nut > R_NUT + 0.2, name, "nut room", nut)
            row.append((bore.mean() * 2, wash, nut))
        # Window clearance to the case all round, through the full wall.
        gaps = []
        for z in (-0.3, -2.5, -4.7, -7.0, -9.5):
            for x0 in (-8.0, OFFSET, 27.0):
                r, q = P.radii(x0, 0, z, 72), servo.radii(x0, 0, z, 72)
                gaps.append((r - q).min())
        need(min(gaps) > 0.3, leg + j, "window", min(gaps))
        ends = ("lower", "upper") if j != "K" else ("knee", "hip")
        for b, v in zip([e + s for s in ("-", "+") for e in ends], row):
            print(
                f"{leg}{j} {host:8s}{b:6s} bore {v[0]:.2f}  open radius at washer {v[1]:.2f}, nut {v[2]:.2f}"
            )
        print(f"{leg}{j} {host:8s}window gap {min(gaps):.2f}")


def horn_mounts(leg):
    """Hub opening, flat contact under the nylon arm, screw head seats and driver room."""
    for j, (_, driven, _, stock, length) in JOINTS.items():
        F, o, horn = frame(leg, j)
        P = Probe(G[leg + driven], F, o)
        name = leg + j + " horn"
        hub = np.array([P.radii(0, 0, STACK + z) for z in (0.2, 2.5, stock - 0.2)])
        need(abs(hub - R_HUB).max() < 0.03, name, "hub bore", hub.min(), hub.max())
        # The nylon arm must bear on a flat face everywhere outside the hub opening.
        side = np.cross([0, 0, 1], horn)
        pts = [horn * a + side * b for a in np.arange(5.5, 19.6, 0.5) for b in (-2, -1, 0, 1, 2)]
        face = [P.solid(*q[:2]) for q in pts if np.hypot(*q[:2]) > 5.1]
        flat = [any(abs(s[0] - STACK) < 0.02 for s in f) for f in face]
        need(all(flat), name, "arm contact", sum(flat), len(flat))
        room = []
        for r in HOLES:
            x, y = horn[:2] * r
            seat(P, x, y, (1.35, 2.35), STACK, STACK + stock, f"{name} hole {r}")
            room.append(min(P.radii(x, y, STACK + stock + z).min() for z in (0.2, 2, 4, 8, 16)))
        need(min(room) > R_HEAD + 0.1, name, "head room", min(room))
        cap = min(P.radii(0, 0, STACK + z).min() for z in (0.2, 2, 4, 6, 9))
        print(
            f"{leg}{j} {driven:8s}hub bore {hub.mean() * 2:.2f}  arm contact {sum(flat)}/{len(flat)}  "
            f"open radius at heads {min(room):.2f}, hub {cap:.2f}  full screw past print {length - stock:.1f}"
        )


def posts(_):
    """Pilots that take the four Main screws."""
    for x, y, d in json.load(open("electronics/Main.json"))["holes"]:
        P = Probe(G["Keel"], np.eye(3), np.zeros(3))
        r = np.array([P.radii(x, -y, z) for z in (DECK - 9.3, DECK - 7, DECK - 4, DECK - 0.2)])
        need(abs(r - 0.85).max() < 0.02, "post bore", x, y, r.min(), r.max())
        # Wall left around the pilot at three heights.
        wall = []
        for z in (DECK - 9, DECK - 5, DECK - 1):
            for t in np.arange(24) * np.pi / 12:
                c = P.ray([x, -y, z], [np.cos(t), np.sin(t), 0])
                wall.append(c[1] - c[0])
        top = [P.solid(*q, z=-40) for q in ring(x, -y, 1.6)]
        need(all(abs(s[-1][1] - DECK) < 0.02 for s in top), "post top", x, y)
        need(min(wall) > 1.4, "post wall", x, y, min(wall))
        print(
            (x, -y),
            "pilot",
            round(r.mean() * 2, 2),
            "least wall",
            round(min(wall), 2),
            "engagement",
            8 - 1.6,
        )


def prints(_):
    """Each STL must be the part fitted at its corner, including its hand."""
    fitted = {
        "01_keel": ["Keel"],
        "03_carrier_FL_RR": ["FLCarrier", "RRCarrier"],
        "04_carrier_FR_RL": ["FRCarrier", "RLCarrier"],
        "05_thigh": [l + "Thigh" for l in legs],
        "06_cowl": [l + "Cowl" for l in legs],
        "07L_shin_FL_RL": ["FLShin", "RLShin"],
        "07R_shin_FR_RR": ["FRShin", "RRShin"],
        "08_hood": ["Hood"],
        "09_blade": ["FrontBlade", "RearBlade"],
        "10_ends": ["FrontShell", "RearShell"],
        "11_sensor_mount": ["FrontInsert"],
        "12_tail": ["RearInsert"],
    }

    def axes(m):
        w, v = np.linalg.eigh(m.moment_inertia)
        v[:, 2] *= np.sign(np.linalg.det(v))
        return v

    def misfit(a, b):
        """Largest surface distance over the four rotations that align the inertia axes."""
        A, B = axes(a), axes(b)
        near = tr.proximity.ProximityQuery(b)
        q = a.vertices[:: max(1, len(a.vertices) // 250)] - a.center_mass
        out = []
        for i, j in product((1, -1), repeat=2):
            R = B @ np.diag([i, j, i * j]) @ A.T
            out.append(near.on_surface(q @ R.T + b.center_mass)[1].max())
        return min(out)

    for stl, names in fitted.items():
        m = tr.load_mesh("print/" + stl + ".stl")
        d = max(misfit(m, G[n]) for n in names)
        # One thigh and one cowl serve both hands. Their mirrored outline adds tessellation
        # error on each side, so they get the 0.15 mm gate of stepcheck.py.
        limit = 0.15 if stl in ("05_thigh", "06_cowl") else 0.06
        need(d < limit, stl, "differs from", names, d)
        print(f"{stl:18s} matches {', '.join(names)} within {d:.3f}")
    # The wrong hand must be caught.
    d = misfit(tr.load_mesh("print/03_carrier_FL_RR.stl"), G["FRCarrier"])
    need(d > 1, "hand check cannot tell 03 from 04", d)


# Assembly moves are replayed backwards from the fitted pose.
Z = np.array([0, 0, 1.0])


def manager(meshes):
    c = tr.collision.CollisionManager()
    for k, m in meshes:
        c.add_object(k, m)
    return c


def named(test):
    return [(k, m) for k, m in G.items() if test(k)]


def move(label, moving, static, v, length=60.0):
    """Slide a group out along v. Fitted faces touch, so the replay starts 0.05 mm off them."""
    a, b = manager(moving), manager(static)
    least = 99.0
    for s in np.r_[0.05, np.arange(0.5, length, 0.75)]:
        for k, _ in moving:
            a.set_transform(k, tr.transformations.translation_matrix(v * s))
        hit, pairs = a.in_collision_other(b, return_names=True)
        if hit:
            need(False, label, "blocked", round(s, 2), "mm out by", sorted(pairs)[:3])
            print(f"{label:34s} BLOCKED at {s:.2f} by {sorted(pairs)[:3]}")
            return
        if s >= 1:
            least = min(least, a.min_distance_other(b))
    print(f"{label:34s} clear, least gap {least:.2f}")


def driver(label, start, v, static, radius=2.0, length=70.0, must=True):
    """A straight round shank from the screw head outwards."""
    rod = tr.creation.cylinder(radius, segment=[start + 0.05 * v, start + length * v])
    hit, pairs = manager(static).in_collision_single(rod, return_names=True)
    need(not hit or not must, label, "driver blocked by", sorted(pairs)[:4])
    if hit or not must:
        print(f"{label:34s} {'blocked by ' + ', '.join(sorted(pairs)[:4]) if hit else 'open'}")


def ears(leg, j, fitted):
    """Screws go in from outside, washers and nuts from inside."""
    F, o, _ = frame(leg, j)
    t = leg + j
    for b in map(str, EARS):
        x, y = ear_xy(b)
        head = o + x * F[0] + y * F[1] + (EAR + 3.05) * F[2]
        driver(t + " ear screw " + b, head, F[2], fitted)
        move(
            t + " nut " + b,
            named(lambda k: k in (t + "Nut" + b, t + "W" + b)),
            fitted,
            -F[2],
            14,
        )


def on(prefix):
    return named(lambda k: k.startswith(prefix))


def leg_assembly(leg):
    """Manual pages 10 to 12 and 15."""
    small = lambda j: tuple(leg + j + n for n in ("Nut", "W", "Tip", "Bolt"))
    Fa, oa, _ = frame(leg, "A")
    Fh, oh, hh = frame(leg, "H")
    Fk, ok, hk = frame(leg, "K")
    keel = named(lambda k: k == "Keel")
    body = keel + on(leg + "AServo")
    move(leg + " roll servo into keel", on(leg + "AServo"), keel, Fa[2])
    ears(leg, "A", body)
    body = keel + named(
        lambda k: k[2:3] == "A" and k[3:].startswith(("Servo", "Nut", "W", "Tip", "Bolt"))
    )
    top = on((leg + "Carrier", leg + "AHorn", leg + "AHead"))
    move(leg + " carrier onto roll shaft", top, body, Fa[2])
    driver(leg + " roll hub screw", oa + (STACK + 1.85) * Fa[2], Fa[2], body + top, 3.0)
    body += top + on(leg + "AHub")
    move(leg + " hip servo into carrier", on(leg + "HServo"), body, Fh[2])
    ears(leg, "H", body + on(leg + "HServo"))
    thigh = on((leg + "Thigh", leg + "HHorn", leg + "HHead"))
    move(leg + " knee servo into thigh", on(leg + "KServo"), thigh, Fk[2])
    ears(leg, "K", thigh + on(leg + "KServo"))
    body += on(leg + "HServo") + on(small("H"))
    thigh += on(leg + "KServo") + on(small("K"))
    move(leg + " thigh onto hip shaft", thigh, body, Fh[2])
    driver(leg + " hip hub screw", oh + (STACK + 1.85) * Fh[2], Fh[2], body + thigh, 3.0)
    body += thigh + on(leg + "HHub")
    shin = on((leg + "Shin", leg + "Sole", leg + "KHorn", leg + "KHead"))
    move(leg + " shin onto knee shaft", shin, body, Fk[2])
    driver(leg + " knee hub screw", ok + (STACK + 1.85) * Fk[2], Fk[2], body + shin, 3.0)
    move(leg + " cowl onto thigh", on(leg + "Cowl"), body + shin + on(leg + "KHub"), Fh[2])


def body_assembly(_):
    """Manual pages 13 to 15."""
    late = ("Hood", "Front", "Rear", "Battery", "pad", "strap", "UBEC", "Main_", "Nose_", "tail_", "wire", "BoardA_", "lead_")
    body = named(lambda k: not k.startswith(late) and not k.endswith("Cowl"))
    pack = on(("Battery", "UBEC", "pad", "strap"))
    move("pack and converter into keel", on(("Battery", "UBEC", "pad")), body, Z)
    body += pack
    loose = ("Main_S3CAM", "Main_WROOM", "Main_USB", "Main_screw")
    deck = named(lambda k: k.startswith(("Main_", "tail_")) and not k.startswith(loose))
    move("Main onto posts", deck, body, Z)
    for i, (x, y, d) in enumerate(json.load(open("electronics/Main.json"))["holes"]):
        driver(f"Main screw {i}", np.array([x, -y, DECK + 1.6 + 1.7]), Z, body + deck)
    body += on(("Main_", "tail_"))
    body = list(dict(body).items())
    for end, v in (("Front", 1), ("Rear", -1)):
        extra = on(("Nose_", "wire", "BoardA_")) if v > 0 else []
        move(
            end + " shell onto keel",
            on((end + "Shell", end + "Insert")) + extra,
            body,
            np.array([v, 0, 0.0]),
        )
        body += on((end + "Shell", end + "Insert")) + extra
    body += on(("lead_",))  # flexible, checked in place only
    move("Hood onto rails", on("Hood"), body + named(lambda k: k.endswith("Cowl")), Z)
    for side, v in (("Front", 1), ("Rear", -1)):
        move(side + " blade onto wall", on(side + "Blade"), body, np.array([0, v, 0.0]))


def service(_):
    """Screws that a driver still reaches on the finished robot, hood and shells off."""
    rest = named(
        lambda k: not k.startswith(("Hood", "Front", "Rear", "Nose_", "wire", "BoardA_", "lead_"))
        and not k.endswith("Cowl")
    )
    for leg in ("FL",):
        for j in "AHK":
            F, o, horn = frame(leg, j)
            for b in EARS:
                x, y = ear_xy(b)
                p = o + x * F[0] + y * F[1] + (EAR + 3.05) * F[2]
                driver(f"{leg}{j} ear screw {b}", p, F[2], rest, must=False)
            for q in (9.5, 16.7):
                p = o + (STACK + JOINTS[j][3] + 2.05) * F[2] + F.T @ horn * q
                driver(f"{leg}{j} horn screw {q}", p, F[2], rest, 1.5, must=False)


def run(job):
    """Collect the text and failures of one job so that the order stays fixed."""
    fails.clear()
    with contextlib.redirect_stdout(io.StringIO()) as text:
        job[0](job[1])
    return text.getvalue(), list(fails)


if __name__ == "__main__":
    # FL and RR cover both carrier hands and both ends of the keel.
    sections = [
        ("Servo mounts: ear bore, washer and nut room, case window", servo_mounts, legs),
        (
            "Horn mounts: hub opening, arm contact, screw heads from 8.8 to 17.3 mm",
            horn_mounts,
            legs,
        ),
        ("Main board posts", posts, [0]),
        ("Print files against the fitted parts", prints, [0]),
        ("Assembly moves in manual order: least gap on the way in", leg_assembly, ["FL", "RR"]),
        ("Body assembly", body_assembly, [0]),
        ("Retightening on the finished robot, FL shown", service, [0]),
    ]
    jobs = [(f, a) for _, f, args in sections for a in args]
    with Pool(min(4, os.cpu_count())) as pool:
        results = iter(pool.map(run, jobs, chunksize=1))
    print("Measured on models/sarama.glb, mm. Purchased parts are nominal.")
    bad = []
    for title, _, args in sections:
        print("\n" + title)
        for _ in args:
            text, f = next(results)
            print(text, end="")
            bad += f
    print("\nFailures:", len(bad), *bad, sep="\n  " if bad else " ")
    sys.exit(bool(bad))
