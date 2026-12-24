# SPDX-License-Identifier: GPL-3.0-only
"""Measure same-group contacts and reject moving interferences on the sampled joint grid."""

from pathlib import Path
from multiprocessing import Pool
from pose import legs, transforms
import csv, json, itertools, os, numpy as np, trimesh as tr

root = Path(__file__).resolve().parents[1]
out = root / "reports"
# Raw geometry is Z up in millimetres. The glTF root carries the display transform.
G2 = tr.load_scene(root / "models/sarama.glb").geometry
groups = json.loads((root / "cad/groups.json").read_text())
M = [k for k in G2 if k.startswith(("Main_", "Nose_"))]


def manager(keys):
    c = tr.collision.CollisionManager()
    for k in keys:
        c.add_object(k, G2[k])
    return c


def dist(a, b):
    return manager([a]).min_distance_single(G2[b])


for tag in ["base"] + [l + a for l in legs for a in "AHK"]:
    subset = [k for k in G2 if groups[k] == tag]
    c = manager(subset)
    hit, names = c.in_collision_internal(return_names=True)
    pairs = [
        (a, b) for a, b in sorted(names) if not (("FR4" in a or "FR4" in b) and a in M and b in M)
    ]
    print(tag, "fixed contacts", len(pairs), pairs if tag in ("base", "FLA", "FLH", "FLK") else "")
print("Distances, mm")
for a, b in [
    ("Hood", "Keel"),
    ("FrontBlade", "Keel"),
    ("FrontShell", "Keel"),
    ("FrontInsert", "FrontShell"),
    ("Nose_FR4", "FrontInsert"),
    ("Main_GY521", "Keel"),
    ("Main_FR4", "FLAServo"),
    ("Main_FR4", "Battery"),
    ("Main_FR4", "UBEC"),
    ("BoardA_PCB", "FrontShell"),
    ("BoardA_Camera", "FrontInsert"),
    ("FLCowl", "FLThigh"),
    ("FLHHead17", "FLCowl"),
    ("FLAHead17", "FLHServo"),
    ("FLAServo", "FLAW1"),
    ("FLANut-1", "Main_FR4"),
]:
    print(a, b, round(dist(a, b), 4))
for a in [
    "Main_J10",
    "Main_J11",
    "Main_J13",
    "Main_J14",
    "Main_J16",
    "Main_J17",
    "Main_J19",
    "Main_J20",
    "Main_USB1",
    "Main_WROOM",
]:
    print(a, "hood gap", round(dist(a, "Hood"), 4))
for ks, qs in [
    (["tail_"], ["Keel", "Battery", "UBEC", "strap", "FLAServo", "FRAServo", "RLAServo", "RRAServo"]),
    (["wire"], ["FrontInsert", "FrontShell", "BoardA_"]),
    (["BoardA_"], ["Front", "Keel"]),
    (["Main_screw"], ["Main_R", "Main_L", "Main_C", "Main_U", "Main_J", "Main_GY", "Main_IMU"]),
]:
    a = manager([k for k in G2 if any(k.startswith(h) for h in ks)])
    b = manager([k for k in G2 if any(k.startswith(h) for h in qs)])
    print(ks, qs, a.min_distance_other(b, return_names=True))
# Nearest foreign part to each front lead and to the IMU. Intended contacts are left out.
for k, own in [
    ("lead_nose", ["Main_J2", "wire"]),
    ("lead_camera", ["Main_J5"]),
    ("lead_5V", ["BoardA_plug0"]),
    ("lead_GND", ["BoardA_plug1"]),
    ("lead_RX", ["BoardA_plug2"]),
    ("lead_TX", ["BoardA_plug3"]),
    ("Main_GY521", ["Main_IMU"]),
]:
    b = manager([n for n in G2 if n != k and not n.startswith(("lead_", *own))])
    print(k, "nearest", manager([k]).min_distance_other(b, return_names=True))
fixed = manager([k for k in G2 if groups[k] == "base"])
pcbs = manager(M)
# Use original board check set plus intermediate joint positions. Log closest approach and worst pair per combination.
angles = [[-13, -10, -7, -5, -2, 2, 7], [6, 14, 21, 29, 36, 42, 46], [20, 35, 47, 57, 70, 80, 88]]


def sweep(i):
    """All 343 poses of one leg against the body and between its own links."""
    l = legs[i]
    rows = []
    sets = [[k for k in G2 if groups[k] == l + j] for j in "AHK"]
    arm = [manager(ks) for ks in sets]
    full = manager(sum(sets, []))
    log = {}
    mins = {}
    count = 0
    # Exclude mating horns only for gap statistics. The collision pass still tests them.
    arm2 = [manager([k for k in ks if not k.endswith("Horn")]) for ks in sets]
    bx = [np.inf, -np.inf, np.inf, -np.inf]
    corners = [[tr.bounds.corners(G2[k].bounds) for k in ks] for ks in sets]
    for q in itertools.product(*angles):
        for c, keys, m in zip(arm, sets, transforms(i, np.radians(q))):
            for k in keys:
                c.set_transform(k, m)
                full.set_transform(k, m)
        for c, keys, m, cs in zip(arm2, sets, transforms(i, np.radians(q)), corners):
            for k in keys:
                if not k.endswith("Horn"):
                    c.set_transform(k, m)
            B = tr.transform_points(np.concatenate(cs), m)
            bx = [
                min(bx[0], B[:, 0].min()),
                max(bx[1], B[:, 0].max()),
                min(bx[2], B[:, 1].min()),
                max(bx[3], B[:, 1].max()),
            ]
        gaps = []
        for ia, ib in itertools.combinations(range(4), 2):
            A, B = ([fixed] + arm)[ia], ([fixed] + arm)[ib]
            if A.in_collision_other(B):
                for z in A.in_collision_other(B, return_names=True)[1]:
                    log.setdefault(z, q)
            a, b = ([fixed] + arm2)[ia], ([fixed] + arm2)[ib]
            d, n = a.min_distance_other(b, return_names=True)
            gaps.append((d, n))
            if d <= 0:
                for z in a.in_collision_other(b, return_names=True)[1]:
                    log.setdefault(z, q)
            if n not in mins or mins[n][0] > d:
                mins[n] = (d, q)
        d, n = min(gaps)
        z, p = pcbs.min_distance_other(full, return_names=True)
        rows.append([l, *q, round(d, 5), *n, round(z, 5), *p])
        count += 1
    return l, bx, rows, count, log, mins


# The legs are independent, so each gets a process. Rows keep the leg order.
with Pool(min(4, os.cpu_count())) as pool, open(out / "clearance.csv", "w") as w:
    wr = csv.writer(w)
    wr.writerow(["Leg", "A", "H", "K", "min gap", "First", "Second", "PCB gap", "Fixed", "Moving"])
    for l, bx, rows, count, log, mins in pool.imap(sweep, range(4)):
        wr.writerows(rows)
        print(l, "conservative XY minmax", np.round(bx, 3))
        print(
            l,
            count,
            "collisions",
            log,
            "minimums",
            sorted(mins.items(), key=lambda e: e[1][0])[:7],
            flush=True,
        )
        assert count == 343 and not log, (l, log)
