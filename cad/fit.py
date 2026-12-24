# SPDX-License-Identifier: GPL-3.0-only
from pathlib import Path
import numpy as np, json, os, sys, trimesh as tr, csv, itertools, zipfile
from shapely.geometry import box, Point, Polygon
from shapely import unary_union

root = Path(__file__).resolve().parents[1]
os.chdir(root)
G = tr.load_scene("models/sarama.glb").geometry
sys.path.insert(0, "cad")
from pose import *

groups = json.load(open("cad/groups.json"))
X = [1, 0, 0]
Y = [0, 1, 0]
Z = [0, 0, 1]


# Nominal planar mating surfaces, excluding holes and recesses.
def area(k, v, z):
    m = G[k]
    v = np.asarray(v)
    N = np.array(X if abs(v[0]) < 0.5 else Y)
    A = np.cross(N, v)
    B = np.cross(A, v)
    P = m.triangles
    tri = P[(abs(P @ v - z) < 0.003).all(1)]
    assert len(tri), (k, v, z)
    return unary_union([Polygon(p) for p in tri @ np.array([A, B]).T])


def lap(a, b, v, z1, z2):
    w = area(a, v, z1).intersection(area(b, v, z2))
    assert w.area > 0
    print(a, b, "gap", round(abs(z1 - z2), 3), "overlap mm2", round(w.area, 2))


lap("Keel", "Hood", Z, 39, 39.45)
for n, t in [(1, "Front"), (-1, "Rear")]:
    lap("Keel", t + "Shell", X, n * 64, n * 66)
    lap(t + "Shell", t + "Insert", X, n * 100, n * 100)
    lap("Keel", t + "Blade", Y, n * 44, n * 44.3)
lap("FrontInsert", "Nose_FR4", X, 102.5, 102.75)
lap("Keel", "Battery", Z, -18.7, -16.1)
lap("Battery", "UBEC", Z, 7.9, 8.9)
for l in legs:
    s = 1 if l[1] == "L" else -1
    v = np.array([0, s * np.cos(a0), np.sin(a0)])
    mid = 30 * np.cos(a0)
    lap(l + "Thigh", l + "Cowl", v, mid + 48, mid + 48.5)
print("All four keel pilots checked at both ends")
for x, y, d in json.load(open("electronics/Main.json"))["holes"]:
    v = G["Keel"].vertices
    sel = v[np.abs(np.hypot(v[:, 0] - x, v[:, 1] + y) - 0.85) < 0.002]
    assert len(sel) >= 24 and np.allclose([sel[:, 2].min(), sel[:, 2].max()], [23.5, 33])
    print(x, -y, d, "pilot 1.70 x 9.50")
# Conservative separation of arbitrary front/rear and left/right samples using transformed vertices.
bounds = []
for i, l in enumerate(legs):
    hulls = []
    for g in "AHK":
        a = np.concatenate(
            [
                m.vertices
                for k, m in G.items()
                if (
                    groups[k[:3] + "Servo"]
                    if k[3:].startswith(("Nut", "Tip", "W1", "W-1"))
                    else groups.get(k, k[:3])
                )
                == l + g
            ]
        )
        hulls.append(a)
    bb = []
    for q in itertools.product(
        [-13, -10, -7, -5, -2, 2, 7], [6, 14, 21, 29, 36, 42, 46], [20, 35, 47, 57, 70, 80, 88]
    ):
        pts = np.concatenate(
            [tr.transform_points(m, T) for m, T in zip(hulls, transforms(i, np.radians(q)))]
        )
        bb.append([pts.min(axis=0), pts.max(axis=0)])
    bb = np.asarray(bb)
    bounds.append([bb[:, 0].min(axis=0), bb[:, 1].max(axis=0)])
    print(l, np.round(bounds[-1], 3).tolist())
for a, b in itertools.combinations(range(4), 2):
    gap = max(np.maximum(bounds[a][0] - bounds[b][1], bounds[b][0] - bounds[a][1]))
    assert gap > 0
    print(legs[a], legs[b], "separating plane margin", round(gap, 4))
