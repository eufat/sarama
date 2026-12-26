# SPDX-License-Identifier: GPL-3.0-only
"""Weight, centre and inertia of every moving piece, from the drawn parts -> weights.json, which the simulation reads (rl/model.py).

Printed parts: legs, forks and bars solid, the rest with 1.6 mm walls and 25 % inside, plain PETG at 1.27 g/cm3.
Bought parts: weights the shops and data sheets name (g); fuse holders, cables and screws are estimates. Weigh them once they arrive.
"""
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import trimesh as tr
from scipy import ndimage as nd

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "cad"))
from pose import legs, transforms  # noqa: E402
from strength import voxels  # noqa: E402

G = tr.load_scene(HERE / "sarama-clip.glb").geometry
groups = json.loads((HERE / "groups.json").read_text())
SOLID = ("Fork", "Carrier", "Thigh", "Shin", "Bar0", "Bar1", "NoseClip", "Cradle")
HOLLOW = ("Keel", "Door", "Hood", "Shell", "Lid", "Blade", "Cowl")
PETG, TPU = 1.27, 1.21
GRAMS = dict(Servo=55.0, Horn=1.7, Screw=4.2, Battery=109.0, Switch=15.0, Button=3.0, Alarm=9.0, XT60=7.0, XH_plug=2.0, Lever_plus=4.0, Lever_minus=4.0, **{"Fuse_" + k: 8.0 for k in ("main", "board", *legs)}, Main_FR4=25.0, Main_S3CAM=14.0, Main_GY521=2.5, BoardA_PCB=14.0, Nose_FR4=3.0, Main_JP1=1.5)
CABLES = 75.0  # battery plug, power wires, leads of the fuses and of the servos inside the body


def pieces(k):
    m = G[k]
    m.merge_vertices(merge_tex=True, merge_norm=True)
    made = k.endswith(SOLID + HOLLOW)
    h = .6 if made else max(min(m.extents) / 4, .25) if min(m.extents) < 4 else 1.0
    name = next((n for n in GRAMS if k.endswith(n)), None)
    if not (made or name or k.endswith("Sole") or k.startswith(("Main_C", "Main_J", "Main_socket"))):
        return None
    V, lo = voxels(m, h)
    at = lo + (np.argwhere(V) + .5) * h
    w = np.ones(len(at))
    if k.endswith(HOLLOW):
        d = nd.distance_transform_edt(np.pad(V, 1))[1:-1, 1:-1, 1:-1][V] * h
        w = np.where(d <= 1.6 + h / 2, 1, .25)
    vol = abs(m.volume) / 1000
    g = vol * PETG * w.mean() if made else GRAMS[name] if name else vol * TPU if k.endswith("Sole") else vol * 2.0
    return k, w / w.sum() * g, at


def link(w, x):  # g, mm -> kg, m
    m = w.sum() / 1000
    x, w = x / 1000, w / 1000
    c = (w[:, None] * x).sum(0) / m
    r = x - c
    I = np.trace(J := np.einsum("i,ij,ik->jk", w, r, r)) * np.eye(3) - J
    return dict(mass=round(float(m), 5), at=c.round(6).tolist(), inertia=[float(I[a]) for a in ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))])


if __name__ == "__main__":
    with Pool(4) as p:
        rows = [r for r in p.map(pieces, list(G), 4) if r]
    bag, L = {}, {}
    for k, w, x in rows:
        bag.setdefault(groups[k], []).append((w, x))
    r = np.random.default_rng(0)
    bag["base"].append((np.full(400, CABLES / 400), r.uniform([-50, -35, 5], [50, 35, 32], (400, 3))))
    for tag, v in bag.items():
        w, x = np.concatenate([a for a, _ in v]), np.concatenate([b for _, b in v])
        if tag == "base":
            L["base"] = link(w, x)
            continue
        i, j = legs.index(tag[:2]), "AHK".index(tag[2])
        T = transforms(i, np.zeros(3))[j]  # legs straight down, as the links of the simulation are drawn
        f, s = (1 if i < 2 else -1), (1 if i % 2 == 0 else -1)
        origin = [[106 * f, 30 * s, 0], [106 * f, 72.5 * s, 0], [106 * f, 101 * s, -74.4]][j]
        L[tag[:2] + ("roll", "thigh", "shin")[j]] = link(w, x @ T[:3, :3].T + T[:3, 3] - origin)
    (HERE / "weights.json").write_text(json.dumps(dict(source="weigh.py", links=L), indent=1))
    kind = {}
    for k, w, _ in rows:
        n = "printed" if k.endswith(SOLID + HOLLOW + ("Sole",)) else "servos" if k.endswith("Servo") else k if k == "Battery" else "boards and small parts"
        kind[n] = kind.get(n, 0) + w.sum()
    print({k: round(v) for k, v in kind.items()}, "cables", CABLES)
    print({k: (round(1000 * v["mass"], 1), np.round(np.array(v["at"]) * 1000, 1).tolist()) for k, v in L.items() if k[:2] in ("ba", "FL")})
    print("whole robot", round(sum(v["mass"] for v in L.values()), 3), "kg")
