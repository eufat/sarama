# SPDX-License-Identifier: GPL-3.0-only
"""Can every part be printed as it lies in its STL, without supports? Goes through each part layer by layer, like a slicer.

    ~/.local/share/sarama-cad/bin/python rl/mg996/clip/check_print.py [name ...]

What a layer adds beyond 50 degrees from the layer below hangs in the air. There it looks for the best direction to lay the threads:
  bridge   thread held at both ends; its length. Up to 25 mm prints cleanly in PETG with the fan on.
  ledge    thread held at one end only; how far it sticks out. Up to 2 mm is fine.
  island   a layer that starts with nothing below it at all. Never allowed.
Also: area on the bed, how high it stands on it, and the share of walls thinner than 0.8 mm (two threads).
"""
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import shapely
import trimesh as tr
from shapely.geometry import LineString, MultiPolygon, Polygon
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
LAYER, OUT = .2, .24  # layer height, how far a layer may stick out over the one below
BRIDGE, LEDGE = 25.0, 2.0


def layers(m):
    top = m.bounds[1][2]
    z = np.arange(LAYER / 2, top, LAYER)
    r = []
    for s in m.section_multiplane([0, 0, 0], [0, 0, 1], z):
        if s is None:
            r.append(Polygon())
            continue
        T = s.metadata["to_3D"]
        assert np.allclose(T[:2, :2], np.eye(2))
        r.append(shapely.transform(unary_union(s.polygons_full), lambda q, t=T[:2, 3]: q + t))
    return z, r


def pieces(g):
    return [q for q in getattr(g, "geoms", [g]) if isinstance(q, Polygon) and q.area > .15]


def threads(piece, held, layer):
    """(bridge length, ledge length) for the best thread direction."""
    x0, y0, x1, y1 = piece.bounds
    d = max(.4, min(1.0, np.sqrt(piece.area) / 6))
    gx, gy = np.meshgrid(np.arange(x0 + d / 2, x1, d), np.arange(y0 + d / 2, y1, d))
    p = shapely.points(gx.ravel(), gy.ravel())
    p = p[shapely.contains(piece, p)]
    if not len(p):
        p = np.array([piece.representative_point()])
    p = p[:: max(1, len(p) // 150)]
    x, y = shapely.get_x(p), shapely.get_y(p)
    near = shapely.distance(p, held)
    best = None
    for a in np.radians(np.arange(0, 180, 15)):
        ends = []
        for s in (1, -1):
            ray = shapely.linestrings(np.stack([np.c_[x, y], np.c_[x + s * 80 * np.cos(a), y + s * 80 * np.sin(a)]], 1))
            to_held = shapely.distance(p, shapely.intersection(ray, held))
            gone = shapely.distance(p, shapely.difference(ray, layer.buffer(.01)))
            to_held, gone = np.nan_to_num(to_held, nan=1e9), np.nan_to_num(gone, nan=1e9)
            ends.append(np.where(to_held <= gone + .05, to_held, np.inf))
        l, r = ends
        both = np.isfinite(l) & np.isfinite(r)
        bridge = (l + r)[both].max() if both.any() else 0.0
        ledge = near[~both]  # to the nearest thing that carries it: the layer below or a thread held at both ends
        if len(ledge) and both.any():
            ledge = np.minimum(ledge, shapely.distance(p[~both], shapely.union_all(p[both])))
        ledge = ledge.max() if len(ledge) else 0.0
        score = ledge * 20 + bridge
        if best is None or score < best[0]:
            best = score, bridge, ledge
    return best[1:]


def look(path):
    m = tr.load_mesh(path)
    ribs = m.body_count > 1 and "tags" not in path.stem  # break-out ribs are printed along with it, one or two layers off
    n, c, a = m.face_normals, m.triangles_center, m.area_faces
    bed = a[(c[:, 2] < .02) & (n[:, 2] < -.99)].sum()
    z, P = layers(m)
    bridges, ledges, islands = [], [], []
    for k in range(1, len(P)):
        below = unary_union(P[max(0, k - 3):k]).buffer(OUT) if ribs else P[k - 1].buffer(OUT)
        for q in pieces(P[k].difference(below)):
            held = P[k].intersection(below)
            c_ = q.centroid
            where = (round(c_.x), round(c_.y), round(float(z[k]), 1))
            if held.distance(q) > .02:
                islands.append((round(q.area, 1), where))
                continue
            if q.buffer(-.12).is_empty:
                continue
            b, e = threads(q, held, P[k])
            if b > 8:
                bridges.append((round(b, 1), where))
            if e > .5:
                ledges.append((round(min(e, 99), 1), where))
    q, f = tr.sample.sample_surface(m, 2500, seed=1)
    hit = m.ray.intersects_location(q - n[f] * 1e-3, -n[f], multiple_hits=False)
    thin = np.linalg.norm(hit[0] - q[hit[1]], axis=1)
    size = m.extents
    return path.stem, bed, size, sorted(bridges, reverse=True)[:3], sorted(ledges, reverse=True)[:4], sorted(islands, reverse=True)[:4], float((thin < .8).mean())


if __name__ == "__main__":
    want = sys.argv[1:]
    files = [p for p in sorted((HERE / "print").glob("[01]*.stl")) if not want or any(w in p.stem for w in want)]
    bad = 0
    with Pool(4) as pool:
        for name, bed, size, bridges, ledges, islands, thin in pool.imap(look, files):
            wrong = [f"{b} mm bridge at {w}" for b, w in bridges if b > BRIDGE] + [f"{e} mm ledge at {w}" for e, w in ledges if e > LEDGE] + [f"island of {s} mm2 at {w}" for s, w in islands]
            bad += bool(wrong)
            print(f"{name:20s} {'needs work' if wrong else 'ok':10s} bed {bed:5.0f} mm2, {size[2]:4.1f} mm high   longest bridge {bridges[0][0] if bridges else 0:4.1f}, ledge {ledges[0][0] if ledges else 0:4.1f} mm   thin walls {thin:.1%}", flush=True)
            for w in wrong:
                print("      ", w)
    print(f"{len(files) - bad} of {len(files)} parts print without supports")
