# SPDX-License-Identifier: GPL-3.0-only
"""Do the small details come out clean with a 0.4 mm nozzle (Bambu Lab A1)? Every part layer by layer, as it lies in its STL.

    ~/.local/share/sarama-cad/bin/python rl/mg996/clip/check_small.py [name ...]

  thin    plastic narrower than one printed line of 0.42 mm: the slicer leaves it out or makes it fatter. Allowed on the last 0.2 mm
          of a point, not on something that has a job.
  single  plastic one line wide (0.42 to 0.8 mm) over more than 1 mm: it wobbles and strings. Two lines are the rule.
  gap     a slot narrower than 0.35 mm between two walls of one part: it grows together.
  dot     a piece of a layer under 5 mm2 that stands alone, for more than 3 layers: no time to cool, so it turns into a clump. Printing
          many parts at once helps; under 2 mm2 nothing does.
"""
import sys
from multiprocessing import Pool
from pathlib import Path

import trimesh as tr
from shapely.geometry import Polygon

from check_print import layers

HERE = Path(__file__).resolve().parent
LINE, TWO, GAP = .42, .8, .35


def polys(g):
    return [q for q in getattr(g, "geoms", [g]) if isinstance(q, Polygon) and not q.is_empty]


def lost(p, w):
    """What a round brush of width w cannot reach: only spots that are long or fat enough to matter, not the corners."""
    left = p.difference(p.buffer(-w / 2, join_style="mitre").buffer(w / 2 * 1.02 + .01, join_style="mitre", mitre_limit=2.5))
    return [q for q in polys(left) if q.area > .06]


def look(path):
    z, P = layers(tr.load_mesh(path))
    found = {"thin": [], "single": [], "gap": [], "dot": []}
    for k, p in enumerate(P):
        if p.is_empty:
            continue
        at = lambda q: (round(q.centroid.x, 1), round(q.centroid.y, 1), round(float(z[k]), 1))
        thin = lost(p, LINE)
        found["thin"] += [(q.area, at(q)) for q in thin]
        found["single"] += [(q.area, at(q)) for q in lost(p, TWO) if q.area > .5 and q.area > 1.5 * sum(t.intersection(q).area for t in thin)]
        full = p.buffer(GAP / 2, join_style="mitre").buffer(-GAP / 2 * 1.02 - .01, join_style="mitre")
        found["gap"] += [(q.area, at(q)) for q in polys(full.difference(p)) if q.area > .15]
        found["dot"] += [(q.area, at(q)) for q in polys(p) if q.area < 5]
    out = {}
    for what, l in found.items():  # the same spot in many layers counts once
        spots = []
        for area, (x, y, h) in l:
            for s in spots:
                if abs(s["x"] - x) < 1.6 and abs(s["y"] - y) < 1.6 and 0 < h - s["top"] < .5:
                    s.update(top=h, n=s["n"] + 1, area=max(s["area"], area), low=min(s["low"], area))
                    break
            else:
                spots.append(dict(x=x, y=y, z=h, top=h, n=1, area=area, low=area))
        if what == "dot":
            spots = [s for s in spots if s["n"] > 3]
        out[what] = sorted(spots, key=lambda s: -s["n"] * s["area"])
    return path.stem, out


if __name__ == "__main__":
    want = sys.argv[1:]
    files = [p for p in sorted((HERE / "print").glob("[01]*.stl")) if not want or any(w in p.stem for w in want)]
    with Pool(4) as pool:
        for name, out in pool.imap(look, files):
            print(f"{name:20s} " + "   ".join(f"{k} {len(v)}" for k, v in out.items()), flush=True)
            for k, v in out.items():
                for s in v[:3]:
                    print(f"       {k:6s} at x {s['x']}, y {s['y']}, height {s['z']} to {s['top']}: {s['n']} layers, {s['area']:.2f} mm2")
