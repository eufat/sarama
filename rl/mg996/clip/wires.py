# SPDX-License-Identifier: GPL-3.0-only
"""Every cable of the clip-on robot: where it runs and how long to cut it.

    ~/.local/share/sarama-cad/bin/python rl/mg996/clip/wires.py        writes wires.json

The robot stands in its home pose. Space is cut into small cubes; each cable takes the shortest way from end to end that keeps its own
thickness clear of every part and of the cables before it, and it likes to run beside them. The ends come from the release's board file.
"""
import heapq
import json
from pathlib import Path

import numpy as np
import trimesh as tr
from scipy import ndimage as nd

import assemble as A
from strength import voxels

HERE = Path(__file__).resolve().parent
PADS = {(r, q[2]): (q[0], -q[1]) for r, p in json.loads((HERE.parents[2] / "electronics/Main.json").read_text())["parts"].items() for q in p["pads"]}
H = 1.25
LEGS = ("FL", "FR", "RL", "RR")
RED, BLACK, ORANGE, YELLOW, WHITE, GREEN, BLUE = "D3261F", "1C1D20", "E8791C", "E7B90C", "E6E6E2", "2B9A4B", "2E6FB7"
THICK = {14: 3.5, 16: 3.0, 18: 2.4, 20: 1.9, "servo": 2.6, "pair": 2.4, 26: 1.3, "four": 2.8}  # mm over the insulation. A servo's flat cable counts as a round one
G = tr.load_scene(HERE / "sarama-clip.glb").geometry


def exits(leg, j):
    """Where the cable leaves a servo: low on the short side next to the shaft, as on the real MG996R."""
    body, horn = G[leg + j + "Servo"], G[leg + j + "Horn"].bounds.mean(0)
    axis = np.array([1.0, 0, 0] if j == "A" else [0, 1.0, 0])
    c, o = body.bounds.mean(0), body.bounding_box_oriented
    ax, ext = o.primitive.transform[:3, :3], np.array(o.primitive.extents)
    k = np.argmax(np.abs(ax.T @ axis))
    up = ax[:, k] * np.sign(ax[:, k] @ (horn - c))
    long = ax[:, max((i for i in range(3) if i != k), key=lambda i: ext[i])]
    long = long * np.sign(long @ (horn - c))
    v = body.vertices - c
    tip = (v[(v @ up) < (v @ up).min() + 12] @ long).max()
    return c + up * ((v @ up).min() + 5) + long * tip, long


class Space:
    def __init__(self, lo, hi, skip=()):
        self.lo = np.array(lo, float)
        self.n = np.ceil((np.array(hi) - self.lo) / H).astype(int)
        self.full = np.zeros(self.n, bool)
        for k, m in G.items():
            if k.startswith(("lead", "wire", "tail", "cable")) or any(s in k for s in skip) or (m.bounds[1] < lo).any() or (m.bounds[0] > hi).any():
                continue
            V, o = voxels(m, H / 2) if min(m.extents) > 1 else (None, None)
            x = o + (np.argwhere(V) + .5) * H / 2 if V is not None else m.sample(400)
            i = np.floor((x - self.lo) / H).astype(int)
            i = i[((i >= 0) & (i < self.n)).all(1)]
            self.full[tuple(i.T)] = True
        self.lanes = np.zeros(self.n, bool)

    def way(self, a, b, d, via=(), ends=6.0, room=38):
        """Shortest way from a to b for a cable d mm thick; near its ends it may touch what it plugs into. Looks this far around the ends."""
        q = np.array([a, *via, b], float)
        i0 = np.clip(((q.min(0) - room - self.lo) / H).astype(int), 0, self.n)
        i1 = np.clip(((q.max(0) + room - self.lo) / H).astype(int) + 1, 0, self.n)
        part = Space.__new__(Space)
        part.lo, part.n = self.lo + i0 * H, i1 - i0
        cut = tuple(slice(*k) for k in zip(i0, i1))
        part.full, part.lanes = self.full[cut], self.lanes[cut]
        return part.search(a, b, d, via, ends)

    def search(self, a, b, d, via, ends):
        far = nd.distance_transform_edt(~self.full) * H
        near = nd.distance_transform_edt(~self.lanes) * H if self.lanes.any() else np.full(self.n, 99.0)
        X = [o + (np.arange(k) + .5) * H for o, k in zip(self.lo, self.n)]
        free = far >= d / 2 + H / 2
        stops = [np.array(p, float) for p in (a, *via, b)]
        for p in (stops[0], stops[-1]):
            r2 = sum((x - c) ** 2 for x, c in zip(np.meshgrid(*X, indexing="ij", sparse=True), p))
            free |= (r2 < ends ** 2) & (far > 0) | (r2 < 2.2 ** 2)
        cost = 1 + 2.0 * np.exp(-np.clip(far - d / 2, 0, 9) / 1.5) - .35 * (near < d + 3)
        out = [stops[0]]
        for p, q in zip(stops, stops[1:]):
            out += self.one(p, q, free, cost)[1:]
        return np.array(out)

    def one(self, a, b, free, cost):
        at = lambda p: tuple(np.clip(((np.array(p) - self.lo) / H).astype(int), 0, self.n - 1))
        s, t = at(a), at(b)
        free = free.copy()
        free[s] = free[t] = True
        steps = [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1) if (i, j, k) != (0, 0, 0)]
        steps = [(*q, float(np.linalg.norm(q))) for q in steps]
        best, back, heap = {s: 0.0}, {}, [(0.0, s)]
        T, (nx, ny, nz) = np.array(t), self.n
        while heap:
            f, u = heapq.heappop(heap)
            if u == t:
                break
            g = best[u]
            if f - .65 * float(np.linalg.norm(np.array(u) - T)) > g + 1e-6:
                continue
            for i, j, k, l in steps:
                v = (u[0] + i, u[1] + j, u[2] + k)
                if not (0 <= v[0] < nx and 0 <= v[1] < ny and 0 <= v[2] < nz) or not free[v]:
                    continue
                w = g + l * cost[v]
                if w < best.get(v, 1e9) - 1e-9:
                    best[v], back[v] = w, u
                    heapq.heappush(heap, (w + .65 * float(((v[0] - t[0]) ** 2 + (v[1] - t[1]) ** 2 + (v[2] - t[2]) ** 2) ** .5), v))
        else:
            raise RuntimeError("no way")
        q = [t]
        while q[-1] != s:
            q.append(back[q[-1]])
        p = [self.lo + (np.array(v) + .5) * H for v in q[::-1]]
        return [np.array(a, float), *p[1:-1], np.array(b, float)]

    def lay(self, p, d):
        """The cable is there now."""
        q = fine(p, .5)
        i = np.floor((q - self.lo) / H).astype(int)
        i = i[((i >= 0) & (i < self.n)).all(1)]
        line = np.zeros(self.n, bool)
        line[tuple(i.T)] = True
        self.lanes |= line
        self.full |= nd.distance_transform_edt(~line) * H < max(d / 2 - .4, .6)


def fine(p, step):
    p = np.asarray(p, float)
    l = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    s = np.linspace(0, l[-1], max(int(l[-1] / step), 2) + 1)
    return np.stack([np.interp(s, l, p[:, k]) for k in range(3)], 1)


def smooth(p, sigma=4.0):
    """Round bends: every point becomes the mean of its neighbours, the ends stay."""
    q = fine(p, 1.0)
    pad = 14
    e = np.r_[2 * q[:1] - q[pad:0:-1], q, 2 * q[-1:] - q[-2:-pad - 2:-1]] if len(q) > pad + 2 else q
    r = nd.gaussian_filter1d(e, min(sigma, len(q) / 8), axis=0)[pad:pad + len(q)] if len(q) > pad + 2 else q
    return r[np.unique(np.linspace(0, len(r) - 1, max(len(r) // 3, 6)).astype(int))]


P = A.places()
THIGH_SIDE = dict(FL=1, FR=1, RL=1, RR=1)  # which of the two holes for the cable tie


def plan():
    """name, colour, gauge, start, end, points on the way, extra length for hands and for moving."""
    pad = lambda r, n, z=31.0: (*PADS[r, n], z)
    hole = lambda side, k: (side * 5.7, side * 36.7, 9 + 5.7 * k)  # the lever connectors; the plus one on the left
    W = [("pack_plus", "Battery plus to its plug", RED, 14, (-50.5, 6, -1), (-38, 17, 8.9), [], 0), ("pack_minus", "Battery minus to its plug", BLACK, 14, (-50.5, 2, -1), (-34, 17, 8.9), [], 0),
         ("cells", "Battery's white plug", RED, "servo", (-50.5, -6, -1), (-49, -9, 9), [], 0), ("cells_up", "Extension from the white plug to the alarm", RED, "servo", (-49, 9, 9), (-52, 19.8, 46), [], 0),
         ("plug_plus", "Plug to the 20 A fuse", RED, 14, (-38, -17, 8.9), (-17, 6, 15), [], 90), ("plug_minus", "Plug to the minus connector", BLACK, 14, (-34, -17, 8.9), hole(-1, 0), [], 90),
         ("fuse_switch", "20 A fuse to the switch", RED, 14, (-17, 15, 15), (-72, 5, 24), [], 40), ("switch_plus", "Switch to the plus connector", RED, 14, (-72, 5, 10), hole(1, 0), [], 40),
         ("switch_2A", "Switch to the 2 A fuse", RED, 20, (-72, -5, 10), (-17, -15, 15), [], 40), ("board_plus", "2 A fuse to J1, plus", RED, 20, (-17, -6, 15), pad("J1", "VBAT"), [], 30)]
    where = dict(FL="Front left", FR="Front right", RL="Rear left", RR="Rear right")
    for i, l in enumerate(LEGS):
        f, s = (1 if l[0] == "F" else -1), (1 if l[1] == "L" else -1)
        W += [(f"{l}_feed", f"Plus connector to the {where[l].lower()} fuse", RED, 18, hole(1, (2, -2, 1, -1)[i]), (f * 27, s * 31, 16.6), [], 30),
              (f"{l}_plus", f"{where[l]} fuse to J{6 + i}, plus", RED, 18, (f * 33, s * 31, 16.6), pad(f"J{6 + i}", f"V{i + 1}"), [], 40),
              (f"{l}_minus", f"Minus connector to J{6 + i}, minus", BLACK, 18, hole(-1, (-2, 2, -1, 1)[i]), pad(f"J{6 + i}", "GND"), [], 40)]
    for i, l in enumerate(LEGS):
        for k, j in enumerate("AHK"):
            a, _ = exits(l, j)
            x, y = PADS[f"J{10 + 3 * i + k}", f"V{i + 1}"]
            via = [] if j != "K" else [(P[l + "Thigh"][1] @ [n * 9.5, 33, -2.6, 1])[:3] for n in (THIGH_SIDE[l],)]
            W.append((l + j, f"{where[l]} {dict(A='shoulder', H='hip', K='knee')[j]} servo to J{10 + 3 * i + k}", ORANGE, "servo", a, (x, y, 49.1), via, dict(A=0, H=30, K=40)[j]))
    j5 = lambda n, i: (PADS["J5", n][0], 5.0 - 2.5 * i if PADS["J5", "DEV5"][1] > 0 else -5.0 + 2.5 * i, 45.5)
    for i, (k, name, col, n, b) in enumerate((("cam_5V", "5 V for the camera board", RED, "DEV5", (68.5, -12.6, -15.6)), ("cam_GND", "Minus of the camera board", BLACK, "GND", (68.5, 12.6, -15.6)),
                                              ("cam_to", "Main board speaks", YELLOW, "TXB", (68.5, 12.6, 27.5)), ("cam_from", "Camera board speaks", GREEN, "RXB", (68.5, 12.6, 22.5)))):
        W.append((k, name, col, 26, j5(n, i), b, [], 30))
    W.append(("nose", "Distance sensor to J2, four wires", BLUE, "four", (101.6, -4.6, -2), (25.6, 0, 45.5), [], 30))
    W.append(("button", "Button to J4", WHITE, "pair", (*np.add(PADS["J4", "BTN"], PADS["J4", "GND"]) / 2, 49.0), (-86, 0, -8), [], 40))
    return W


if __name__ == "__main__":
    import sys
    import time
    t0 = time.time()
    S = Space((-132, -104, -100), (132, 104, 56), skip=("Alarm_", "Button_cap"))
    print("space", S.n, round(time.time() - t0, 1), "s", flush=True)
    f, todo = HERE / "wires.json", plan()
    out = json.loads(f.read_text()) if sys.argv[1:] else {}  # names on the command line: only these again
    for k in [k for k in out if k in sys.argv[1:] or k not in [w[0] for w in todo]]:
        del out[k]
    for w in out.values():
        S.lay(np.array(w["path"]), w["d"])
    for k, name, col, awg, a, b, via, extra in todo:
        d = THICK[awg]
        if k in out:
            continue
        try:
            p = S.way(a, b, d, via)
        except RuntimeError:
            print("NO WAY", k, a, b, flush=True)
            continue
        S.lay(p, d)
        q = smooth(p)
        n = float(np.linalg.norm(np.diff(q, axis=0), axis=1).sum())
        out[k] = dict(name=name, color=col, awg=awg, d=d, path=q.round(1).tolist(), route=round(n), cut=int(np.ceil((n + extra) / 10) * 10))
        print(f"{k:12s} {n:6.0f} mm   cut {out[k]['cut']:4d}   {round(time.time() - t0)} s", flush=True)
    f.write_text(json.dumps({w[0]: out[w[0]] for w in todo if w[0] in out}))
