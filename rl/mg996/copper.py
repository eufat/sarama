# SPDX-License-Identifier: GPL-3.0-only
"""How much voltage and heat do the servo currents leave in the copper of the release's main board?

    ~/.local/share/sarama-cad/bin/python rl/mg996/copper.py [amps per servo]

Reads the filled copper of the KiCad board (1 oz = 35 um), lays a grid of 0.1 mm over it and lets the current of one leg flow from its
two-pole connector to its three servo sockets and back. All three servos at once draw the given current (2.5 A: all three stalled).
"""
import re
import sys
from pathlib import Path

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sl
from shapely import contains_xy, prepare
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

ROOT = Path(__file__).resolve().parents[2]
PCB = ROOT / "electronics/Main/sarama-Main.kicad_pcb"
H, SHEET = .1, 1.72e-8 * 1.12 / 35e-6  # mm; ohm per square at about 50 degrees C


def tree(s):
    stack = [[]]
    for t in re.findall(r'"(?:[^"\\]|\\.)*"|[()]|[^\s()]+', s):
        if t == "(":
            stack.append([])
        elif t == ")":
            x = stack.pop()
            stack[-1].append(x)
        else:
            stack[-1].append(t.strip('"'))
    return stack[0][0]


T = tree(PCB.read_text())
get = lambda x, k: [c for c in x if isinstance(c, list) and c and c[0] == k]
nets = {n[1]: n[2] for n in get(T, "net") if len(n) > 2}
name = lambda x: nets.get(get(x, "net")[0][1], get(x, "net")[0][1]) if get(x, "net") else ""


def copper(net, layer):
    out = []
    for z in get(T, "zone"):
        if (get(z, "net_name") and get(z, "net_name")[0][1] or name(z)) == net:
            for f in get(z, "filled_polygon"):
                if get(f, "layer")[0][1] == layer:
                    out.append(Polygon([(float(p[1]), float(p[2])) for p in get(f, "pts")[0][1:]]).buffer(0))
    for s in get(T, "segment"):
        if name(s) == net and get(s, "layer")[0][1] == layer:
            a, b = ([float(v) for v in get(s, k)[0][1:3]] for k in ("start", "end"))
            out.append(LineString([a, b]).buffer(float(get(s, "width")[0][1]) / 2))
    for ref, no, n, x, y, r in pads:
        if n == net:
            out.append(Point(x, y).buffer(r))
    return unary_union(out)


pads = []
for f in get(T, "footprint"):
    ref = next(p[2] for p in get(f, "property") if p[1] == "Reference")
    x0, y0, a = [float(v) for v in get(f, "at")[0][1:]] + ([0] if len(get(f, "at")[0]) < 4 else [])
    for p in get(f, "pad"):
        if p[2] == "smd" or not name(p):
            continue
        x, y = [float(v) for v in get(p, "at")[0][1:3]]
        c, s = np.cos(np.radians(a)), np.sin(np.radians(a))
        pads.append((ref, p[1], name(p), x0 + c * x + s * y, y0 - s * x + c * y, min(float(v) for v in get(p, "size")[0][1:]) / 2))
vias = [(name(v), *[float(q) for q in get(v, "at")[0][1:3]]) for v in get(T, "via")]


def flow(net, source, sinks, amps):
    """Volts lost at each sink, the watts, and the most amps through one mm of width on either side."""
    shapes = [copper(net, l) for l in ("F.Cu", "B.Cu")]
    b = unary_union([s for s in shapes if not s.is_empty]).bounds
    xs, ys = np.arange(b[0], b[2], H) + H / 2, np.arange(b[1], b[3], H) + H / 2
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    on = np.stack([contains_xy(s, X, Y) if not s.is_empty else np.zeros_like(X, bool) for s in shapes])
    n = int(on.sum())
    idx = np.full(on.shape, -1)
    idx[on] = np.arange(n)
    I, J, G = [], [], []
    for a, b2 in ((idx[:, :-1], idx[:, 1:]), (idx[:, :, :-1], idx[:, :, 1:])):
        k = (a >= 0) & (b2 >= 0)
        I.append(a[k]), J.append(b2[k]), G.append(np.full(k.sum(), 1 / SHEET))
    join = [(x, y, r) for _, _, m, x, y, r in pads if m == net] + [(x, y, .3) for m, x, y in vias if m == net]
    for x, y, r in join:  # holes that connect both sides
        k = np.hypot(X - x, Y - y) < r
        a, b2 = idx[0][k], idx[1][k]
        g = (a >= 0) & (b2 >= 0)
        I.append(a[g]), J.append(b2[g]), G.append(np.full(g.sum(), 1e3))
    I, J, G = map(np.concatenate, (I, J, G))
    L = sp.coo_matrix((np.r_[G, G, -G, -G], (np.r_[I, J, I, J], np.r_[I, J, J, I])), (n, n)).tocsr()

    def at(ref):
        x, y, r = next((x, y, r) for q, _, m, x, y, r in pads if q == ref and m == net)
        k = idx[:, np.hypot(X - x, Y - y) < r]
        return k[k >= 0]
    f, zero = np.zeros(n), at(source)
    for s in sinks:
        f[at(s)] += amps / len(at(s))
    alive = np.zeros(n, bool)
    _, part = sp.csgraph.connected_components(L, directed=False)
    alive = part == part[zero[0]]
    alive[zero] = False
    k = np.where(alive)[0]
    u = np.zeros(n)
    u[k] = sl.spsolve(L[k][:, k].tocsc(), f[k])
    U = np.where(on, u[idx], np.nan)
    most = 0
    for l in (0, 1):
        jx, jy = np.abs(np.diff(U[l], axis=0)) / SHEET / H, np.abs(np.diff(U[l], axis=1)) / SHEET / H  # A per mm
        q = np.hypot(np.nan_to_num(jx[:, :-1]), np.nan_to_num(jy[:-1]))
        far = np.ones_like(q, bool)
        for _, _, m, x, y, r in pads:
            far &= np.hypot(X[:-1, :-1] - x, Y[:-1, :-1] - y) > r + .3
        most = max(most, float(np.percentile(q[far & (q > 0)], 99.9)) if (far & (q > 0)).any() else 0)
    return [float(u[at(s)].mean()) for s in sinks], float(u @ f), most


if __name__ == "__main__":
    amps = float(sys.argv[1]) if len(sys.argv) > 1 else 2.5
    for leg, c, sockets in (("FL", "J6", "J10 J11 J12"), ("FR", "J7", "J13 J14 J15"), ("RL", "J8", "J16 J17 J18"), ("RR", "J9", "J19 J20 J21")):
        net = "V" + str(int(c[1:]) - 5)
        for m in (net, "GND"):
            drop, watts, most = flow(m, c, sockets.split(), amps)
            print(f"{leg} {m:4s} {3 * amps:4.1f} A   lost {' '.join(f'{1000 * d:5.1f}' for d in drop)} mV   heat {watts:.3f} W   most {most:4.1f} A per mm", flush=True)
