# SPDX-License-Identifier: GPL-3.0-only
"""DC two-layer resistive sheet approximation from archived artwork. Linear steady state, no transient or rating claims."""

from pathlib import Path
import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as sla
from scipy.sparse.csgraph import connected_components, laplacian
import shapely as sh


STALL, LOGIC = 2.5, 1.0


def solve(pads, drills, board, step, net, allrefs):
    areas = [sh.unary_union([g for n, g in layer if n == net]) for layer in board.values()]
    rs = 0.01724 / 35  # ohm per square
    refs = {r: pt for pt, n, r in pads if n == net}
    x = np.arange(51.05, 149, step)
    y = np.arange(-136.95, -63, step)
    X, Y = np.meshgrid(x, y)
    g = np.array([sh.contains_xy(a, X, Y) for a in areas])
    idx = np.full(g.shape, -1, int)
    idx[g] = np.arange(g.sum())
    edges = []

    def edge(A, B, R):
        mask = (A >= 0) & (B >= 0)
        edges.append((A[mask], B[mask], np.full(mask.sum(), 1 / R)))

    edge(idx[:, :, :-1], idx[:, :, 1:], rs)
    edge(idx[:, :-1], idx[:, 1:], rs)

    def node(pt, layer=0):
        xx, yy = pt
        i = np.argmin(abs(x - xx))
        j = np.argmin(abs(y - yy))
        z = idx[layer, j, i]
        assert z >= 0, (pt, layer)
        return z

    for name, pt in refs.items():
        if pt in drills:
            d = drills[pt][0]
            edge(np.array([node(pt)]), np.array([node(pt, 1)]), 0.01724 * 1.6 / (np.pi * d * 20))
    I = np.zeros(g.sum())
    # Worst case: three stalled servos per leg at 2.5 A. 1 A logic for both S3 boards. 7.4 V 85 percent.
    feed = LOGIC * 5 / (7.4 * 0.85)
    if net == "GND":
        I[node(refs["U5.4"])] += feed - LOGIC
        for r in ["A1.40", "J5.2"]:
            I[node(refs[r])] += LOGIC / 2
        for j in range(10, 22):
            I[node(refs[f"J{j}.3"])] += STALL
    elif net == "VBAT":
        I[node(refs["U5.3"])] += feed
    else:
        R = [r for r in refs if r.endswith(".2") and r[0] == "J" and int(r[1:-2]) >= 10]
        assert len(R) == 3
        for r in R:
            I[node(refs[r])] += STALL
    # Each fused leg pair and the logic pair leave the board separately and join at the external star.
    source = {"VBAT": ["J1.1"], "GND": ["J1.2", "J6.2", "J7.2", "J8.2", "J9.2"]}
    ground = [node(refs[r]) for r in source.get(net) or ["J" + str(5 + int(net[1:])) + ".1"]]
    A, B, V = [np.concatenate(w) for w in zip(*edges)]
    W = sp.coo_matrix((V, (A, B)), shape=(len(I), len(I))).tocsr()
    W = W + W.T
    cc, lab = connected_components(W, directed=False)
    sel = lab == lab[ground[0]]
    assert (lab[ground] == lab[ground[0]]).all()
    assert not np.any(I[~sel])
    sel[ground] = False
    L = laplacian(W).tocsr()[sel][:, sel]
    U = np.zeros_like(I)
    U[sel] = sla.spsolve(L, I[sel], permc_spec="MMD_AT_PLUS_A")
    print(
        net,
        "step",
        step,
        "nodes",
        len(I),
        "source A",
        round(I.sum(), 3),
        "mV min/max",
        round(U.min() * 1000, 3),
        round(U.max() * 1000, 3),
        "copper loss mW",
        round(1000 * I @ U, 3),
    )
    print("mV relative to the feed pads of this net (supply nets positive = drop)")
    print(
        " ".join(
            f"{r}={1000*U[node(pt)]:.2f}"
            for r, pt in refs.items()
            if r.startswith(("J", "A", "U"))
        )
    )


"""Read both raw fabrication archives and recover copper islands, drills and plated connectivity."""
import json, os, zipfile, tempfile, collections, math, warnings
from pathlib import Path
import gerbonara as gr
from shapely.geometry import box, Polygon, Point, LineString
from shapely.affinity import rotate
from shapely import unary_union
import networkx as nx

os.chdir(Path(__file__).resolve().parents[1])
warnings.filterwarnings("ignore", message=".*G90 header statement found after end.*")


def geom(p):
    assert p.polarity_dark
    k = type(p).__name__
    if k == "Circle":
        return Point(p.x, p.y).buffer(p.r)
    if k == "Rectangle":
        return rotate(
            box(p.x - p.w / 2, p.y - p.h / 2, p.x + p.w / 2, p.y + p.h / 2),
            p.rotation,
            use_radians=True,
        )
    if k == "Line":
        return LineString([(p.x1, p.y1), (p.x2, p.y2)]).buffer(p.width / 2)
    if k == "ArcPoly":
        assert not any(p.arc_centers)
        return Polygon(p.outline).buffer(0)
    raise AssertionError(k)


def key(x, y):
    return (round(x, 4), round(y, 4))


def run(name):
    d = json.loads(Path("electronics/" + name + ".json").read_text())

    def cv(x, y):
        return key(100 + x, -100 - y)

    D = {}
    holes = {}
    G = nx.Graph()
    with zipfile.ZipFile(
        "electronics/fab/sarama-r0.1-" + name + "-PCBWay.zip"
    ) as f, tempfile.TemporaryDirectory() as tmp:
        assert f.testzip() is None
        assert len(f.namelist()) == (9 if name == "Main" else 8)
        f.extractall(tmp)
        for p in Path(tmp).iterdir():
            if p.suffix == ".drl":
                for a in gr.ExcellonFile.open(p).objects:
                    u = next(iter(a.to_primitives()))
                    assert key(u.x, u.y) not in holes
                    holes[key(u.x, u.y)] = round(u.r * 2, 4), "NPTH" not in p.name
            else:
                D[p.suffix] = [q for a in gr.GerberFile.open(p).objects for q in a.to_primitives()]
    assert set(D) == {".gtl", ".gbl", ".gts", ".gbs", ".gto", ".gbo", ".gm1"}
    expected = set(cv(*p) for p in d["border"])
    outline = nx.Graph()
    for k in D[".gm1"]:
        outline.add_edge(key(k.x1, k.y1), key(k.x2, k.y2))
    assert (
        nx.is_connected(outline)
        and set(outline) == expected
        and all(deg == 2 for _, deg in outline.degree())
    )
    pads = []
    drills = {cv(x, y): (dia, False) for x, y, dia in d["holes"]}
    for ref, p in d["parts"].items():
        for i, (x, y, n, w, h, dia, fn) in enumerate(p["pads"]):
            pads.append((cv(x, y), n, ref + "." + str(i + 1)))
            if dia:
                drills[cv(x, y)] = (dia, True)
    for i, (n, x, y) in enumerate(d["via"]):
        pads.append((cv(x, y), n, "via" + str(i)))
        drills[cv(x, y)] = (0.35, True)
    assert drills == holes, (list(set(drills) - set(holes))[:3], list(set(holes) - set(drills))[:3])
    for k in [".gts", ".gbs"]:
        masks = unary_union([geom(p) for p in D[k]])
        for pos, _, ref in pads:
            if ref.startswith("via"):
                assert masks.distance(Point(pos)) > 0.175, ref
            elif k == ".gts" or pos in drills:
                assert masks.intersects(Point(pos))
    for lay in [".gtl", ".gbl"]:
        shape = unary_union([geom(p) for p in D[lay]]).buffer(0)
        regions = list(shape.geoms) if shape.geom_type == "MultiPolygon" else [shape]
        for pos, (dia, plated) in holes.items():
            if plated:
                assert shape.contains(Point(pos).buffer(dia / 2 + 0.135)), (lay, pos)
            else:
                assert shape.distance(Point(pos)) >= dia / 2 + 0.18
        for pos, n, ref in pads:
            if lay == ".gbl" and pos not in drills:
                continue
            ids = [i for i, r in enumerate(regions) if r.contains(Point(pos))]
            assert len(ids) == 1, (pos, ref)
            G.add_edge(ref, (lay, ids[0]))
    nets = collections.defaultdict(set)
    sets = collections.defaultdict(set)
    lookup = {ref: n for _, n, ref in pads}
    for i, comp in enumerate(nx.connected_components(G)):
        for node in comp:
            if node in lookup:
                nets[lookup[node]].add(i)
                sets[i].add(lookup[node])
    assert all(len(x) == 1 for x in sets.values()), [x for x in sets.values() if len(x) > 1]
    assert all(len(x) == 1 for x in nets.values()), [x for x in nets if len(nets[x]) > 1]
    print(
        name,
        "PASS |",
        len(pads) - len(d["via"]),
        "pads,",
        len(d["via"]),
        "vias,",
        len(nets),
        "nets including NC. Copper connectivity and isolation match the design.",
    )
    print("Finished holes (mm, plated) and counts", dict(collections.Counter(holes.values())))
    print(
        "One closed perimeter. All drill centres and diameters matched. Both masks cover all vias. No Open/Short discrepancies detected by nominal artwork reconstruction."
    )
    print(
        "This is a geometry check, before plating and tolerance. No physical fabrication or electrical test."
    )
    netlist = {ref: n for pt, n, ref in pads}
    for k in [".gts", ".gbs"]:
        shape = unary_union([geom(p) for p in D[k]])
        arr = list(shape.geoms)
        print(
            k,
            "mask windows",
            len(arr),
            "min mask dam",
            round(min(x.distance(y) for x, y in itertools.combinations(arr, 2)), 4),
        )
    boundary = Polygon([cv(*p) for p in d["border"]])
    board = {}
    for lay in [".gtl", ".gbl"]:
        board[lay] = []
        shape = unary_union([geom(p) for p in D[lay]]).buffer(0)
        regions = list(shape.geoms) if shape.geom_type == "MultiPolygon" else [shape]
        for i, r in enumerate(regions):
            ns = {
                n
                for pos, n, ref in pads
                if (lay == ".gtl" or pos in drills) and r.contains(Point(pos))
            }
            assert len(ns) <= 1
            board[lay].append((next(iter(ns)) if ns else "orphan" + str(i), r))
        dif = min(
            (a.distance(b), n, m)
            for (n, a), (m, b) in itertools.combinations(board[lay], 2)
            if n != m
        )
        print(
            lay,
            "copper gap",
            dif,
            "edge",
            boundary.exterior.distance(shape),
            "GND area incl drills",
            round(sum(a.area for n, a in board[lay] if n == "GND") / boundary.area * 100, 2),
            "%",
        )
        print("unassigned copper islands", sum(n.startswith("orphan") for n, a in board[lay]))
        for x, y, dia in d["holes"]:
            pt = Point(cv(x, y))
            print(
                "Mount",
                x,
                y,
                "copper to drilled edge",
                round(shape.distance(pt) - dia / 2, 4),
                "nearest non-GND to axis",
                round(min(a.distance(pt) for n, a in board[lay] if n != "GND"), 4),
            )
        for i, (pt, (dia, pl)) in enumerate(holes.items()):
            if not pl:
                continue
            a = shape.boundary.distance(Point(pt)) - dia / 2
            assert a > 0.135
        print(
            "smallest ring to copper edge",
            min(
                round(shape.boundary.distance(Point(pt)) - dia / 2, 4)
                for pt, (dia, pl) in holes.items()
                if pl
            ),
        )
        if name == "Main":
            traces = [
                (n, LineString((cv(x, y), cv(u, v))))
                for n, w, x, y, u, v, l in d["tracks"]
                if l == int(lay == ".gtl") and n in ["SDA", "SCL", "DEV5", "3V3", "BTN"]
            ]
            for net in ["SCL", "SDA", "DEV5", "3V3", "BTN"]:
                geomtr = unary_union([a for n, a in traces if n == net])
                if geomtr.length:
                    print(
                        "Opposite",
                        lay,
                        net,
                        "route length / over ground void",
                        round(geomtr.length, 2),
                        round(
                            geomtr.difference(
                                unary_union([a for n, a in board[lay] if n == "GND"])
                            ).length,
                            2,
                        ),
                    )
    if name == "Main":
        for x, y, dia in d["holes"]:
            pt = Point(cv(x, y))
            print(
                "3.8 mm head mask window clearance",
                x,
                y,
                round(
                    unary_union([geom(p) for p in D[".gts"] if not geom(p).contains(pt)]).distance(
                        pt
                    )
                    - 1.9,
                    3,
                ),
            )
        print("Largest connected GND region on each layer, solid PTH assumption, no drilled voids")
        for lay in board:
            a = max((a for n, a in board[lay] if n == "GND"), key=lambda a: a.area)
            print(
                lay,
                round(a.area, 2),
                [
                    ref
                    for pt, n, ref in pads
                    if n == "GND"
                    and not ref.startswith("via")
                    and pt in drills
                    and not a.contains(Point(pt))
                ],
            )
        print(
            "Test continuous planar GND corridors from J1.2 to servo grounds with morphological erosion. PTH centers solid, no transitions between layers."
        )
        for lay in board:
            refpt = {
                ref: Point(pt)
                for pt, n, ref in pads
                if n == "GND" and pt in drills and ref.startswith("J")
            }
            for w in [0.25, 0.5, 0.75, 1.0, 1.3]:
                a = next(a for n, a in board[lay] if n == "GND" and a.contains(refpt["J1.2"]))
                sh = a.buffer(-w / 2)
                sh = next(
                    (i for i in getattr(sh, "geoms", [sh]) if i.contains(refpt["J1.2"])), None
                )
                print(lay, w, [r for r, q in refpt.items() if sh is not None and sh.contains(q)])
    print("net / segments / widths / layer lengths / via count")
    with open(o / (name + "-routes.csv"), "w") as f:
        wr = csv.writer(f)
        wr.writerow(["Net", "Segments", "Widths mm", "Front mm", "Back mm", "Vias"])
        for n in sorted({n for n, *_ in d["tracks"]} | {n for n, *_ in d["via"]}):
            A = [r for r in d["tracks"] if r[0] == n]
            row = [
                n,
                len(A),
                " ".join(map(str, sorted({r[1] for r in A}))),
                *[
                    round(sum(math.hypot(x - u, y - v) for _, w, x, y, u, v, ll in A if l == ll), 3)
                    for l in [0, 1]
                ],
                sum(r[0] == n for r in d["via"]),
            ]
            wr.writerow(row)
            if n in ["GND", "V5", "3V3", "VBAT", "SDA", "SCL", "DEV5", "TXB", "RXB", "P0"]:
                print(row)

    if name == "Main":
        # Measure sensitivity to the finite grid. This is a DC estimate only.
        for net in ["VBAT", "GND", "V1", "V2", "V3", "V4"]:
            for step in [0.20, 0.14]:
                solve(pads, drills, board, step, net, netlist)


import csv, itertools

o = Path("reports")
for n in ["Nose", "Main"]:
    run(n)
