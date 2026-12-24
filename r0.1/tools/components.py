# SPDX-License-Identifier: GPL-3.0-only
from pathlib import Path
import os, math, csv, json, numpy as np, trimesh as tr, gerbonara as gr
import shapely.geometry as sh
import re

R = Path(__file__).resolve().parents[1]
os.chdir(R)
G = tr.load_scene("models/sarama.glb").geometry
hw = re.sub(r"\s+", "", Path("firmware/sarama/sarama.ino").read_text())


def table(f):
    return list(csv.DictReader(open(f, encoding="utf-8-sig")))


for B, dx, dy in [("Main", 49, 37), ("Nose", 7, 11)]:
    D = json.load(open("electronics/" + B + ".json"))
    A = Path("assembly") / B
    P = D["parts"]
    E = {}

    def check(r, v, n):
        assert r not in E
        q = P[r]
        actual = ["-" if t[2].startswith("unconnected") else t[2] for t in q["pads"]]
        assert (not v or v == q["val"]) and n.split() == actual, (r, v, n, q)
        E[r] = n

    if B == "Main":
        check(
            "A1",
            None,
            "3V3 - - - - - IO32 IO33 IO25 IO26 IO27 IO14 - GND IO13 - - - DEV5 GND BTN SCL - - SDA GND IO19 IO18 - IO17 IO16 IO4 - - - - - -",
        )
        check("J1", None, "VBAT GND")
        check("JP1", None, "V7 DEV5")
        for j in ["J2", "J3"]:
            check(j, None, "3V3 GND SCL SDA")
        check("J4", None, "BTN GND")
        check("R1", "2k2", "3V3 SCL")
        check("R2", "2k2", "3V3 SDA")
        check("R3", "10k", "3V3 BTN")
        check("C1", "100n 25V", "3V3 GND")
        assert "Wire.begin(21,22,400000)" in hw and "BTN=23" in hw
        gp = list(map(int, re.search(r"pins\[\]=\{([^}]+)", hw)[1].split(",")))
        for i, (key, rail) in enumerate(zip("0123456789AB", "115225336446")):
            check("R" + str(i + 10), "330", f"IO{gp[i]} S{key}")
            check("R" + str(i + 30), "10k", f"GND S{key}")
            check("J" + str(i + 10), None, f"S{key} V{rail} GND")
        for j in range(1, 8):
            check(f"U{j}", "AP63205WU-7", f"V{j} VBAT VBAT GND SW{j} BST{j}")
            check(f"L{j}", "4.7uH", f"SW{j} V{j}")
            check(f"C{j}1", "10u 25V", "VBAT GND")
            check(f"C{j}2", "100n 25V", "VBAT GND")
            check(f"C{j}3", "100n 25V", f"BST{j} SW{j}")
            for i in [4, 5]:
                check(f"C{j}{i}", "22u 16V", f"GND V{j}")
    else:
        check("U1", "VL53L0CXV0DH/1", "3V3 GND GND GND XSHUT GND IRQ - SDA SCL 3V3 GND")
        check("C1", "100n 16V", "3V3 GND")
        check("C2", "4u7 16V", "3V3 GND")
        check("C3", "100n 16V", "GND 3V3")
        check("R1", "10k", "XSHUT 3V3")
        check("R2", "10k", "IRQ 3V3")
        check("J1", None, "3V3 GND SCL SDA")
    assert set(E) == set(P)
    paste = gr.GerberFile.open(next(A.glob("*.gtp")))
    marks = {
        (round(p.x - 100, 4), round(-p.y - 100, 4)): (round(p.w, 4), round(p.h, 4))
        for a in paste.objects
        for p in a.to_primitives()
    }
    bom = {
        d.strip(): r["MPN"] for r in table(A / "SMT-BOM.csv") for d in r["Designator"].split(",")
    }
    xy = {r["Designator"]: r for r in table(A / "SMT-Centroids-mm.csv")}
    assert set(bom) == set(xy) == {k for k, p in P.items() if not p["pads"][0][5]}
    env = {}
    for k, m in G.items():
        if not k.startswith(B + "_") or k.endswith("FR4"):
            continue
        mn, mx = m.bounds
        env[k.split("_")[1]] = (mn, mx)

    def nearest(k):
        a, b = env[k]
        return min(
            (np.linalg.norm(np.maximum(0, np.maximum(a - d, c - b))), n)
            for n, (c, d) in env.items()
            if n != k
        )

    records = []
    for k in sorted(P):
        p = P[k]
        x, y = p["xy"]
        u, v = p["pads"][0][:2]
        if k in bom:
            r = xy[k]
            assert bom[k] == r["MPN"] and r["Layer"] == "Top"
            assert np.allclose(
                [
                    float(r[col])
                    for col in [
                        "Mid X (mm)",
                        "Mid Y (mm)",
                        "Rotation (deg CCW)",
                        "Pin 1 X (mm)",
                        "Pin 1 Y (mm)",
                    ]
                ],
                [x + dx, dy - y, (-p["ang"]) % 360, u + dx, dy - v],
            )
            for a, b, n, w, h, dr, fn in p["pads"]:
                assert marks.pop((round(a, 4), round(b, 4))) == (w, h)
            d, part = nearest(k)
            assert d > 0, (k, part, d)
            records.append([k, bom[k], E[k], part, round(d, 4), "PASS", "PASS"])
        else:
            records.append([k, p["val"], E[k], "", "", "manual", "manual"])
    assert not marks
    print(
        B,
        len(E),
        "nets-by-footprint checked.",
        len(bom),
        "SMT BOM and placement vectors matched.",
        sum(len(P[r]["pads"]) for r in bom),
        "paste windows, smallest modelled component box gaps",
        sorted((round(nearest(k)[0], 4), k, nearest(k)[1]) for k in bom)[:8],
    )
    with open(R / f"reports/{B}-part-check.csv", "w") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "Ref",
                "Part",
                "Nets in pad order",
                "Nearest model box",
                "Box gap mm",
                "SMT BOM and XY",
                "Paste",
            ]
        )
        w.writerows(records)
