# SPDX-License-Identifier: GPL-3.0-only
"""The robot's 3D model, made light enough for a phone: what can be seen from outside, by joint.

    rl/.venv/bin/python rl/control/ios/make_model.py                     the clip-on MG996R robot, writes Sarama/robot-MG996R.bin
    SARAMA_BODY=mg996 rl/.venv/bin/python rl/control/ios/make_model.py   the screwed MG996R robot, same file

The file: a 4-byte length, a JSON list of pieces, then for all pieces positions (3 int16, 0.01 mm),
normals (3 int8 and a zero) and triangles (uint32).
"""
import json
import os
import struct
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RL = HERE.parents[1]
sys.path[:0] = [str(RL), str(RL / "assembly"), str(RL.parent / "cad")]
os.environ.setdefault("SARAMA_BODY", "mg996c")
from robots import MG996, MODEL  # noqa: E402
from shade import shade  # noqa: E402

LINKS = ["base"] + [l + a for l in ("FL", "FR", "RL", "RR") for a in "AHK"]


def mg90s():
    import geometry as G
    keep = ("keel", "door", "hood", "blade", "shell", "nose", "tail", "mount", "servo", "horn", "carrier", "thigh", "cowl", "shin", "sole", "lever", "stop", "switch")
    skip = ("tail_", "noseplug", "nosesocket", "stopbase", "cowlscrew")
    for name in G.order:
        n = G.nodes[name]
        short = name.split(".")[-1]
        if n["link"] not in LINKS or not short.startswith(keep) or short.startswith(skip):
            continue
        for m, col, mat, *_ in n["p"]:
            kind, rough, metal = G.MATS[mat]
            yield (n["link"], col, round(rough, 2), metal), m


def mg996():
    import trimesh as tr
    keep = ("Keel", "Hood", "FrontShell", "FrontInsert", "FrontBlade", "RearShell", "RearInsert", "RearBlade", "Nose_", "BoardA_",
            "Carrier", "Thigh", "Cowl", "Shin", "Sole", "AServo", "HServo", "KServo", "AHorn", "HHorn", "KHorn", "ABolt", "HBolt", "KBolt", "AHead", "HHead", "KHead",
            "RearLid", "FrontLid", "LeftBlade", "RightBlade", "Door", "NoseClip", "AFork", "HFork", "KFork", "AShoe", "HShoe", "KShoe", "AScrew", "HScrew", "KScrew", "Switch", "Button")
    # The release's colours, and how they reflect: rubber, steel, circuit board, or printed plastic.
    look = {"#0d1013": (.9, 0), "#899199": (.28, 1), "#acb6bc": (.28, 1), "#0c7154": (.6, 0)}
    groups = json.loads(MODEL[1].read_text())
    for name, m in tr.load(MODEL[0]).geometry.items():
        if not name[2 * (name[:2] in ("FL", "FR", "RL", "RR")):].startswith(keep):
            continue
        col = "#%02x%02x%02x" % tuple(int(v) for v in m.visual.material.baseColorFactor[:3])
        rough, metal = (.3, 0) if "Servo" in name else (.12, 0) if "Lens" in name else look.get(col, (.46, 0))
        yield (groups[name], "#ffb912" if col in ("#ffb600", "#ffba00") else col, rough, metal), m


def main():
    import trimesh as tr
    groups = {}
    for key, m in (mg996 if MG996 else mg90s)():
        groups.setdefault(key, []).append(m)
    out, V, N, F, at, first = [], [], [], [], 0, 0
    for (link, col, rough, metal), ms in sorted(groups.items(), key=lambda k: LINKS.index(k[0][0])):
        v, n, f = shade(tr.util.concatenate(ms))
        f = np.asarray(f).reshape(-1)
        out.append(dict(link=LINKS.index(link), color=col, rough=rough, metal=metal, vertex=at, vertices=len(v), index=first, indices=len(f)))
        V.append(np.round(v * 100).astype("<i2")), N.append(np.c_[np.round(n * 127), np.zeros(len(n))].astype("i1")), F.append(f.astype("<u4"))
        at += len(v)
        first += len(f)
    head = json.dumps(dict(vertices=at, indices=first, pieces=out)).encode()
    head += b" " * (-len(head) % 4)
    pad = lambda b: b + b"\0" * (-len(b) % 4)
    data = struct.pack("<I", len(head)) + head + pad(np.concatenate(V).tobytes()) + np.concatenate(N).tobytes() + np.concatenate(F).tobytes()
    to = HERE / f"Sarama/robot-{'MG996R' if MG996 else 'MG90S'}.bin"
    to.write_bytes(data)
    print(f"{to.name}: {len(out)} pieces, {at} points, {first // 3} triangles, {len(data) / 1e6:.1f} MB")
    print(sorted({k[1] for k in groups}))
    b = np.concatenate([v for v, o in zip(V, out) if o["link"] == 0]) / 100
    print("body from", b.min(0), "to", b.max(0), "mm around the middle of the hips")


main()
