# SPDX-License-Identifier: GPL-3.0-only
"""lock/parts.json for lock/index.html: the parts of one knee, all in the frame of the shin (x across, y down the leg, z away from the servo).
    ~/.local/share/sarama-cad/bin/python rl/mg996/clip/lock_data.py      after assemble.py"""
import base64
import json

import numpy as np
import trimesh as tr

import assemble as A
import body as B
import guide_data as D

P = A.places()
G = tr.load_scene(B.HERE / "sarama-clip.glb").geometry
home = np.linalg.inv(P["FLShin"][1])
b64 = lambda a: base64.b64encode(a.tobytes()).decode()
out = []


def add(name, m, M):
    m = m.copy()
    m.apply_transform(home @ M)
    m.merge_vertices(merge_tex=True, merge_norm=True)
    m = tr.graph.smooth_shade(m, angle=.55)
    lo, hi = m.bounds
    k = 65535 / (hi - lo).max()
    f = m.faces.astype("<u2" if len(m.vertices) < 65536 else "<u4")
    out.append(dict(id=name, lo=lo.round(4).tolist(), k=round(1 / k, 9), wide=f.dtype.itemsize == 4, v=b64(np.round((m.vertices - lo) * k).astype("<u2")),
                    n=b64(np.round(np.nan_to_num(m.vertex_normals) * 127).astype("i1")), f=b64(f)))
    print(f"{name:7s}", m.bounds.round(1).tolist(), len(f), "triangles")


for name, key in dict(thigh="FLThigh", fork="FLKFork", horn="FLKHorn", shin="FLShin", sole="FLSole").items():
    add(name, B.mesh(A.SHAPES[P[key][0]](), .04, .2), P[key][1])
for name, key in dict(screw=D.MID, four=D.FOUR).items():  # the middle screw with its washer, and the four around it
    add(name, B.mesh(D.solids()[key], .03, .2), P["FLKHorn"][1])
add("servo", G["FLKServo"], np.eye(4))
(B.HERE / "lock").mkdir(exist_ok=True)
(B.HERE / "lock/parts.json").write_text("[\n" + ",\n".join(json.dumps(r, separators=(",", ":")) for r in out) + "\n]\n")
print((B.HERE / "lock/parts.json").stat().st_size // 1000, "KB")
print("disc frame", (home @ P["FLKHorn"][1]).round(3).tolist())
print("servo frame", (home @ P["FLKFork"][1]).round(3).tolist())
