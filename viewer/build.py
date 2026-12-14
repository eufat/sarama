# SPDX-License-Identifier: GPL-3.0-only
from pathlib import Path
import os, sys

R = Path(__file__).resolve().parent.parent
os.chdir(R)
sys.path.extend([str(R / "cad"), str(R / "sim")])
from dog import *
from pose import legs, tags, transforms
import trimesh as tr, base64, json
from trimesh.transformations import quaternion_matrix

s = tr.load_scene("models/sarama.glb")
G = json.load(open("cad/groups.json"))
parts = [
    [
        name,
        tags.index(G[name]),
        (m.visual.material.baseColorFactor[:3] / 255).round(4).tolist(),
        base64.b64encode(m.triangles.astype("<f4").tobytes()).decode(),
        m.bounds.mean(0).round(2).tolist(),
        m.bounds.round(2).tolist(),
    ]
    for name, m in s.geometry.items()
]
replays = {}
for mode in [
    "fast",
    "weave",
    "orbit",
    "walk",
    "reverse",
    "left",
    "right",
    "sideL",
    "sideR",
    "leanL",
    "leanR",
    "hop",
]:
    trace = []
    rollout(np.load("sim/policy.npy"), trace=trace, mode=mode)
    frames = []
    # The tracking view removes planar travel but keeps height, orientation and joint motion.
    for row in trace:
        t, x, y, z, *_ = row
        mat = quaternion_matrix(row[4:8])
        mat[:3, 3] = np.array([0, 0, z]) * 1000
        matrices = [mat]
        for i in range(4):
            matrices.extend([mat @ T for T in transforms(i, row[8 + 3 * i : 11 + 3 * i])])
        roll = math.degrees(atan2(mat[2, 1], mat[2, 2]))
        yaw = math.degrees(atan2(mat[1, 0], mat[0, 0]))
        frames.append(
            [
                round(x * 1000, 1),
                round(y * 1000, 1),
                round(yaw, 1),
                round(roll, 1),
                [v.T.flatten().round(6).tolist() for v in matrices],
            ]
        )
    replays[mode] = frames
# Steps must never point at stale geometry.
for step in json.load(open("viewer/steps.json")):
    assert set(step["parts"]) <= set(G) and set(step["labs"]) <= set(step["parts"]), step["num"]
assert all(len(f) == 150 for f in replays.values())
open("viewer/sarama.html", "w").write(
    open("viewer/template.html")
    .read()
    .replace("STEPDATA", open("viewer/steps.json").read())
    .replace("PARTDATA", json.dumps(parts))
    .replace("FRAMESET", json.dumps(replays, separators=(",", ":")))
)
