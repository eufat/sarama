# SPDX-License-Identifier: GPL-3.0-only
"""Pairwise interference test on the simulated joint angles rendered in the HTML viewer."""

from pathlib import Path
import sys, json, itertools, trimesh as tr, numpy as np
from pose import legs, transforms, tags

D = Path(__file__).resolve().parent
sys.path.insert(0, str(D.parent / "sim"))
import dog

model = tr.load_scene(D.parent / "models/sarama.glb")
names = json.loads((D / "groups.json").read_text())
groups = {t: tr.collision.CollisionManager() for t in tags}
for k, g in names.items():
    groups[g].add_object(k, model.geometry[k])
pairs = list(itertools.combinations(groups.values(), 2))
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
    dog.rollout(np.load(dog.ROOT / "policy.npy"), trace=trace, mode=mode)
    hits = {}
    for frame, row in enumerate(trace):
        matrices = [np.eye(4)]
        for i in range(4):
            matrices.extend(transforms(i, row[8 + 3 * i : 11 + 3 * i]))
        for k, g in names.items():
            if g != "base":
                groups[g].set_transform(k, matrices[tags.index(g)])
        for a, b in pairs:
            hit, touch = a.in_collision_other(b, return_names=True)
            for k in touch:
                hits.setdefault(k, frame)
    print(
        mode, len(trace), "frames x", len(pairs), "group pairs, first hit by pair", hits, flush=True
    )

    assert len(trace) == 150 and not hits, (mode, hits)
