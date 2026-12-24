# SPDX-License-Identifier: GPL-3.0-only
"""Check scale, mesh integrity, plate spacing and the GLB kinematic groups."""

import json, sys, itertools
import numpy as np, trimesh as tr
from pathlib import Path

sys.path.insert(0, "cad")
from pose import legs, transforms, tags, a0, h0, k0

summary = json.loads(Path("cad/print-check.json").read_text())
for key, (_, size, volume) in summary.items():
    m = tr.load_mesh("print/" + key + ".stl")
    assert m.is_volume and m.is_watertight and m.body_count == 1, key
    assert np.allclose(m.extents, size, atol=0.002), key
    assert abs(m.volume / 1000 - volume) < max(0.005, volume * 0.01), key
for p in Path("print").glob("*.3mf"):
    scene = tr.load_scene(p)
    assert np.min(scene.bounds[0]) >= -0.001 and max(scene.bounds[1]) <= 256, p
    ms = scene.dump()
    assert all(x.is_volume and abs(x.bounds[0][2]) < 0.001 for x in ms)
    for a, b in itertools.combinations(ms, 2):
        assert (
            np.max(np.maximum(a.bounds[0, :2] - b.bounds[1, :2], b.bounds[0, :2] - a.bounds[1, :2]))
            >= 5.99
        ), p
model = tr.load_scene("models/sarama.glb")
groups = json.loads(Path("cad/groups.json").read_text())
assert set(model.geometry) == set(groups) and set(groups.values()) == set(tags)
assert 0.25 < max(model.extents) < 0.32
for i, name in enumerate(legs):
    for mat in transforms(i, (a0, h0, k0)):
        assert np.allclose(mat, np.eye(4))
    for j, body in zip("AHK", ["base", name + "A", name + "H"]):
        assert groups[name + j + "Servo"] == body and groups[name + j + "Horn"] == name + j
print(len(summary), "STLs, seven plates and", len(groups), "assembled geometries checked")
