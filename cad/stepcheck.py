# SPDX-License-Identifier: GPL-3.0-only
from pathlib import Path
import numpy as np, trimesh as tr, json, cadquery as cq, os
from vtkmodules.vtkFiltersCore import vtkImplicitPolyDataDistance
from vtkmodules.vtkIOGeometry import vtkSTLReader
from tempfile import TemporaryDirectory

os.chdir(Path(__file__).resolve().parents[1])
a = cq.importers.importStep("cad/Printables.step")
solids = sorted(a.solids().vals(), key=lambda o: o.BoundingBox().ymin)
keys = list(json.load(open("cad/print-check.json")))
assert len(solids) == len(keys)


def dist(points, file):
    r = vtkSTLReader()
    r.SetFileName(str(file))
    r.Update()
    fn = vtkImplicitPolyDataDistance()
    fn.SetInput(r.GetOutput())
    return max(abs(fn.EvaluateFunction(q)) for q in points)


print(
    "Actual print meshes to STEP tessellation. Bidirectional max vertex-to-surface distances (mm), STL vs tessellated STEP volume delta (%)."
)
with TemporaryDirectory() as d:
    for i, (k, o) in enumerate(zip(keys, solids)):
        obj = o.translate((0, -200 * (i + 1), 0))
        assert obj.isValid()
        st = "print/" + k + ".stl"
        other = d + "/" + k + ".stl"
        obj.exportStl(other, tolerance=0.012, angularTolerance=0.09)
        x = tr.load_mesh(st)
        y = tr.load_mesh(other)
        a, b = dist(x.vertices, other), dist(y.vertices, st)
        assert abs(x.volume / y.volume - 1) < 0.01, (k, x.volume, y.volume)
        # A 0.15 mm tessellation gate is separate from physical printing tolerances.
        assert x.is_volume and x.is_watertight and x.body_count == 1 and max(a, b) < 0.15, (k, a, b)
        print(k, round(a, 5), round(b, 5), round((x.volume / y.volume - 1) * 100, 4), flush=True)
