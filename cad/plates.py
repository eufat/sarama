# SPDX-License-Identifier: GPL-3.0-only
"""Neutral 3MF. Separate build items in print orientation. No printer settings."""

import trimesh as tr, zipfile, json
from pathlib import Path

D = Path(__file__).resolve().parent
P = D.parent / "print"


def save(label, ids):
    parts = []
    for k, v in json.loads((D / "print-check.json").read_text()).items():
        if int(k[:2]) in ids:
            parts += [k] * max(1, v[0])
    X = Y = H = 0
    objects = items = ""
    for i, k in enumerate(parts, 1):
        m = tr.load_mesh(P / (k + ".stl"))
        w, h, _ = m.extents
        # Reserve the outer bed margin and leave 6 mm between adjacent bounds.
        if X + w > 225:
            X = 0
            Y += H + 6
            H = 0
        assert Y + h < 225
        v = "".join(
            f'<vertex x="{x:.6f}" y="{y:.6f}" z="{z:.6f}"/>' for x, y, z in m.vertices - m.bounds[0]
        )
        f = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces)
        objects += f'<object id="{i}" type="model" name="{k}"><mesh><vertices>{v}</vertices><triangles>{f}</triangles></mesh></object>'
        items += f'<item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {X+15:.5f} {Y+15:.5f} 0"/>'
        X += w + 6
        H = max(H, h)
    path = P / (label + ".3mf")
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr(
            "[Content_Types].xml",
            '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>',
        )
        z.writestr(
            "_rels/.rels",
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>',
        )
        z.writestr(
            "3D/3dmodel.model",
            f'<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources>{objects}</resources><build>{items}</build></model>',
        )
    sc = tr.load_scene(path)
    assert len(sc.geometry) == len(parts) and all(m.is_volume for m in sc.geometry.values())
    print(label, len(parts), sc.bounds)


save("A_fit", [0])
save("B_keel", [1])
save("C_carriers", [3, 4])
save("D_limbs", [5, 7])
save("E_gold", [6, 8, 9])
save("F_inserts", [11, 12])
save("G_ends", [10])
