# SPDX-License-Identifier: GPL-3.0-only
"""Print plates: print/*.stl laid out for a 220 x 220 mm bed, one 3MF for each plate. No printer settings inside.
python plates.py    after body.py"""
import json
import zipfile
from pathlib import Path

import trimesh as tr

HERE = Path(__file__).resolve().parent
P = HERE / "print"
BED, GAP = 206, 5
PLATES = {  # colours: black body, yellow covers, orange for everything that clicks, TPU soles
    "A_test_first": {"00_test_frame": 1, "00_test_seat": 1, "14_fork": 1},
    "B_black_body": ["01", "11", "12"],
    "C_black_legs": ["03", "04", "05"],
    "D_yellow_body": ["08", "10"],
    "E_yellow_legs": ["06", "07_shin"],
    "F_yellow_sides": ["09"],
    "G_orange_forks": ["14"],
    "H_orange_clips": ["02", "13"],
    "I_soft_soles_TPU": ["07_sole"],
    "J_cable_tags": ["15"],
    "K_gauge_FL_RR": ["16_gauge_FL"],  # one pair does for a whole class
    "L_gauge_FR_RL": ["16_gauge_FR"],
    # one school set of what wears or gets lost
    "S_orange_spares": {"14_fork": 4, "13_nose_clip": 1, "02_bar": 1, "02_cradle": 1},
}
XML = "http://schemas.openxmlformats.org/package/2006/"


def save(label, ids):
    if isinstance(ids, dict):
        parts = [k for k, n in ids.items() for _ in range(n)]
    else:
        parts = [k for k, v in json.loads((HERE / "printed.json").read_text()).items() if k.startswith(tuple(ids)) for _ in range(v["count"])]
    mesh = {k: tr.load_mesh(P / f"{k}.stl") for k in set(parts)}
    parts.sort(key=lambda k: -mesh[k].extents[1])
    x = y = row = wide = 0
    objects = items = ""
    for i, k in enumerate(parts, 1):
        m = mesh[k]
        w, h, _ = m.extents
        if x + w > BED:
            x, y, row = 0, y + row + GAP, 0
        assert y + h <= BED, (label, k, y + h)
        v = "".join(f'<vertex x="{a:.5f}" y="{b:.5f}" z="{c:.5f}"/>' for a, b, c in m.vertices - m.bounds[0])
        f = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces)
        objects += f'<object id="{i}" type="model" name="{k}"><mesh><vertices>{v}</vertices><triangles>{f}</triangles></mesh></object>'
        items += f'<item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {x + 7:.4f} {y + 7:.4f} 0"/>'
        x, row = x + w + GAP, max(row, h)
        wide = max(wide, x - GAP)
    path = P / f"{label}.3mf"
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", f'<Types xmlns="{XML}content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        z.writestr("_rels/.rels", f'<Relationships xmlns="{XML}relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        z.writestr("3D/3dmodel.model", f'<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources>{objects}</resources><build>{items}</build></model>')
    sc = tr.load_scene(path)
    assert sum(1 for _ in sc.graph.nodes_geometry) == len(parts) and all(m.is_volume for m in sc.geometry.values())
    cm3 = sum(abs(mesh[k].volume) for k in parts) / 1000
    print(f"{label:16s} {len(parts):2d} parts, {wide:.0f} x {y + row:.0f} mm, {cm3:.0f} cm3 of solid plastic")


if __name__ == "__main__":
    for label, ids in PLATES.items():
        save(label, ids)
