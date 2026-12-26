# SPDX-License-Identifier: GPL-3.0-only
"""Make the crowd-weight sarama mesh for the live viewer from models/sarama.glb.

The full GLB is ~194k triangles; a thousand of those per frame is too much for a
browser. Parts hidden under the hood (PCB, component tails, wiring, battery) and
fasteners under 6 mm are dropped, the rest is merged per (moving group, colour)
and decimated. Geometry stays in the CAD frame in millimetres, exactly as
cad/pose.py expects, so the browser can reuse its joint transforms unchanged.

Output: rl/viewer/sarama-lod.bin (SARAMA_BODY=mg996 or mg996c: sarama-lod-mg996.bin, sarama-lod-mg996c.bin) = uint32 header length, JSON header, float32
non-indexed triangle positions.
"""

import json
import struct
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
import trimesh as tr

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
from robots import MESH, MG996, MODEL, R  # noqa: E402
TAGS = ["base"] + [l + j for l in ["FL", "FR", "RL", "RR"] for j in "AHK"]
HIDDEN = ("Main_", "tail_", "wire", "cable_", "strap", "pad", "Battery", "lead_", "UBEC", "Alarm", "Lever", "LeftCradle", "RightCradle", "Fuse", "XT", "XH", "Bar")


def cluster(m, cell):
    """Vertex-clustering decimation: snap to a cell-mm grid, drop collapsed faces.

    The CAD meshes are full of sharp feature edges that stall quadric decimation
    (it stops at ~55% of the original no matter the target). Clustering always
    reaches its budget and keeps silhouettes, which is what a crowd view needs.
    """
    key = np.round(m.vertices / cell).astype(np.int64)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    # Each cluster takes the mean position of its members, not the grid centre.
    pos = np.zeros((len(uniq), 3))
    np.add.at(pos, inv.ravel(), m.vertices)
    pos /= np.bincount(inv.ravel(), minlength=len(uniq))[:, None]
    f = inv.ravel()[m.faces]
    ok = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
    f = np.unique(np.sort(f[ok], 1), axis=0, return_index=True)[1]
    faces = inv.ravel()[m.faces][ok][np.sort(f)]
    return tr.Trimesh(pos, faces, process=False)


def main(cell=float(sys.argv[1]) if len(sys.argv) > 1 else 2.0):
    scene = tr.load_scene(MODEL[0])
    groups = json.loads(MODEL[1].read_text())
    merged = defaultdict(list)
    for name, m in scene.geometry.items():
        if name.startswith(HIDDEN) or m.extents.max() < 6:
            continue
        col = tuple(np.round(np.array(m.visual.material.baseColorFactor[:3]) / 255, 3))
        merged[(groups[name], col)].append(m)
    total = sum(len(x.faces) for ms in merged.values() for x in ms)
    chunks, blobs, off = [], [], 0
    for (g, col), ms in sorted(merged.items(), key=lambda kv: TAGS.index(kv[0][0])):
        m = cluster(tr.util.concatenate(ms), cell)
        tri = m.triangles.astype("<f4")
        chunks.append(dict(group=TAGS.index(g), color=[float(c) for c in col], offset=off, count=len(tri) * 3))
        blobs.append(tri.tobytes())
        off += len(tri) * 3
    head = dict(chunks=chunks, tags=TAGS, units="mm", frame="CAD +X fwd +Z up")
    if MG996:
        head["geom"] = dict(hip_x=R.hip_x * 1000, hip_y=R.hip_y * 1000, thigh=R.thigh * 1000, home=np.radians([-5.02838327, 29.35722205, 57.23753270]).tolist())
    head = json.dumps(head).encode()
    head += b" " * (-len(head) % 4)  # keep float data 4-byte aligned for Float32Array
    out = REPO / "rl/viewer" / MESH
    out.parent.mkdir(exist_ok=True)
    out.write_bytes(struct.pack("<I", len(head)) + head + b"".join(blobs))
    print(f"{len(chunks)} chunks, {off // 3} triangles at {cell} mm cells (from {total}), {out.stat().st_size / 1e6:.2f} MB -> {out}")


if __name__ == "__main__":
    main()
