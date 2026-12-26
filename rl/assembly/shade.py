# SPDX-License-Identifier: GPL-3.0-only
"""Points and normals for drawing: smooth over soft edges, sharp over hard ones."""
import numpy as np

CREASE = np.cos(np.radians(34))


def shade(mesh):
    v, inv = np.unique(np.round(mesh.vertices, 4), axis=0, return_inverse=True)
    f = inv.reshape(-1)[mesh.faces]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
    n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    area = np.linalg.norm(n, axis=1)
    f, n, area = f[area > 1e-9], n[area > 1e-9], area[area > 1e-9]
    unit = n / area[:, None]
    vert, face = f.reshape(-1), np.repeat(np.arange(len(f)), 3)
    order = np.argsort(vert, kind="stable")
    start = np.searchsorted(vert[order], np.arange(len(v)))
    size = np.bincount(vert, minlength=len(v))
    reps = size[vert]
    corner = np.repeat(np.arange(len(vert)), reps)
    other = face[order[np.repeat(start[vert], reps) + np.arange(reps.sum()) - np.repeat(np.cumsum(reps) - reps, reps)]]
    near = (unit[face[corner]] * unit[other]).sum(1) > CREASE
    total = np.zeros((len(vert), 3))
    for a in range(3):
        total[:, a] = np.bincount(corner[near], n[other[near], a], len(vert))
    total /= np.maximum(np.linalg.norm(total, axis=1), 1e-12)[:, None]
    key = np.column_stack([vert, np.round(total * 200).astype(int)])
    uniq, idx = np.unique(key, axis=0, return_inverse=True)
    return v[uniq[:, 0]], uniq[:, 1:] / 200., idx.reshape(-1)
