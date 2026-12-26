# SPDX-License-Identifier: GPL-3.0-only
"""Meshes for the page: smooth normals, drawn edges."""
import numpy as np

CREASE = np.cos(np.radians(32))


def shade(mesh):
    """Welded mesh -> vertices with normals that stay sharp at edges, triangles, feature lines."""
    v, inv = np.unique(np.round(mesh.vertices, 3), axis=0, return_inverse=True)
    f = inv.reshape(-1)[mesh.faces]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
    n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    area = np.linalg.norm(n, axis=1)
    f, n, area = f[area > 1e-9], n[area > 1e-9], area[area > 1e-9]
    unit = n / area[:, None]
    # every corner averages the faces around its vertex that lie within the crease angle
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
    key = np.column_stack([vert, np.round(total * 120).astype(int)])
    uniq, idx = np.unique(key, axis=0, return_inverse=True)
    # edges: open ones, and those where the two faces turn more than the crease angle
    e = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), axis=1)
    ef = np.tile(np.arange(len(f)), 3)
    o = np.lexsort((e[:, 1], e[:, 0]))
    e, ef = e[o], ef[o]
    first = np.r_[True, (e[1:] != e[:-1]).any(1)]
    gi = np.flatnonzero(first)
    cnt = np.diff(np.r_[gi, len(e)])
    sharp = np.ones(len(gi), bool)
    two = cnt == 2
    sharp[two] = (unit[ef[gi[two]]] * unit[ef[gi[two] + 1]]).sum(1) < CREASE
    line = e[gi[sharp]]
    any_vertex = np.zeros(len(v), int)
    any_vertex[uniq[:, 0]] = np.arange(len(uniq))
    return v[uniq[:, 0]], uniq[:, 1:], idx.reshape(-1), any_vertex[line].reshape(-1)
