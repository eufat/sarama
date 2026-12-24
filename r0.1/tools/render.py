# SPDX-License-Identifier: GPL-3.0-only
"""Shaded orthographic views of the released meshes, inked for print."""

import ctypes, os, subprocess
from pathlib import Path
import numpy as np, trimesh as tr

os.chdir(Path(__file__).resolve().parents[1])
Path("build").mkdir(exist_ok=True)
libpath = "build/raster.so"
subprocess.run(["g++", "-fPIC", "-O3", "-shared", "tools/raster.cpp", "-o", libpath], check=True)
lib = ctypes.CDLL(libpath)
G = tr.load_scene("models/sarama.glb").geometry
# Fitted parts recede. The part being added keeps its colour.
GHOST = "#DDE2E5"
SUPER = 2


def unit(x):
    return x / np.linalg.norm(x)


def basis(eye):
    E = unit(np.array(eye, float))
    R = unit(np.cross([0, 0, 1] if abs(E[2]) < 0.999 else [0, 1, 0], E))
    return np.array([R, np.cross(R, E), E]).T


def group(keys, ofs=(0, 0, 0), col=None):
    if type(keys) == str:
        keys = keys.split()
    return {k: (ofs, col) for k in keys}


def solids(S, P):
    """Vertices, faces, colour and world normals of each named mesh in view axes.

    The first item of each entry is an offset or a 4 × 4 pose.
    """
    for n, (off, col) in S.items():
        m = G[n]
        if col is None:
            col = m.visual.material.baseColorFactor[:3]
        if isinstance(col, str):
            col = bytes.fromhex(col[1:])
        off = np.asarray(off, float)
        v, normals = m.vertices, m.face_normals
        if off.shape == (4, 4):
            v, normals, off = v @ off[:3, :3].T, normals @ off[:3, :3].T, off[:3, 3]
        yield (v + off) @ P, m.faces, list(col), normals


def view(S, w, h, eye, pixels=1, margin=0, fit=None, line=(1.3, 0.75, 0.42), bg=255):
    """Paint w × h points. Returns RGB, IDs and the world to point projection.

    fit is a (minimum, maximum) pair in view axes that fixes the camera between frames.
    """
    pix = pixels * SUPER
    P = basis(eye)
    ww, hh = int(w * pix), int(h * pix)
    items = list(solids(S, P))
    if fit is None:
        full = np.concatenate([v for v, *_ in items])
        fit = full.min(0), full.max(0)
    lo, hi = fit
    pad = 1.5 * line[0] * pix
    scale = min(
        (ww - 2 * margin * pix - pad) / max(hi[0] - lo[0], 1),
        (hh - pad) / max(hi[1] - lo[1], 1),
    )
    offset = np.array([ww / 2, hh / 2, 0]) - scale * (lo + hi) * 0.5
    light = unit(0.8 * P[:, 2] - 0.55 * P[:, 0] + np.array([0, 0, 1.0]))
    ts = []
    for i, (v, f, col, nm) in enumerate(items):
        ghost = min(col) > 200
        lit = np.clip(nm @ light, 0, 1)
        shade = 0.86 + 0.2 * lit if ghost else 0.66 + 0.46 * lit
        # Lift near-black plastics so that their creases stay readable.
        col = [0.82 * c + 40 for c in col] if max(col) < 90 else col
        dark = max(col) < 115
        ts.append(
            np.column_stack(
                [
                    (v * scale + offset)[f].reshape(-1, 9),
                    np.tile(col, (len(f), 1)),
                    shade,
                    nm,
                    np.full(len(f), i + 1),
                    np.full(len(f), 128 if ghost else 0 if dark else 22),
                ]
            )
        )
    tris = np.ascontiguousarray(np.concatenate(ts), dtype=np.float64)
    img = np.full((hh, ww, 3), bg, np.uint8)
    ids = np.zeros((hh, ww), np.int32)
    weight = (ctypes.c_double * 3)(*[x * pix / 2 for x in line])
    lib.paint(
        ww,
        hh,
        len(tris),
        *[ctypes.c_void_p(a.ctypes.data) for a in (tris, img, ids)],
        weight,
        ctypes.c_double(1.1 * scale),
    )
    a, b = hh // SUPER, ww // SUPER
    img = img[: a * SUPER, : b * SUPER].reshape(a, SUPER, b, SUPER, 3).mean((1, 3))

    def project(q):
        return ((np.array(q, float) @ P * scale + offset) / pix)[:2]

    return img.round().astype(np.uint8), ids, project, pix
