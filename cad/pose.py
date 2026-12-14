# SPDX-License-Identifier: GPL-3.0-only
import numpy as np
from trimesh.transformations import rotation_matrix as rot

legs = ["FL", "FR", "RL", "RR"]
tags = ["base"] + [leg + j for leg in legs for j in "AHK"]
a0, h0, k0 = np.radians([-5.01119756, 29.36034393, 57.24359077])


def transforms(i, q):
    # The GLB already contains the home pose. Undo home roll before rotating each link.
    s = 1 if i % 2 == 0 else -1
    P = [83 if i < 2 else -83, s * 29, 0]
    K = np.array(P) + [-62 * np.sin(h0), 0, -62 * np.cos(h0)]
    a, h, k = q
    A = rot(s * a, [1, 0, 0], P)
    un = rot(-s * a0, [1, 0, 0], P)
    H = A @ rot(h - h0, [0, 1, 0], P)
    return [A @ un, H @ un, H @ rot(k0 - k, [0, 1, 0], K) @ un]
