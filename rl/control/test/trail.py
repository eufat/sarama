# SPDX-License-Identifier: GPL-3.0-only
"""Compares the way the app draws (core/trail.h, joint angles alone) with the way the simulated body really went."""
import numpy as np
import drive as D

for name, w in dict(walk=[.6, 0, 0, 0, 1], trot=[1, 0, 0, 0, 1], back=[-1, 0, 0, 0, 1], left=[0, 1, 0, 0, 1], turn=[0, 0, 1, 0, 1], curve=[.6, 0, 1, 0, 1]).items():
    p = D.Pack(n=12)
    p.run(1, [0, 0, 0, 0, 1]), p.run(6, w)
    a, X, Y, yaw = p.col(4), p.col(0), p.col(1), p.col(2)
    rows = []
    for i in range(p.n):
        q = np.ascontiguousarray(a[:, i], np.float32)
        out = np.zeros((len(q), 4), np.float32)
        p.lib.follow(q.ctypes.data_as(D.F), len(q), D.ctypes.c_float(0), D.ctypes.c_float(0), out.ctypes.data_as(D.F))
        c, s = np.cos(p.env.yaw0[i]), np.sin(p.env.yaw0[i])
        dx, dy = X[-1, i] - X[0, i], Y[-1, i] - Y[0, i]
        rows.append([c * dx + s * dy, -s * dx + c * dy, yaw[-1, i] - yaw[0, i], p.col(7)[-1, i], *out[-1]])
    r = np.median(rows, 0) * np.tile([100, 100, 57.3, 1000], 2)
    print(f"{name:6s} body went {r[0]:6.1f} cm ahead {r[1]:6.1f} cm left, turned {r[2]:5.0f} deg, {r[3]:4.0f} mm high   the app draws {r[4]:6.1f} {r[5]:6.1f} {r[6]:5.0f} {r[7]:4.0f}")
p = D.Pack(n=12)
p.run(.6, [0, 0, 0, 0, 1]), p.run(6, [0, 0, 0, 0, 1], 2)
q = np.ascontiguousarray(p.col(4)[:, 0], np.float32)
out = np.zeros((len(q), 4), np.float32)
p.lib.follow(q.ctypes.data_as(D.F), len(q), D.ctypes.c_float(0), D.ctypes.c_float(0), out.ctypes.data_as(D.F))
print(f"lying  body {1000 * np.median(p.z):.0f} mm high   the app draws {1000 * out[-1, 3]:.0f}")
