# SPDX-License-Identifier: GPL-3.0-only
import dog as d, numpy as np, multiprocessing as mp, random
from scipy.spatial.transform import Rotation


def test(arg):
    g, n = arg
    d.FAST = g
    v = []
    for i in range(n):
        trace = []
        o = d.rollout(None, i + 32170, mode="fast", trace=trace)
        a = np.array(trace)
        tilt = np.abs(
            Rotation.from_quat(a[:, [5, 6, 7, 4]]).as_euler("xyz", degrees=True)[:, :2]
        ).max()
        v.append([o["x_m"], abs(o["y_m"]), abs(o["yaw_deg"]), tilt, int(o["fall"])])
    x, y, r, t, fall = np.mean(v, axis=0)
    return (x - 1.6 * y - r * 0.005 - t * 0.006 - fall, g, *np.mean(v, axis=0))


if __name__ == "__main__":
    random.seed(18)
    gs = [
        tuple(
            random.choice(a)
            for a in [
                range(25, 44, 3),
                [8, 11, 13, 16, 18, 23],
                range(14, 25, 2),
                [0.48, 0.5, 0.52, 0.55, 0.58],
                [133, 135, 137, 139, 141],
                [0, 1],
                [0.09, 0.11, 0.125, 0.14],
                [24, 48, 78],
                [0, 1, 2],
            ]
        )
        for i in range(300)
    ]
    with mp.Pool(6) as p:
        for n in [3, 12]:
            res = sorted(p.map(test, [(g, n) for g in gs]), reverse=True)
            for k in res[:6]:
                print(k[1], np.round(k[2:], 4), flush=True)
            gs = [x[1] for x in res[:16]]
