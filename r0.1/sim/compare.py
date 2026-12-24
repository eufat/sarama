# SPDX-License-Identifier: GPL-3.0-only
"""Paired three-second simulations. Run from project root."""

import dog, numpy as np, csv, multiprocessing as mp
from scipy.spatial.transform import Rotation

W = np.load(dog.ROOT / "policy.npy")


def sample(a):
    mode, seed, stress = a
    rows = []
    r = dog.rollout(
        W, seed, mode=mode, trace=rows, weak=0.8 if stress else 1, lag=stress, extra=0.04 * stress
    )
    data = np.array(rows)
    tilt = np.abs(
        Rotation.from_quat(data[:, [5, 6, 7, 4]]).as_euler("xyz", degrees=True)[:, :2]
    ).max()
    return [
        mode,
        seed,
        stress,
        r["x_m"] * 1000,
        r["y_m"] * 1000,
        r["yaw_deg"],
        tilt,
        int(r["fall"]),
        r["peak_Nm"],
    ]


if __name__ == "__main__":
    with mp.Pool(6) as p, open(dog.ROOT.parent / "reports" / "trials.csv", "w") as out:
        wr = csv.writer(out)
        wr.writerow("mode seed stress x_mm y_mm yaw_deg peak_tilt_deg fall peak_Nm".split())
        for stress in [0, 1]:
            for m in ["walk", "fast", "weave", "orbit"]:
                res = p.map(
                    sample,
                    [
                        (m, k, stress)
                        for k in [-1]
                        + list(range(7000000, 7000040))
                        + list(range(8900000, 8900040))
                    ],
                )
                wr.writerows(res)
                d = np.array([r[3:] for r in res])
                d[1:, 1:3] = abs(d[1:, 1:3])
                print(
                    m,
                    stress,
                    "nominal",
                    d[0].round(2),
                    "mean abs Y/yaw",
                    d[1:].mean(0).round(3),
                    "max tilt",
                    round(d[1:, 3].max(), 2),
                    "falls",
                    d[1:, 4].sum(),
                    flush=True,
                )
