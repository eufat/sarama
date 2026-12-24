# SPDX-License-Identifier: GPL-3.0-only
from dog import *
import csv, json, concurrent.futures


def trial(job):
    mode, seed = job
    result = rollout(np.load(ROOT / "policy.npy"), seed, mode=mode)
    return dict(mode=mode, seed=seed, **result)


if __name__ == "__main__":
    modes = ["walk", "reverse", "left", "right", "leanL", "leanR", "sideL", "sideR", "hop"]
    with concurrent.futures.ProcessPoolExecutor(5) as p:
        allrows = list(
            p.map(trial, [(m, s) for m in modes for s in [-1, *range(7000000, 7000040)]])
        )
    with open(ROOT / "motion.csv", "w", newline="") as f:
        w = csv.DictWriter(f, allrows[0].keys())
        w.writeheader()
        w.writerows(allrows)
    for mode in modes:
        rs = [r for r in allrows if r["mode"] == mode and r["seed"] != -1]
        print(mode, "falls", sum(r["fall"] for r in rs))
        for k in ["x_m", "y_m", "yaw_deg", "roll_deg", "clear_mm", "air_ms"]:
            print(k, np.percentile([r[k] for r in rs], [0, 50, 100]).round(4))
