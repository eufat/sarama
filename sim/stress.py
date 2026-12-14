# SPDX-License-Identifier: GPL-3.0-only
"""Sensitivity to higher mass, weaker servos and 20 ms of command delay."""

import dog, numpy as np, json
from pathlib import Path

root = Path(__file__).resolve().parent
W = np.load(root / "policy.npy")
results = {}
for mode in ["walk", "hop"]:
    for mass in [0.50, 0.56, 0.62]:
        for delay in (0, 1):
            r = dog.rollout(
                W,
                extra=mass - 0.4996,
                lag=delay,
                weak=0.8,
                seconds=8.0 if mode == "walk" else 3.0,
                mode=mode,
            )
            results[f"{mode}_{mass}kg_delay{delay*20}ms"] = r
(root / "stress.json").write_text(json.dumps(results, indent=1))
print(results)
