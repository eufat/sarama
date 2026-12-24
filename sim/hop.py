# SPDX-License-Identifier: GPL-3.0-only
from dog import *
import json, csv

seedlist = [-1, *range(7000000, 7000040)]
rows = [rollout(None, s, mode="hop") for s in seedlist]
with open(ROOT / "hop.csv", "w", newline="") as f:
    wr = csv.DictWriter(f, ["seed", *rows[0]])
    wr.writeheader()
    for s, r in zip(seedlist, rows):
        wr.writerow(dict(seed=s, **r))
print(
    rows[0], np.median([r["clear_mm"] for r in rows[1:]]), sum(r["clear_mm"] > 0 for r in rows[1:])
)
path = ROOT / "results.json"
if path.exists():
    res = json.loads(path.read_text())
    res["hop"] = rows[0]
    path.write_text(json.dumps(res, indent=2))
