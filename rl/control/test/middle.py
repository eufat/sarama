# SPDX-License-Identifier: GPL-3.0-only
"""Switching on with the button held: every servo goes to its middle, one after the other. About 12 s.

    rl/.venv/bin/python rl/control/test/middle.py
"""
import multiprocessing as mp
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "practice"))
import robot  # noqa: E402


def start(checked, held, out):
    """A robot switched on with its button held or not. Notes how many servos get which pulse, and when."""
    lib = robot.build()
    lib.plug(1, int(held))
    with tempfile.TemporaryDirectory() as d:
        bot = robot.Robot(Path(d) / "memory", new=not checked, stand=True)
        seen = []

        def each(t):
            if t > 1:
                lib.plug(1, int(4.8 < t < 5))   # let go, and pressed once more later
            live = bot.us > 500
            seen.append((t, int(live.sum()), bot.us[live].min() if live.any() else 0, bot.us[live].max() if live.any() else 0, bot.about()["power"]))
        bot.run(7.2, each)
        out.put(np.array(seen, float))


if __name__ == "__main__":
    robot.build()
    ctx, res = mp.get_context("spawn"), {}
    jobs = {}
    for name, a in dict(new=(False, True), plain=(False, False), checked=(True, True)).items():
        q = ctx.Queue()
        p = ctx.Process(target=start, args=(*a, q))
        p.start()
        jobs[name] = (p, q)
    for name, (p, q) in jobs.items():
        res[name] = q.get(timeout=60)
        p.terminate()
    n = res["new"]
    up = n[(n[:, 0] < 4.6)]
    steps = np.diff(up[:, 1])
    full = up[up[:, 1] == 12]
    ok = {
        "button held at the start: twelve servos stand in the middle": len(full) and full[-1, 0] > 4.4 and abs(full[:, 2:4] - 1500).max() < 1,
        "one after the other, a quarter second apart": steps.min() >= 0 and steps.max() == 1 and np.diff(up[1:][steps == 1, 0]).min() > .2,
        "another press lets go and takes the power away": n[-1, 1] == 0 and n[-1, 4] == 0,
        "without the button nothing moves": res["plain"][:, 1].max() == 0 and res["plain"][res["plain"][:, 0] < 4.5, 4].max() == 0,
        "with legs already checked nothing jumps": res["checked"][res["checked"][:, 0] < 4.5, 1].max() == 0,
    }
    if "-v" in sys.argv:
        print(n[np.r_[True, np.any(np.diff(n[:, [1, 4]], axis=0), axis=1)]].round(2))
    for k, v in ok.items():
        print("ok  " if v else "FAIL", k)
    sys.exit(not all(ok.values()))
