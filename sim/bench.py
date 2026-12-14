# SPDX-License-Identifier: GPL-3.0-only
"""Feed simulated forward distance + noise, tilt and yaw into the real C++ learner.
This checks software only. No I2C, wall reflectance, persistence or hardware is tested.
"""

from dog import *
import tempfile, subprocess, csv

with tempfile.TemporaryDirectory() as d:
    p = Path(d) / "ucb"
    src = """#include "learner.h"
#include <cstdio>
int main(){Learner b;for(int n=0;n<24;n++){
  int i=b.next();printf("%d\\n",i);fflush(stdout);
  float d,t,y;if(scanf("%f%f%f",&d,&t,&y)!=3)return 1;
  float r=Learner::reward(d,t,y);
  if(fabsf(y)<=.39f&&fabsf(d)<=500) b.update(i,r);
  printf("%f %d\\n",r,b.best());fflush(stdout);
}}"""
    subprocess.run(
        [
            "g++",
            "-std=c++11",
            "-I",
            str(ROOT.parent / "firmware/sarama"),
            "-x",
            "c++",
            "-",
            "-o",
            str(p),
        ],
        input=src.encode(),
        check=True,
    )
    W = np.load(ROOT / "policy.npy")
    rng = np.random.default_rng(447)
    with open(ROOT.parent / "reports" / "learner-bench.csv", "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(
            [
                "world",
                "step",
                "policy",
                "range_delta_mm",
                "tilt_rad",
                "yaw_rad",
                "reward",
                "accepted",
                "best",
            ]
        )
        for seed in [22, 38, 64]:
            child = subprocess.Popen([p], stdin=-1, stdout=-1, text=True)
            for n in range(24):
                arm = int(child.stdout.readline())
                traj = []
                r = rollout(W, seed, arm=arm, trace=traj)
                q = np.array(traj)[:, 4:8]
                tilt = np.arccos((1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2)).clip(-1, 1)).mean()
                yaw = radians(r["yaw_deg"])
                delta = 900 - (900 - 1000 * r["x_m"]) / cos(yaw) + rng.normal(0, 6)
                child.stdin.write(f"{delta} {tilt} {yaw}\n")
                child.stdin.flush()
                score, best = child.stdout.readline().split()
                wr.writerow(
                    [
                        seed,
                        n,
                        arm,
                        round(delta, 1),
                        round(tilt, 4),
                        round(yaw, 4),
                        score,
                        int(abs(yaw) <= 0.39 and abs(delta) <= 500),
                        best,
                    ]
                )
            assert child.wait() == 0
            print("Simulated world", seed, "selected", best)
