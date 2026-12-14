# SPDX-License-Identifier: GPL-3.0-only
"""Host parity for six walking policies, all poses and the experimental hop."""

from dog import *
import tempfile, subprocess

with tempfile.TemporaryDirectory() as d:
    p = Path(d) / "check"
    src = """#include "gait.h"
#include "learner.h"
#include <cstdio>
#include <cassert>
int main(){float a[5],q[12];int n=0;
 Learner b;
 for(int i=0;i<120;i++){int k=b.next();if(i<6)assert(k==i);b.update(k,Learner::reward(k==3?300:100,.02,.04));}
 assert(b.best()==3);
 while(fread(a,sizeof(float),5,stdin)==5){
 int j=n/150;gait(n++%150,a,q,"wwwwwwblrqejkhsfvp"[j],j<6?j:0,a[2]*.1f);fwrite(q,sizeof(float),12,stdout);}
}"""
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
    modes = ["walk"] * 6 + [
        "reverse",
        "left",
        "right",
        "leanL",
        "leanR",
        "sideL",
        "sideR",
        "hop",
        "stand",
        "fast",
        "weave",
        "orbit",
    ]
    obs = np.random.default_rng(7).uniform(-1, 1, (150 * len(modes), 5)).astype("f")
    q = np.frombuffer(subprocess.check_output([p], input=obs.tobytes()), "f").reshape(-1, 12)
    W = np.load(ROOT / "policy.npy")
    ref = np.array(
        [
            command(i % 150 * 0.02, x, W, modes[i // 150], i // 150 if i < 900 else 0, x[2] * 0.1)
            for i, x in enumerate(obs)
        ]
    )
    diff = abs(ref - q).max()
    print(len(obs), "target vectors, max absolute error (rad)", diff)
    assert diff < 3e-6
    print("UCB synthetic preference test passed")
