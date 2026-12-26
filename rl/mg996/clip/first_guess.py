# SPDX-License-Identifier: GPL-3.0-only
"""Weights of the clip-on robot before its parts were drawn, so that training could start. weigh.py replaces them."""
import json, sys
from pathlib import Path
import numpy as np

SERVO = (0.0100, 0.0183, 0.0203)
def box(m, at, half): h = np.array(half) * 2; return m / 1000, np.array(at, float), np.diag((h @ h - h * h) * m / 12000)
def link(parts):
    m = sum(p[0] for p in parts); c = sum(p[0] * p[1] for p in parts) / m; I = np.zeros((3, 3))
    for w, at, i in parts: d = at - c; I += i + w * (d @ d * np.eye(3) - np.outer(d, d))
    return dict(mass=m, at=c.tolist(), inertia=[I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]])
L = {"base": link([box(105, (0, 0, .006), (.064, .044, .030)), box(35, (0, 0, .048), (.065, .045, .008)), box(180, (0, 0, -.0041), (.053, .017, .012)), box(75, (0, 0, .0174), (.028, .0205, .0085)),
    box(60, (0, 0, .040), (.038, .030, .006)), box(90, (0, 0, .020), (.050, .035, .012)), box(17, (0, 0, .008), (.055, .045, .012)), box(26, (.083, 0, .0115), (.017, .0165, .031)), box(21, (-.083, 0, .0115), (.017, .0165, .031)), box(20, (.084, 0, .0115), (.004, .013, .025))]
    + [box(58, (f * .0590, s * .030, .010), (.0215, .0100, .0268)) for f in (1, -1) for s in (1, -1)])}
for leg, f, s in (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)):
    L[leg + "roll"] = link([box(55, (0, s * .0107, .010), SERVO), box(26, (-f * .010, s * .010, .010), (.017, .013, .030)), box(3, (0, s * .0225, .010), (.014, .003, .026)), box(3, (-f * .022, s * .006, 0), (.004, .014, .010))])
    L[leg + "thigh"] = link([box(55, (0, -s * .0058, -.0644), SERVO), box(23, (0, s * .0015, -.036), (.017, .004, .054)), box(7, (0, s * .0105, -.007), (.017, .004, .026)), box(3, (0, s * .007, -.0644), (.014, .003, .026)), box(3, (0, 0, -.007), (.010, .004, .014))])
    L[leg + "shin"] = link([box(17, (0, 0, -.034), (.010, .004, .046)), box(3, (0, 0, -.007), (.010, .004, .014)), box(2, (0, 0, -.078), (.010, .005, .010))])
Path(sys.argv[1]).write_text(json.dumps(dict(source="first guess", links=L), indent=1))
print({k: round(v["mass"], 4) for k, v in L.items()}, "whole robot", round(sum(v["mass"] for v in L.values()), 3), "kg; base centre", np.round(L["base"]["at"], 4))
