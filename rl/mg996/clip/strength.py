# SPDX-License-Identifier: GPL-3.0-only
"""How strong are the printed parts and their joints, and how much do they give? Also for the release's screwed parts, calculated the same way.

    ~/.local/share/sarama-cad/bin/python rl/mg996/clip/strength.py [thigh] [carrier] [shin] [keel] [ears] [clicks] [old] [textbook] [0.5]

Without a name: all parts of the clip-on robot. old: the release's thigh, carrier and shin on its white arm as well. A number: size of the cubes in mm.

Small cubes, linear, solid plastic. A leg part and its aluminium disc are two bodies: faces and screw heads push and do not pull, nothing is tightened,
which is the worst case. The stress is read at the surface, in two ways.
starts: the mean over one printed line. Above the strength a crack can start there; this counts for loads that come back thousands of times.
breaks: the mean over a ball of 1 mm. Plastic at a sharp corner breaks when the stress is high over a certain length, (K / strength)^2 / pi in the
theory of critical distances (Taylor; for printed plastic Ahmed and Susmel). Between layers of printed plastic 0.75 to 2.4 kJ/m2 were measured, which
makes 1.2 to 4 mm. `textbook` compares the reading with a bar and a hole whose answers are known.
The force acts on one foot, the robot stands in its home pose. 62 N up is a landing on the feet from 75 cm, and three times the hardest step of the
fast gait (rl/stress.py), 43 N from any side the overload of the release's reports/strength.md. The gears of the servos give way before that: at about
15 N sideways, 17 N forwards on the foot, if they hold twice the torque that stalls the motor.
Material: printed PETG 46 MPa in the layers, 19 MPa across; PETG-CF 59 and 38 (same report). "poor": 31 and 15, what a laboratory measured on parts of a
simple printer (Amza 2021, PMC7918060). Prusament gives 47 to 50 and 30. Stiffness 1600 MPa (measured: 1500 to 1650). The factor is strength over the
highest stress; right beside a contact only pull counts, because pressure does not crack. Below 1 the part cracks. "Foot gives": how far the foot moves
the way it is pushed because this one part bends; add up the parts of a leg to get how much the whole leg gives (SPRING in rl/stress.py).
"""
import sys
from multiprocessing import Pool

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg
import trimesh as tr
from scipy.spatial import cKDTree

import assemble as A
import body as B

E, NU = 1600.0, .38
PETG, POOR, CF = (46.0, 19.0), (31.0, 15.0), (59.0, 38.0)
LINE = .42  # width of a printed line
BREAK = 1.0  # mm, see above
MATS = {"PETG": PETG, "poor": POOR, "PETG-CF": CF}


def voxels(m, h):
    """Solid cubes of size h whose centre lies inside the closed mesh m."""
    lo = np.floor(m.bounds[0] / h) * h - 1e-4
    n = np.ceil((m.bounds[1] - lo) / h).astype(int) + 1
    hits = [[] for _ in range(n[0] * n[1])]
    for a, b, c in m.triangles:
        d = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if abs(d) < 1e-9:
            continue
        i0, j0 = np.maximum(np.ceil((np.minimum(np.minimum(a, b), c)[:2] - lo[:2]) / h - .5), 0).astype(int)
        i1, j1 = np.floor((np.maximum(np.maximum(a, b), c)[:2] - lo[:2]) / h - .5).astype(int)
        if i1 < i0 or j1 < j0:
            continue
        x, y = np.meshgrid(lo[0] + (np.arange(i0, i1 + 1) + .5) * h + 1.3e-5, lo[1] + (np.arange(j0, j1 + 1) + .5) * h + 0.7e-5, indexing="ij")
        u = ((x - a[0]) * (c[1] - a[1]) - (y - a[1]) * (c[0] - a[0])) / d
        v = ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])) / d
        ok = (u >= 0) & (v >= 0) & (u + v <= 1)
        for i, j in np.argwhere(ok):
            hits[(i0 + i) * n[1] + j0 + j].append(a[2] + u[i, j] * (b[2] - a[2]) + v[i, j] * (c[2] - a[2]))
    out = np.zeros(n, bool)
    z = lo[2] + (np.arange(n[2]) + .5) * h
    for k, q in enumerate(hits):
        if len(q) > 1:
            out[k // n[1], k % n[1]] = np.searchsorted(np.sort(q), z) % 2 == 1
    return out, lo


def brick(h):
    lam, mu = E * NU / (1 + NU) / (1 - 2 * NU), E / 2 / (1 + NU)
    D = np.diag([lam + 2 * mu] * 3 + [mu] * 3)
    D[:3, :3] += lam * (1 - np.eye(3))
    X = np.array([[i, j, k] for i in (0, 1) for j in (0, 1) for k in (0, 1)]) * 2 - 1

    def strain(p):
        g = np.array([[X[a, d] * np.prod([1 + X[a, e] * p[e] for e in range(3) if e != d]) / 8 for a in range(8)] for d in range(3)]) * 2 / h
        M = np.zeros((6, 24))
        for a in range(8):
            x, y, z = g[:, a]
            M[:, 3 * a:3 * a + 3] = [[x, 0, 0], [0, y, 0], [0, 0, z], [y, x, 0], [0, z, y], [z, 0, x]]
        return M

    r = 1 / 3 ** .5
    K = sum(strain((a, b, c)).T @ D @ strain((a, b, c)) for a in (-r, r) for b in (-r, r) for c in (-r, r)) * h ** 3 / 8
    return K, D @ strain((0, 0, 0))


def rows(node, d, n):
    return sp.csr_matrix((d.ravel(), (np.repeat(np.arange(len(node)), 3), (3 * node[:, None] + np.arange(3)).ravel())), shape=(len(node), n))


def coarser(ijk):
    """Trilinear steps from a grid of nodes to one with twice the spacing: (matrix for three directions, coarse nodes)."""
    low, odd = ijk // 2, ijk % 2
    row, col, val = [], [], []
    for c in np.ndindex(2, 2, 2):
        c = np.array(c)
        w = np.prod(np.where(odd == 1, .5, 1.0 - c), 1)
        k = np.where(w > 0)[0]
        row.append(k), col.append(low[k] + c), val.append(w[k])
    nodes, at = np.unique(np.concatenate(col), axis=0, return_inverse=True)
    P = sp.csr_matrix((np.concatenate(val), (np.concatenate(row), at.ravel())), shape=(len(ijk), len(nodes)))
    return sp.kron(P, sp.eye(3), format="csr").astype(np.float32), nodes


def ladder(*bodies, more=0):
    """The coarser and coarser grids for one or more bodies, plus some unknowns that stay as they are."""
    grids, out = [np.round((b.x - b.lo) / b.h).astype(int) for b in bodies], []
    while sum(map(len, grids)) > 2500:
        two = [coarser(g) for g in grids]
        out.append(sp.block_diag([t[0] for t in two] + ([sp.eye(more)] if more else []), format="csr").astype(np.float32))
        grids = [t[1] for t in two]
    return out


def settle(K0, J, one, f, steps, k=4000.0, tol=1e-4):
    """Displacements under the forces f. Each row of J is a contact; where one is true it can only push. Conjugate gradients, with
    coarser grids (steps, from ladder) to spread a load quickly."""
    J = J.tocsr().astype(np.float32)
    Ks, Js = [K0.tocsr().astype(np.float32)], [J]
    for P in steps:
        Ks.append((P.T @ Ks[-1] @ P).tocsr()), Js.append((Js[-1] @ P).tocsr())
    f = f.astype(np.float32)

    def go(on, u, tol):
        A = [(K + k * (G[on].T @ G[on])).tocsr().astype(np.float32) for K, G in zip(Ks, Js)]
        D = [1 / (a.diagonal() + 1e-9) for a in A]
        last = sp.linalg.splu((A[-1].astype(float) + 1e-7 * sp.diags(A[-1].diagonal())).tocsc())
        for i in range(len(steps)):  # the damping of every grid's smoother, from its highest frequency
            v = np.random.default_rng(0).standard_normal(len(D[i])).astype(np.float32)
            for _ in range(12):
                v = D[i] * (A[i] @ v)
                top = np.linalg.norm(v)
                v /= top
            D[i] = D[i] * np.float32(1.5 / (1.1 * top))

        def cycle(r, i=0):
            if i == len(steps):
                return last.solve(r.astype(float)).astype(np.float32)
            x = D[i] * r
            x += D[i] * (r - A[i] @ x)
            x += steps[i] @ cycle(steps[i].T @ (r - A[i] @ x), i + 1)
            x += D[i] * (r - A[i] @ x)
            return x + D[i] * (r - A[i] @ x)
        x, exact = np.zeros(len(f)) if u is None else u.astype(float), A[0].astype(float)
        stop = tol * np.linalg.norm(f)
        for _ in range(12):  # thin arms: start again from the exact remainder when the short numbers run out
            res = (f - exact @ x).astype(np.float32)
            if np.linalg.norm(res) < stop:
                return x.astype(np.float32)
            z = cycle(res)
            d, rz, goal, dx = z, float(res @ z), max(.5 * stop, .02 * np.linalg.norm(res)), np.zeros_like(f)
            for _ in range(120):
                q = A[0] @ d
                a = rz / float(d @ q)
                dx, res = dx + np.float32(a) * d, res - np.float32(a) * q
                if np.linalg.norm(res) < goal:
                    break
                z = cycle(res)
                new = float(res @ z)
                d, rz = z + np.float32(new / rz) * d, new
            x += dx
        res = f - exact @ x
        raise RuntimeError(f"no balance: {np.linalg.norm(res) / np.linalg.norm(f):.1e}")

    on, u = np.ones(J.shape[0], bool), None
    for it in range(25):
        u = go(on, u, 1e-2 if it < 3 else 3e-3)
        new = ~one | (J @ u > 0)  # a direction points into what holds
        same = (new != on).mean()
        on = new
        if same < .004:
            break
    return go(on, u, tol).astype(float), on


class Part:
    def __init__(self, m, h=.5):
        V, self.lo = voxels(m, h)
        self.h = h
        e = np.argwhere(V)
        self.c = self.lo + (e + .5) * h
        n = np.array(V.shape) + 1
        corner = np.array([[i, j, k] for i in (0, 1) for j in (0, 1) for k in (0, 1)])
        ids = np.ravel_multi_index((e[:, None] + corner).transpose(2, 0, 1), n)
        used, ids = np.unique(ids, return_inverse=True)
        self.el = ids.reshape(len(e), 8)
        self.x = self.lo + np.array(np.unravel_index(used, n)).T * h
        K, self.S = brick(h)
        dof = (3 * self.el[:, :, None] + np.arange(3)).reshape(len(e), 24)
        self.dof = dof
        self.K = sp.csr_matrix((np.tile(K.ravel(), len(e)), (np.repeat(dof, 24, 1).ravel(), np.tile(dof, (1, 24)).ravel())), shape=(3 * len(self.x),) * 2)
        s = np.zeros(len(self.x), int)
        np.add.at(s, self.el.ravel(), 1)
        self.skin = s < 8

    def solve(self, f, springs, tol=1e-4):
        """springs: node, direction, only push? Returns displacement and the springs that carry."""
        node, d, one = springs
        return settle(self.K, rows(node, d, self.K.shape[0]), one, f, ladder(self), tol=tol)

    def stress(self, u):
        """At the nodes: the corners of the cubes, averaged where cubes meet, then over one printed line. xx yy zz xy yz zx"""
        lam, mu = E * NU / (1 + NU) / (1 - 2 * NU), E / 2 / (1 + NU)
        X = np.array([[i, j, k] for i in (0, 1) for j in (0, 1) for k in (0, 1)]) * 2 - 1
        U, out, n = u.reshape(-1, 3)[self.el], np.zeros((len(self.x), 6)), np.bincount(self.el.ravel(), minlength=len(self.x))
        for q in range(8):
            g = np.array([[X[a, d] * np.prod([1 + X[a, e] * X[q, e] for e in range(3) if e != d]) / 8 for a in range(8)] for d in range(3)]) * 2 / self.h
            G = np.einsum("da,eai->edi", g, U)
            t = lam * np.trace(G, axis1=1, axis2=2)
            c = [t + 2 * mu * G[:, i, i] for i in range(3)] + [mu * (G[:, i, j] + G[:, j, i]) for i, j in ((0, 1), (1, 2), (2, 0))]
            for i in range(6):
                out[:, i] += np.bincount(self.el[:, q], c[i], len(self.x))
        return out / n[:, None]

    def mean(self, s, r):
        """Over a ball around every node."""
        if r < self.h:
            return s
        t = cKDTree(self.x)
        m = t.sparse_distance_matrix(t, r, output_type="coo_matrix")
        m = sp.coo_matrix((np.ones(len(m.data)), (m.row, m.col)), shape=(len(self.x),) * 2).tocsr() + sp.eye(len(self.x), format="csr")
        m.data[:] = 1
        return (m @ s) / np.asarray(m.sum(1))

    def weakest(self, s, layer, mats, near, away=1.0):
        """Text: breaks and starts for every material, and where. near: nodes in contact; around them only pull counts."""
        by, out = cKDTree(self.x[near]).query(self.x)[0] <= away, []
        for what, rad in (("breaks", BREAK), ("starts", LINE * .72)):
            m = self.mean(s, rad)
            pull = np.linalg.eigvalsh(m[by][:, [[0, 3, 5], [3, 1, 4], [5, 4, 2]]])[:, 2]
            for name, mat in mats.items():
                g = factor(m, layer, mat)
                g[by] = np.minimum(g[by], np.maximum(pull / mat[0], np.maximum(m[by, layer], 0) / mat[1]))
                k = np.argsort(g)[::-1][max(int(.2 / self.h ** 3), 1)]
                out.append((what, name, 1 / g[k], np.round(self.x[k], 0).astype(int).tolist()))
        return "   ".join(f"{w} {' '.join(f'{n} {v:.2f}' for a, n, v, _ in out if a == w)} at {next(q for a, _, _, q in out if a == w)}" for w in ("breaks", "starts"))

    def spread(self, nodes, F, M_about, P):
        """Forces on nodes with the resultant F through point P (statics only)."""
        x = self.x[nodes]
        c = x.mean(0)
        r = x - c
        M = np.cross(P - c, F) + M_about
        I = np.einsum("ij,ij->", r, r) * np.eye(3) - r.T @ r
        return F / len(nodes) + np.cross(np.linalg.solve(I, M), r)


def factor(s, layer, mat):
    """Strength over stress. layer: the axis on which the layers are stacked."""
    a, b = [i for i in range(3) if i != layer]
    sh = {(0, 1): 3, (1, 2): 4, (0, 2): 5}
    vm = np.sqrt(((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) / 2 + 3 * (s[:, 3:] ** 2).sum(1))
    t1, t2 = s[:, sh[tuple(sorted((a, layer)))]], s[:, sh[tuple(sorted((b, layer)))]]
    across = np.sqrt(np.maximum(s[:, layer], 0) ** 2 + 3 * (t1 ** 2 + t2 ** 2))
    return np.maximum(vm / mat[0], across / mat[1])


def bonded(p, w):
    n = np.where(w)[0]
    return np.repeat(n, 3), np.tile(np.eye(3), (len(n), 1)), np.zeros(3 * len(n), bool)


DUMP = None  # a file name: disc_job leaves its stresses there, for pictures
ALU, ARM = 69000.0, 145.0  # the aluminium disc, MPa: yield of a soft alloy (6063-T5), the shops name none


def touch(a, b, w, n, reach):
    """Pairs of nodes, one of body a (only those in w) and its nearest neighbour on the skin of b, that push on each other along n."""
    skin = np.where(b.skin)[0]
    far, k = cKDTree(b.x[skin]).query(a.x[w])
    ok = far < reach
    return w[ok], skin[k[ok]], np.broadcast_to(np.asarray(n, float), (len(w), 3))[ok]


def leg_part(what):
    """The leg part that sits on a joint, in the frame of its servo arm, the nodes where the load comes in, and that frame in the robot."""
    P = A.places()
    M = {"thigh": P["FLHHorn"], "shin": P["FLKHorn"], "carrier": P["FLAHorn"]}[what][1]
    straight = np.linalg.inv(tr.transformations.rotation_matrix(A.A0, [1, 0, 0], [0, B.ROLL, 0])) @ M  # the shoulder part is drawn with its joint at zero
    if what == "carrier":
        m = B.mesh(B.carrier(), .05, .25)
        m.apply_transform(np.linalg.inv(straight))
    else:
        m = B.mesh(B.thigh() if what == "thigh" else B.shin(), .05, .25)
        m.apply_transform(np.linalg.inv(M) @ P["FLThigh" if what == "thigh" else "FLShin"][1])

    def at(x):
        if what == "thigh":  # on the ears of the next servo
            v, w = x[:, 1] - (B.L - B.OFFSET), x[:, 2] - B.T
            return (np.abs(w) < .6) & (np.abs(x[:, 0]) < 11) & (np.abs(v) > 20.9) & (np.abs(v) < 27.6)
        if what == "carrier":
            R = np.c_[x, np.ones(len(x))] @ straight.T
            return (np.abs(R[:, 1] - B.EAR_H) < .8) & (np.abs(R[:, 0] - B.HIP) < 11) & (np.abs(R[:, 2] - B.OFFSET) > 20.9) & (np.abs(R[:, 2] - B.OFFSET) < 27.6)
        return x[:, 1] > B.FOOT
    return m, at, M


def click_job(a):
    """A spring arm bent as far as it goes while it clicks: strain in the plastic, and the force it takes."""
    name, solid, clamp, tooth, way, bend, h = clicks()[a]
    p = Part(B.mesh(solid(), .03, .2), h)
    x = p.x
    hold, at = bonded(p, clamp(x)), np.where(p.skin & tooth(x))[0]
    f = np.zeros(x.size)
    f.reshape(-1, 3)[at] = np.array(way, float) / len(at)  # 1 N
    u, _ = p.solve(f, hold, 1e-3)  # thin arms: a thousandth is close enough
    move = (u.reshape(-1, 3)[at] @ np.array(way, float)).mean()
    s = p.stress(u) / move * bend
    vm = np.sqrt(((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) / 2 + 3 * (s[:, 3:] ** 2).sum(1))
    far = cKDTree(x[np.unique(np.r_[hold[0], at])]).query(x)[0] > .8
    k = np.argsort(vm * far)[::-1][int(.1 / h ** 3)]
    return f"{name:28s} bends {bend:.2f} mm   strain {100 * vm[k] / E:4.2f} %   {bend / move:4.1f} N   at {np.round(x[k], 1).tolist()}"


def clicks():
    return [
        ("fork, each side", B.fork, lambda x: (np.abs(x[:, 1]) < 25) & (x[:, 0] > -8), lambda x: (x[:, 1] > 28.2) & (np.abs(x[:, 0] - 10) < .6), (0, -1, 0), 1.3, .3),
        ("battery door", B.door, lambda x: x[:, 0] < 40, lambda x: x[:, 0] > 54.6, (-1, 0, 0), 1.4, .4),
        ("battery bar, each arm", B.bar, lambda x: (np.abs(x[:, 1]) < 18), lambda x: x[:, 1] > 23.9, (0, -1, 0), .7, .3),
        ("lever cradle", B.cradle, lambda x: x[:, 2] < 27, lambda x: x[:, 2] > 30.25, (0, 0, -1), .7, .3),
    ]


def keel_job(a):
    """Body frame: three shoulder servos held, the foot of the fourth leg loaded."""
    new, load, F = a
    m = B.mesh(B.keel(), .05, .25) if new else tr.load_scene(B.RELEASE / "models/sarama.glb").geometry["Keel"].copy()
    m.merge_vertices(merge_tex=True, merge_norm=True)
    p = Part(m, 1.0)
    x, y, z = p.x.T
    ear = p.skin & (np.abs(np.abs(x) - B.EAR_A) < .9) & (np.abs(np.abs(y) - B.ROLL) < 11) & (np.abs(np.abs(z - B.OFFSET) - 24.2) < 3.4)
    one = (x > 0) & (y > 0)
    hold, at = bonded(p, ear & ~one), np.where(ear & one)[0]
    f = np.zeros(p.x.size)
    foot = (A.places()["FLShin"][1] @ [0, B.FOOT, 5, 1])[:3]
    f.reshape(-1, 3)[at] = p.spread(at, np.array(F, float), np.zeros(3), foot)
    u, on = p.solve(f, hold)
    s = p.stress(u)
    out = p.weakest(s, 2, MATS, np.where(ear)[0], 2.0)
    return f"keel    {'click  ' if new else 'screwed'} {load:22s} {len(p.el):6d} cubes  foot gives {f @ u / np.linalg.norm(F):5.2f} mm   {out}"


def disc_job(a):
    """A leg part on its aluminium disc: two elastic bodies, face on face, and four stiff screws whose heads hold the part down."""
    what, load, F, h = a
    m, at_, M = leg_part(what)
    inv = np.linalg.inv(M)
    disc, leg = Part(B.mesh(B.horn(), .05, .25), h), Part(m, h)
    n0 = len(disc.x)
    n = 3 * (n0 + len(leg.x))
    J, one, near = [], [], []

    def link(i, j, d, push):
        """Nodes i of the leg part against nodes j of the disc (none: the shaft, which does not move)."""
        d = np.broadcast_to(np.asarray(d, float), (len(i), 3))
        J.append(rows(i, d, n) if j is None else rows(i + n0, d, n) - rows(j, d, n)), one.append(np.full(len(i), push))
    x, y, z = disc.x.T
    for d in np.eye(3):
        link(np.where(np.hypot(x, y) < B.DISC["bore"] / 2 + h)[0], None, d, False)
    i, j, _ = touch(leg, disc, np.where(leg.skin & (np.abs(leg.x[:, 2]) < h * .6) & (np.hypot(leg.x[:, 0], leg.x[:, 1]) < 10))[0], (0, 0, -1), 1.05 * h)
    link(i, j, (0, 0, -1), True), near.append(i)
    X = leg.x
    for cu, cv in B.ring():
        head = np.where(leg.skin & (np.hypot(X[:, 0] - cu, X[:, 1] - cv) < 2.75) & (np.abs(X[:, 2] - B.WEB) < h * .6) & (np.hypot(X[:, 0], X[:, 1]) > 4))[0]
        thread = np.where((np.hypot(x - cu, y - cv) < 2.4) & (np.abs(z) < h))[0]
        j = thread[cKDTree(disc.x[thread][:, :2]).query(X[head][:, :2])[1]]
        link(head, j, (0, 0, 1), True), link(head, j, (1, 0, 0), False), link(head, j, (0, 1, 0), False), near.append(head)
    foot = (A.places()["FLShin"][1] @ [0, B.FOOT, 5, 1])[:3]
    at = np.where(leg.skin & at_(X))[0]
    f = np.zeros(n)
    f[3 * n0:].reshape(-1, 3)[at] = leg.spread(at, inv[:3, :3] @ np.array(F, float), np.zeros(3), (inv @ [*foot, 1])[:3])
    u, on = settle(sp.block_diag([disc.K * (ALU / E), leg.K], format="csr"), sp.vstack(J), np.concatenate(one), f, ladder(disc, leg))
    s, k = disc.stress(u[:3 * n0]) * ALU / E, max(int(.5 / h ** 3), 1)
    if DUMP:
        np.savez(DUMP, x=X, u=u[3 * n0:].reshape(-1, 3), s=leg.mean(leg.stress(u[3 * n0:]), .8), skin=leg.skin, M=M)
    d = 1 / np.sort(factor(disc.mean(s, .8), 2, (ARM, ARM)) * (np.hypot(x, y) > 4.8))[::-1][k]
    near = np.unique(np.concatenate(near + [at]))
    return (f"{what:8s}click   {load:22s} {len(leg.el):6d} cubes  foot gives {f @ u / np.linalg.norm(F):5.2f} mm   "
            f"{leg.weakest(leg.stress(u[3 * n0:]), 2, MATS, near)}   disc {d:.2f}")


def old_job(a):
    what, load, F, h = a
    P = A.places()
    M = {"thigh": P["FLHHorn"], "shin": P["FLKHorn"], "carrier": P["FLAHorn"]}[what][1].copy()
    M[:3, 3] = (P["FLThigh"][1] if what == "thigh" else P["FLShin"][1] if what == "shin" else P["FLAHorn"][1] @ tr.transformations.translation_matrix((0, 0, 4)))[:3, 3]
    if what == "carrier":  # in the release the arm of the shoulder points down
        M = M @ tr.transformations.rotation_matrix(np.pi / 2, [0, 0, 1])
    inv = np.linalg.inv(M)
    m = tr.load_scene(B.RELEASE / "models/sarama.glb").geometry[{"thigh": "FLThigh", "shin": "FLShin", "carrier": "FLCarrier"}[what]].copy()
    m.merge_vertices(merge_tex=True, merge_norm=True)
    m.apply_transform(inv)
    p = Part(m, h)
    x, y, z = p.x.T
    hold = bonded(p, (np.abs(x) < 4) & (y > 7) & (y < 19) & (z < .6))  # the strip under the two arm screws, as in the release's report
    if what == "thigh":
        v, w = y - (B.L - B.OFFSET), z - 5
        at = p.skin & (np.abs(w) < .6) & (np.abs(x) < 11) & (np.abs(v) > 20.9) & (np.abs(v) < 27.6)
    elif what == "carrier":  # hip servo's ear plane, in robot axes
        R = np.c_[p.x, np.ones(len(p.x))] @ np.linalg.inv(tr.transformations.rotation_matrix(A.A0, [1, 0, 0], [0, B.ROLL, 0])).dot(M).T
        at = p.skin & (np.abs(R[:, 1] - 49) < .8) & (np.abs(R[:, 0] - B.HIP) < 11) & (np.abs(R[:, 2] - B.OFFSET) > 20.9) & (np.abs(R[:, 2] - B.OFFSET) < 27.6)
    else:
        at = (y > B.FOOT) & p.skin
    at = np.where(at)[0]
    f = np.zeros(p.x.size)
    foot = (P["FLShin"][1] @ [0, B.FOOT, 5, 1])[:3]
    f.reshape(-1, 3)[at] = p.spread(at, inv[:3, :3] @ np.array(F, float), np.zeros(3), (inv @ [*foot, 1])[:3])
    u, on = p.solve(f, hold)
    return f"{what:8s}screwed {load:22s} {len(p.el):6d} cubes  foot gives {f @ u / np.linalg.norm(F):5.2f} mm   {p.weakest(p.stress(u), 2, MATS, np.unique(np.r_[hold[0], at]))}"


def ear_job(h):
    """A servo is torn out of its window: 50 N on one of its two ears (that is 2.4 N m on the servo). The fork above the ear, then the
    lugs that hold the fork."""
    F, out = 50.0, []
    p = Part(B.mesh(B.fork(), .03, .2), h)
    x, y, z = p.x.T
    ribs = np.where(p.skin & (y > 21.8) & (y < 24.7) & (x > -8) & (x < 9) & (z < B.EAR - .15 + h))[0]
    lug = p.skin & (z > 6.5 - h * .6) & (((x > 10.5) & (x < 14)) | ((x > -13.1) & (x < -10.5))) & (y > 18.6)
    n = np.where(lug)[0]
    rest = np.where(p.skin & (y < 0) & (z < 2.9 + h))[0]  # the other half stays where it is
    f = np.zeros(p.x.size)
    f.reshape(-1, 3)[ribs, 2] = F / len(ribs)
    a, b, c = bonded(p, np.isin(np.arange(len(x)), rest))
    u, _ = p.solve(f, (np.r_[n, a], np.r_[np.tile([0, 0, 1.0], (len(n), 1)), b], np.r_[np.ones(len(n), bool), c]))
    s = p.stress(u)
    k = p.weakest(s, 2, MATS, np.r_[n, ribs])
    out.append(f"fork    50 N on one ear    {len(p.el):6d} cubes  bends {u.reshape(-1, 3)[ribs, 2].mean():.2f} mm   {k}")
    wall = B.span(-17, 17, 12, 34, -4, 0)
    for o in B.lugs():
        wall = wall.fuse(o)
    wall = wall.cut(B.window(9, 5)[0], *B.slots()).intersect(B.span(-17, 17, 12, 34, -4, 9))
    p = Part(B.mesh(wall, .03, .2), h)
    x, y, z = p.x.T
    lip = np.where(p.skin & (np.abs(z - 6.6) < h * .6) & (y > 21.4) & (y < 25))[0]
    f = np.zeros(p.x.size)
    f.reshape(-1, 3)[lip, 2] = F / len(lip)
    hold = bonded(p, (np.abs(x) > 16.5) | (y > 33.5))
    u, _ = p.solve(f, hold)
    s = p.stress(u)
    k = p.weakest(s, 2, MATS, np.r_[lip, np.unique(hold[0])])
    out.append(f"lugs    50 N on one ear    {len(p.el):6d} cubes  bend {u.reshape(-1, 3)[lip, 2].mean():.2f} mm   {k}")
    return "\n".join(out)


def textbook(_):
    """A bar and a strip with a hole, whose answers are in every textbook."""
    out = []
    for h in (.5, .4):
        p = Part(tr.creation.box((30, 5, 4), transform=tr.transformations.translation_matrix((15, 0, 0))), h)
        at, f = np.where(p.x[:, 0] > p.x[:, 0].max() - .01)[0], np.zeros(p.x.size)
        f.reshape(-1, 3)[at, 2] = 10 / len(at)
        u, _ = p.solve(f, bonded(p, p.x[:, 0] < p.x[:, 0].min() + .01))
        L, b, t = np.ptp(p.x, 0)
        far = np.abs(p.x[:, 0] - 10) < h * .51
        out.append(f"textbook  bar, {h} mm: bend {u.reshape(-1, 3)[at, 2].mean() / (10 * L ** 3 / 3 / E / (b * t ** 3 / 12) + 12 * L / (b * t) / (E / 2.76)):.2f}, stress {np.abs(p.mean(p.stress(u), .3)[far, 0]).max() / (10 * (L - 10) / (b * t * t / 6)):.2f} of what the book says")
        p = Part(tr.boolean.difference([tr.creation.box((40, 20, 1.6)), tr.creation.cylinder(radius=2, height=4, sections=96)], engine="manifold"), h)
        x, f = p.x, np.zeros((len(p.x), 3))
        for way, e in ((-1, x[:, 0].min()), (1, x[:, 0].max())):
            for q in p.el[np.abs(p.c[:, 0] - e) < h * .6]:
                f[q[np.abs(x[q][:, 0] - e) < .01], 0] += way * h * h / 4
        u, _ = p.solve(f.ravel(), bonded(p, (np.abs(x[:, 0]) < h * .51) & (np.abs(x[:, 1]) > 10 - h * .8)))
        d = 4 / np.ptp(x[:, 1])
        out.append(f"textbook  hole, {h} mm: stress {p.mean(p.stress(u), .3)[np.hypot(x[:, 0], x[:, 1]) < 3.2, 0].max() / ((2 + (1 - d) ** 3) / (1 - d)):.2f} of what the book says")
    return "\n".join(out)


def run(a):
    f, x = a
    return f(x)


if __name__ == "__main__":
    loads = [("62 N up", (0, 0, 62)), ("43 N sideways", (0, 43, 0)), ("43 N inwards", (0, -43, 0)), ("43 N forwards", (43, 0, 0)), ("60 N pull", (0, 0, -60))]
    small = [("62 N up", (0, 0, 62)), ("15 N sideways", (0, 15, 0)), ("17 N forwards", (17, 0, 0))]
    known = ("thigh", "carrier", "shin", "keel", "ears", "clicks", "textbook")
    names = [a for a in sys.argv[1:] if a in known] or known
    h = next((float(a) for a in sys.argv[1:] if a[0].isdigit()), .5)
    todo = [(disc_job, (w, *l, h)) for w in known[:3] if w in names for l in loads]
    todo += [(old_job, (w, *l, h)) for w in known[:3] if w in names and "old" in sys.argv for l in loads[:4]]
    todo += [(keel_job, (n, *l)) for n in ((0, 1) if "old" in sys.argv else (1,)) for l in small if "keel" in names]
    todo += [(f, .4) for f, n in ((ear_job, "ears"), (textbook, "textbook")) if n in names]
    todo += [(click_job, i) for i in range(4) if "clicks" in names]
    with Pool(3) as pool:
        for r in pool.imap(run, todo):
            print(r, flush=True)
