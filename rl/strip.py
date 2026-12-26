# SPDX-License-Identifier: GPL-3.0-only
"""Pictures of movements to look at: one row per movement, time running to the right.

    SARAMA_BODY=mg996 rl/.venv/bin/python rl/strip.py out.png wave,sit,lie [--run RUN --which best] [--view side|front|rear|top|three] [--close .7]

Without --run the plan plays alone. The robot is a random one (servos, friction, weight).
"""
import argparse
import json
import struct
import sys
import zlib
from pathlib import Path

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import evaluate as ev  # noqa: E402
from envs import DT, HOME, BatchEnv  # noqa: E402
from robots import MESH, MG996, R  # noqa: E402

TAGS = ["base"] + [l + j for l in ("FL", "FR", "RL", "RR") for j in "AHK"]


def png(path, rgb):
    h, w, _ = rgb.shape
    raw = b"".join(b"\0" + rgb[y].tobytes() for y in range(h))
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    Path(path).write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


class Stage:
    """The robot's real shape (the viewer's mesh), posed joint by joint."""

    def __init__(self, w=300, h=230, robots=1):
        buf = (HERE / "viewer" / MESH).read_bytes()
        n = struct.unpack("<I", buf[:4])[0]
        head = json.loads(buf[4:4 + n])
        tri = np.frombuffer(buf[4 + n:], "<f4").reshape(-1, 3) / 1000
        g = head.get("geom", dict(hip_x=83, hip_y=29, thigh=62, home=np.degrees(0) + np.radians([-5.0112, 29.3603, 57.2436])))
        self.a0, self.h0, self.k0 = g["home"]
        self.P = np.array([[(1 if i < 2 else -1) * g["hip_x"], (1 if i % 2 == 0 else -1) * g["hip_y"], 0] for i in range(4)]) / 1000
        self.K = self.P - np.array([np.sin(self.h0), 0, np.cos(self.h0)]) * g["thigh"] / 1000
        spec = mj.MjSpec()
        spec.visual.global_.offwidth, spec.visual.global_.offheight = max(w, 640), max(h, 480)
        spec.visual.headlight.ambient[:] = .35
        spec.visual.quality.shadowsize, spec.visual.quality.offsamples = 4096, 8
        t = spec.add_texture(name="grid", type=mj.mjtTexture.mjTEXTURE_2D, builtin=mj.mjtBuiltin.mjBUILTIN_CHECKER, width=256, height=256, rgb1=[.86, .87, .88], rgb2=[.80, .81, .83])
        m = spec.add_material(name="floor", texrepeat=[1, 1], texuniform=True)
        m.textures[mj.mjtTextureRole.mjTEXROLE_RGB] = "grid"
        m.texrepeat = [10, 10]
        spec.add_texture(name="sky", type=mj.mjtTexture.mjTEXTURE_SKYBOX, builtin=mj.mjtBuiltin.mjBUILTIN_FLAT, width=64, height=64, rgb1=[.93, .94, .95])
        spec.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_PLANE, size=[0, 0, .1], material="floor")  # endless, fades into the sky
        spec.worldbody.add_light(pos=[.5, -1, 1.5], dir=[-.3, .6, -1], type=mj.mjtLightType.mjLIGHT_DIRECTIONAL)
        spec.visual.rgba.haze[:], spec.visual.map.haze = [.93, .94, .95, 1], .6
        self.bodies = []
        for c, k in enumerate(head["chunks"]):
            v = tri[k["offset"]:k["offset"] + k["count"]]
            keep = np.linalg.norm(np.cross(v[1::3] - v[::3], v[2::3] - v[::3]), axis=1) > 1e-10
            v = v.reshape(-1, 3, 3)[keep].reshape(-1, 3)
            if len(v) < 12:
                continue
            u, f = np.unique(v, axis=0, return_inverse=True)
            if np.linalg.matrix_rank(u - u.mean(0), tol=1e-4) < 3:
                continue
            spec.add_mesh(name=f"m{c}", uservert=u.ravel(), userface=f.reshape(-1).astype(np.int32), inertia=mj.mjtMeshInertia.mjMESH_INERTIA_SHELL)
            b = spec.worldbody.add_body(name=f"b{c}", mocap=True)
            b.add_geom(type=mj.mjtGeom.mjGEOM_MESH, meshname=f"m{c}", rgba=[*k["color"], 1], contype=0, conaffinity=0)
            self.bodies.append((c, k["group"]))
        self.m = spec.compile()
        self.d = mj.MjData(self.m)
        self.w, self.h = w, h
        self.r = mj.Renderer(self.m, h, w)
        self.cam = mj.MjvCamera()

    def draw(self, qpos, look="side", close=1.0, at=None, eye=None):
        """at: the spot on the floor that the camera follows, eye: its direction and tilt in degrees, instead of a view with a name."""
        q = np.asarray(qpos, float)
        base = np.eye(4)
        r = np.zeros(9)
        mj.mju_quat2Mat(r, q[3:7])
        base[:3, :3], base[:3, 3] = r.reshape(3, 3), q[:3]

        def about(axis, t, p):
            c, s = np.cos(t), np.sin(t)
            m = np.eye(4)
            m[:3, :3] = [[1, 0, 0], [0, c, -s], [0, s, c]] if axis == 0 else [[c, 0, s], [0, 1, 0], [-s, 0, c]]
            m[:3, 3] = p - m[:3, :3] @ p
            return m

        T = [base]
        for i in range(4):
            s, (a, h, k) = 1 if i % 2 == 0 else -1, q[7 + 3 * i:10 + 3 * i]
            un, A = about(0, -s * self.a0, self.P[i]), about(0, s * a, self.P[i])
            H = A @ about(1, h - self.h0, self.P[i])
            T += [base @ A @ un, base @ H @ un, base @ H @ about(1, self.k0 - k, self.K[i]) @ un]
        for c, g in self.bodies:
            b = self.m.body(f"b{c}")
            # MuJoCo recentres a mesh: undo that with the geom's own offset, which it keeps.
            i = b.mocapid[0]
            self.d.mocap_pos[i] = T[g][:3, 3]
            quat = np.zeros(4)
            mj.mju_mat2Quat(quat, T[g][:3, :3].ravel())
            self.d.mocap_quat[i] = quat
        at = q[:2] if at is None else at
        self.m.light_pos[0][:2] = at[0] + .5, at[1] - 1
        mj.mj_forward(self.m, self.d)
        az, el = eye or dict(side=(90, -8), front=(180, -8), top=(90, -75), three=(140, -18), rear=(0, -8))[look]
        self.cam.lookat[:] = [at[0], at[1], R.stand_z * .62]
        self.cam.azimuth, self.cam.elevation, self.cam.distance = az, el, 5.2 * R.stand_z * close
        self.r.update_scene(self.d, self.cam)
        return self.r.render().copy()


def play(skill, policy=None, cmd=None, seed=5, randomize=True):
    env = BatchEnv([skill], seed=seed, randomize=randomize, curriculum=False)
    if cmd is not None:
        env.cmd[:] = cmd
        env.reset_cmd = env.cmd.copy() if hasattr(env, "reset_cmd") else None
    out, o = [], env.obs()
    for _ in range(env.episode_steps[0] - 1):
        o, *_ = env.step(policy(o) if policy else np.zeros((1, 12)))
        q = env.qpos[0].copy()
        q[:2] -= env.origin[0, :2]
        out.append(q)
    return np.array(out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("skills")
    ap.add_argument("--run", default="")
    ap.add_argument("--which", default="best")
    ap.add_argument("--view", default="side")
    ap.add_argument("--n", type=int, default=8)
    ap.add_argument("--span", type=float, nargs=2, help="s, from and to")
    ap.add_argument("--seed", type=int, default=5)
    ap.add_argument("--close", type=float, default=1, help="0.6: nearer")
    a = ap.parse_args()
    stage, rows = Stage(), []
    for s in a.skills.split(","):
        p = ev.load(a.run, s, a.which) if a.run else None
        q = play(s, (lambda o: p.policy_only(o)) if p else None, seed=a.seed)
        t0, t1 = a.span or (0, len(q) * DT)
        at = np.linspace(t0 / DT, min(t1 / DT, len(q) - 1), a.n).astype(int)
        rows.append(np.concatenate([stage.draw(q[i], a.view, a.close) for i in at], 1))
    png(a.out, np.concatenate(rows, 0))
    print(a.out, len(rows), "rows")
