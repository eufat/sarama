# SPDX-License-Identifier: GPL-3.0-only
"""Quick pictures of the clip-on robot.  python look.py out.png [--hide a,b] [--only a,b] [--view az,el,dist,x,y,z] [--apart 0.0]"""
import argparse, json
from pathlib import Path
import mujoco, numpy as np, trimesh as tr
from PIL import Image

HERE = Path(__file__).resolve().parent
ap = argparse.ArgumentParser()
ap.add_argument("out"); ap.add_argument("--hide", default=""); ap.add_argument("--only", default=""); ap.add_argument("--size", default="1500x1000")
ap.add_argument("--view", action="append", default=[]); ap.add_argument("--cables", action="store_true")
a = ap.parse_args()
W, H = map(int, a.size.split("x"))
G = tr.load_scene(HERE / "sarama-clip.glb").geometry
hide, only = [k for k in a.hide.split(",") if k], [k for k in a.only.split(",") if k]
sp = mujoco.MjSpec()
sp.visual.global_.offwidth, sp.visual.global_.offheight = W, H
sp.visual.quality.shadowsize, sp.visual.quality.offsamples = 4096, 8
sp.visual.headlight.ambient, sp.visual.headlight.diffuse = [0.38] * 3, [0.35] * 3
sp.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, rgb1=[0.86, 0.87, 0.88], rgb2=[0.86, 0.87, 0.88], width=64, height=64)
sp.worldbody.add_light(pos=[250, -300, 600], dir=[-0.4, 0.45, -0.85], diffuse=[0.55] * 3, castshadow=True, type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
sp.stat.extent, sp.stat.center = 250, [0, 0, 0]
sp.visual.map.znear, sp.visual.map.zfar = 0.01, 40
for i, (k, m) in enumerate(G.items()):
    if any(h in k for h in hide) or (only and not any(o in k for o in only)):
        continue
    c = np.asarray(m.visual.material.baseColorFactor[:3]) / 255
    c = np.clip(c * 1.0 + (0.10 if c.max() < 0.2 else 0), 0, 1)  # lift the near-black parts so shapes are visible
    me = sp.add_mesh(name=f"m{i}")
    me.uservert, me.userface = np.asarray(m.vertices, np.float32).ravel(), np.asarray(m.faces, np.int32).ravel()
    me.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
    sp.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"m{i}", rgba=[*c, 1], contype=0, conaffinity=0)
if a.cables:
    paint = dict(A=[0.9, 0.2, 0.2, 1], H=[0.1, 0.6, 0.95, 1], K=[0.2, 0.8, 0.3, 1])
    for k, r in json.loads((HERE / "body/routes.json").read_text()).items():
        for p, q in zip(r["route"], r["route"][1:]):
            if np.linalg.norm(np.subtract(p, q)) > 0.01:
                sp.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=[*p, *q], size=[1.3, 0, 0], rgba=paint[k[2]], contype=0, conaffinity=0)
model = sp.compile(); data = mujoco.MjData(model); mujoco.mj_forward(model, data)
views = a.view or ["35,-22,430,0,0,-15"]
with mujoco.Renderer(model, H, W, max_geom=5000) as r:
    shots = []
    for v in views:
        az, el, d, x, y, z = map(float, v.split(","))
        cam = mujoco.MjvCamera(); cam.azimuth, cam.elevation, cam.distance, cam.lookat = az, el, d, [x, y, z]
        r.update_scene(data, cam); shots.append(r.render())
n = 1 if len(shots) == 1 else 2
rows = [np.hstack(shots[i:i + n] + [np.full_like(shots[0], 219)] * (n - len(shots[i:i + n]))) for i in range(0, len(shots), n)]
Image.fromarray(np.vstack(rows)).save(a.out)
