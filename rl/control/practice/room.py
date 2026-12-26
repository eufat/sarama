# SPDX-License-Identifier: GPL-3.0-only
"""What the camera of the practice robot sees: a plain room with a few things in it, drawn by MuJoCo."""
import threading
import time

import mujoco as mj
import numpy as np

W, H, WIDE = 640, 480, 50   # WIDE: degrees from the top to the bottom of the picture
LENS = np.array([.0985, 0, .0296])   # m from the middle of the hips, as in the release's drawings


def room():
    s = mj.MjSpec()
    s.visual.headlight.ambient[:], s.visual.headlight.diffuse[:] = .42, .25
    s.visual.map.znear = .02
    for name, a, b in (("floor", [.70, .56, .42], [.64, .50, .37]), ("wall", [.90, .89, .86], [.90, .89, .86])):
        s.add_texture(name=name, type=mj.mjtTexture.mjTEXTURE_2D, builtin=mj.mjtBuiltin.mjBUILTIN_CHECKER, width=128, height=128, rgb1=a, rgb2=b)
        m = s.add_material(name=name, texrepeat=[3, 3] if name == "floor" else [1, 1], texuniform=True)
        m.textures[mj.mjtTextureRole.mjTEXROLE_RGB] = name
    w = s.worldbody
    w.add_geom(type=mj.mjtGeom.mjGEOM_PLANE, size=[3, 3, .1], material="floor")
    for at, size in (([3, 0, .75], [.02, 3, .75]), ([-3, 0, .75], [.02, 3, .75]), ([0, 3, .75], [3, .02, .75]), ([0, -3, .75], [3, .02, .75])):
        w.add_geom(type=mj.mjtGeom.mjGEOM_BOX, pos=at, size=size, material="wall")
    box = lambda at, size, c: w.add_geom(type=mj.mjtGeom.mjGEOM_BOX, pos=at, size=size, rgba=[*c, 1])
    for x in (-.35, .35):   # a chair
        for y in (-.2, .2):
            box([2.2 + x / 2, .9 + y, .22], [.02, .02, .22], (.45, .30, .18))
    box([2.2, .9, .45], [.21, .24, .015], (.80, .32, .22)), box([2.40, .9, .70], [.015, .24, .23], (.80, .32, .22))
    box([1.9, -1.1, .16], [.2, .3, .16], (.24, .42, .62)), box([2.94, 1.9, .5], [.03, .45, .5], (.55, .42, .30))
    w.add_geom(type=mj.mjtGeom.mjGEOM_SPHERE, pos=[1.25, -.42, .06], size=[.06, 0, 0], rgba=[.93, .75, .12, 1])
    w.add_geom(type=mj.mjtGeom.mjGEOM_CYLINDER, pos=[1.7, .28, .05], size=[.045, .05, 0], rgba=[.20, .55, .42, 1])
    w.add_light(pos=[0, 0, 2.6], dir=[.1, .1, -1], diffuse=[.55, .54, .5]), w.add_light(pos=[-2, 1, 2.4], dir=[.6, -.2, -.7], diffuse=[.25, .25, .27])
    b = w.add_body(name="eye", mocap=True)
    b.add_camera(name="eye", fovy=WIDE)
    p = w.add_body(name="wall", mocap=True, pos=[0, 0, -3])   # the wall somebody puts in its way
    p.add_geom(type=mj.mjtGeom.mjGEOM_BOX, size=[.01, .2, .15], rgba=[.86, .86, .84, 1])
    return s.compile()


def film(robot, fps=15):
    """Shows the robot's camera what it would see, until the program ends."""
    def work():
        m = room()
        d, r = mj.MjData(m), mj.Renderer(m, H, W)
        look = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float)   # a camera looks along its own -z, with y up
        while True:
            t = time.perf_counter()
            q = robot.env.qpos[0, :7].copy()
            turn = np.zeros(9)
            mj.mju_quat2Mat(turn, q[3:7])
            turn = turn.reshape(3, 3)
            d.mocap_pos[0] = q[:3] + turn @ LENS
            mj.mju_mat2Quat(d.mocap_quat[0], (turn @ look).ravel())
            if robot.wall is not None:
                at, way = robot.wall
                d.mocap_pos[1], d.mocap_quat[1] = [*(at + .01 * way), .15], [np.cos(np.arctan2(way[1], way[0]) / 2), 0, 0, np.sin(np.arctan2(way[1], way[0]) / 2)]
            else:
                d.mocap_pos[1] = [0, 0, -3]
            mj.mj_forward(m, d)
            r.update_scene(d, "eye")
            robot.show(r.render())
            time.sleep(max(0, t + 1 / fps - time.perf_counter()))
    threading.Thread(target=work, daemon=True).start()
