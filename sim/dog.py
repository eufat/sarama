# SPDX-License-Identifier: GPL-3.0-only
"""Preliminary rigid model, metres and kg. Only the feet contact the ground."""
import ctypes as ct
from pathlib import Path
import numpy as np
import mujoco as mj

gait = ct.CDLL('./build/gait.so').targets
vec = np.ctypeslib.ndpointer(np.float32, flags='C_CONTIGUOUS')
gait.argtypes = [ct.c_int, vec, vec, ct.c_char]
gait.restype = None
legs = []
for name, f, s in [('FL',1,1),('FR',1,-1),('RL',-1,1),('RR',-1,-1)]:
    legs.append(f"""
    <body pos="{f*.166} {s*.058} 0">
      <joint name="{name}A" axis="{s} 0 0" range="-.23 .13"/>
      <geom type="box" size=".019 .023 .03" pos="0 {s*.016} -.01" mass=".080"/>
      <body pos="0 {s*.037} 0">
        <joint name="{name}H" axis="0 1 0" range=".1 .81"/>
        <geom type="capsule" fromto="0 0 0 0 .0 -.124" size=".009" mass=".030"/>
        <geom type="box" pos="0 {s*.024} -.134" size=".010 .020 .020" mass=".055"/>
        <body pos="0 {s*.0474} -.124">
          <joint name="{name}K" axis="0 -1 0" range=".34 1.55"/>
          <geom type="capsule" fromto="0 0 0 0 0 -.130" size=".009" mass=".020"/>
          <geom type="sphere" pos="0 {s*.0025} -.130" size=".013" mass=".003" contype="1"/>
        </body>
      </body>
    </body>""")
xml = f"""<mujoco model="sarama">
<compiler angle="radian"/>
<option timestep=".002" integrator="implicitfast"/>
<default><joint damping=".012" armature=".0002"/><geom contype="0" conaffinity="0" friction=".8 .005 .0001"/></default>
<worldbody>
  <geom type="plane" size="2 2 .01" conaffinity="1"/>
  <body pos="0 0 .243">
    <freejoint/>
    <!-- Four roll servos plus deck, battery, electronics and harness estimate -->
    <geom type="box" size=".116 .076 .032" mass=".92" pos="0 0 .018"/>
    {''.join(legs)}
  </body>
</worldbody>
</mujoco>"""
Path('build/sarama.xml').write_text(xml)
m = mj.MjModel.from_xml_string(xml)
print('Estimated total kg', m.body_mass.sum())
for mode in 'swblrjkqe':
    d = mj.MjData(m)
    q = np.zeros(12, np.float32)
    obs = np.zeros(5, np.float32)
    gait(0, obs, q, b's')
    d.qpos[7:] = q
    mj.mj_forward(m,d)
    peak = 0
    for i in range(150):
        R = d.xmat[1]
        obs[:] = [np.arctan2(R[7],R[8]), -np.arcsin(R[6]), *d.qvel[3:6]]
        if max(abs(obs[:2])) > .50 or d.qpos[2] < .12:
            raise RuntimeError((mode, i, 'tilt or collapse'))
        target = np.empty_like(q)
        gait(i, obs, target, mode.encode())
        q += np.clip(target-q, -.09, .09)
        for _ in range(10):
            v = d.qvel[6:]
            # Nominal 6 V, 11 kgf cm and 0.14 s/60 degrees. Assumed PD gains.
            tau = np.clip(18*(q-d.qpos[7:])-.24*v, 1.079*(-1-v/7.48), 1.079*(1-v/7.48))
            d.qfrc_applied[6:] = np.clip(tau, -1.079, 1.079)
            peak = max(peak, abs(d.qfrc_applied[6:]).max())
            mj.mj_step(m,d)
    print(mode, 'xy mm', np.round(d.qpos[:2]*1000,1), 'yaw deg', round(np.degrees(np.arctan2(R[3],R[0])),1), 'peak Nm', round(peak,3))
