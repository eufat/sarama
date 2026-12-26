# SPDX-License-Identifier: GPL-3.0-only
"""Exploded 3D viewer of the clip-on MG996R robot: every part, every cable on its measured way, and where to buy it. One HTML file.

    ~/.local/share/sarama-cad/bin/python rl/parts3d/build_mg996c.py        writes viewer/sarama-exploded-mg996c.html

Shapes come from mg996/clip/sarama-clip.glb (assemble.py), cables from mg996/clip/wires.json (wires.py), shops from mg996/clip/shop/parts.json.
Every part moves away in the direction from which it goes in.
"""
import base64
import gzip
import json
import re
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import trimesh as tr

HERE = Path(__file__).resolve().parent
RL = HERE.parent
CLIP = RL / "mg996/clip"
sys.path[:0] = [str(HERE), str(CLIP)]
import assemble as A  # noqa: E402
from shade import shade  # noqa: E402

G = tr.load_scene(CLIP / "sarama-clip.glb").geometry
WIRES = json.loads((CLIP / "wires.json").read_text())
SHOP = {i["id"]: i for g in json.loads((CLIP / "shop/parts.json").read_text())["groups"] for i in g["items"]}
MAIN = json.loads((RL.parents[0] / "electronics/Main.json").read_text())["parts"]
STL = {f.stem[3:]: f.stem[:2] for f in sorted((CLIP / "print").glob("[0-9][0-9]_*.stl"))}
INK, Y, ORANGE, STEEL, CASE = "#39444f", "#ffbf1f", "#ff6a13", "#aeb8c0", "#2b333b"
PR, SJ, EL, PO, MB = "Printed parts", "Servos and joints", "Electronics", "Battery and power", "Small parts on the main board"
KINDS = dict(
    keel=(PR, "Body", "Holds the four shoulder servos, the battery and the main board. The board sits on four hooks, no screws.", INK),
    door=(PR, "Battery door", "Hooks in at the tail and clicks at the nose. Behind it are the battery and its plug.", ORANGE),
    bar=(PR, "Battery bar", "Presses the battery down, tooth by tooth.", ORANGE),
    cradle=(PR, "Holder of the lever connector", "Clicks into the side of the body.", ORANGE),
    hood=(PR, "Hood", "Four hooks click into the body. The battery alarm sits under it.", Y),
    blade=(PR, "Side cover", "Presses onto two pegs.", Y),
    shell=(PR, "End cover", "Snaps into the end of the body.", Y),
    lid=(PR, "Lid", "Clicks onto the end cover. The front one carries camera and sensor, the rear one switch and button.", INK),
    clip=(PR, "Sensor holder", "Clicks the distance sensor onto the front lid.", ORANGE),
    fork=(PR, "Fork", "Slides over the two ears of a servo and clicks. It holds the servo without a screw.", ORANGE),
    carrier=(PR, "Shoulder frame", "Turns with the shoulder servo and carries the hip servo.", INK),
    thigh=(PR, "Thigh", "74 mm from hip to knee. Carries the knee servo.", INK),
    cowl=(PR, "Hip cap", "Presses onto two pegs and covers the screws.", Y),
    shin=(PR, "Shin", "78 mm from knee to foot.", Y),
    sole=(PR, "Soft sole", "Printed in TPU, pulled over the foot.", "#3a3f47"),
    servo=(SJ, "Servo MG996R", "Metal gears, 180 degrees, 55 g.", CASE),
    disc=(SJ, "Aluminium disc, 25 teeth", "Sits on the toothed shaft of the servo. The leg part is screwed to it.", STEEL),
    centre=(SJ, "Middle screw M3 × 8 with washer", "Presses the disc onto the shaft.", "#7b858d"),
    legscrew=(SJ, "Leg screw M3 × 8", "Four of them join a leg part to its disc.", "#7b858d"),
    pcb=(EL, "Main board", "76 × 61 mm, two layers. The only custom board in the robot.", "#17805d"),
    esp=(EL, "ESP32-S3, legs", "Runs the movements 50 times a second. Its camera stays unplugged.", "#2c3a44"),
    head=(EL, "ESP32-S3, head", "Camera and Wi-Fi. Talks to the legs board over two wires.", "#2c3a44"),
    imu=(EL, "Motion sensor GY-521", "Feels tilt and turning.", "#1f62b5"),
    tof=(EL, "Distance sensor GY-530", "Stops the robot in front of a wall. A ready-made board.", "#4b2a73"),
    socket=(EL, "Socket strip, 20 pins", "The ESP32 plugs into two of them.", CASE),
    header=(EL, "Servo pins, 3 × 3", "One block for each leg.", CASE),
    xh=(EL, "White JST socket", "For the camera board and the distance sensor.", "#eeeee8"),
    pins=(EL, "Pins for button and jumper", "The jumper joins the 5 V of the main board to the ESP32. Take it off before you plug in USB.", CASE),
    foam=(EL, "Foam pad", "Presses the camera board into the end cover.", "#8d969d"),
    battery=(PO, "Battery LiFe, 6.6 V, 2100 mAh", "Feeds the servos directly. Never use a 7.4 V LiPo here.", "#c8322b"),
    xt60=(PO, "XT60 plug", "Unplug it here to charge.", "#f2b705"),
    cellplug=(PO, "White plug of the battery", "Lets charger and alarm see both cells.", "#efece2"),
    alarm=(PO, "Battery alarm", "Beeps when a cell falls below 2.8 V.", "#2e6fb7"),
    fuse20=(PO, "Main fuse, 20 A", "Protects the battery and the thick wires.", CASE),
    fuse2=(PO, "Fuse of the boards, 2 A", "Feeds the main board.", CASE),
    fuse7=(PO, "Fuse of a leg, 7.5 A", "One for each leg, behind the side covers.", CASE),
    lever=(PO, "Lever connector, 5 wires", "One for plus, one for minus. No soldering.", "#c9ced3"),
    switch=(PO, "Main switch", "Two poles: one for the servos, one for the boards.", "#1b1d20"),
    button=(PO, "Push button", "Short press: get up or stop.", "#2b9a4b"),
    chip=(MB, "Servo chip PCA9685", "Sends the pulses to all twelve servos.", CASE),
    conv=(MB, "5 V converter AP63205", "Makes 5 V for both ESP32 boards.", CASE),
    coil=(MB, "Coil, 4.7 µH", "Part of the converter.", "#6f7a83"),
    bigcap=(MB, "Capacitor, 470 µF", "One for each leg. Takes the first push when the servos start.", "#c5ccd1"),
    cap=(MB, "Small capacitor", "Filters electrical noise.", "#c79a5b"),
    res=(MB, "Resistor", "", CASE),
    solder=(MB, "Soldered pins", "Undersides of plugs and sockets.", "#c3cad0"),
)
BUY = dict(servo="servo", disc="disc", centre="screws", legscrew="screws", pcb="pcb", esp="esp", head="esp", imu="imu", tof="tof", socket="sockets", header="headers", xh="xh", pins="headers", battery="battery", xt60="xt60",
           cellplug="balance", alarm="alarm", fuse20="fuseholder", fuse2="fuseholder", fuse7="fuseholder", lever="lever", switch="switch", button="button", bigcap="caps", chip="pcb", conv="pcb", coil="pcb", cap="pcb", res="pcb", sole="tpu", foam="tape")
LEGS = dict(FL="Front left", FR="Front right", RL="Rear left", RR="Rear right")
AXES = dict(A="shoulder", H="hip", K="knee")
parts, used, ID = [], set(), {}
hexa = lambda m: "#%02x%02x%02x" % tuple(int(v) for v in m.visual.material.baseColorFactor[:3])


def part(kind, name, off, nodes, tags="", info="", qty=1, key=None, meshes=None, own=False):
    groups = {}
    for n in nodes:
        assert n not in used, n
        used.add(n)
        groups.setdefault(hexa(G[n]) if own else None, []).append(tr.Trimesh(G[n].vertices, G[n].faces, process=False))
    for m in meshes or []:
        groups.setdefault(None, []).append(m)
    groups = [(c, tr.util.concatenate(m)) for c, m in groups.items()]
    parts.append(dict(k=kind, n=name, o=np.asarray(off, float), t=tags, i=info, q=qty, groups=groups, mesh=tr.util.concatenate([m for _, m in groups])))
    ID[key or (nodes[0] if nodes else name)] = len(parts) - 1
    return len(parts) - 1


def printed(kind):
    return f"Print file {STL[kind]}"


W = lambda s: s[0].upper() + s[1:]
for l, where in LEGS.items():
    f, s = (1 if l[0] == "F" else -1), (1 if l[1] == "L" else -1)
    a0 = np.radians(A.B.A0)
    X, u = np.array([f, 0, 0.]), np.array([0, s * np.cos(a0), np.sin(a0)])
    down = np.array([0, s * np.sin(a0), -np.cos(a0)])
    h = down * np.cos(A.H0) - np.array([1., 0, 0]) * np.sin(A.H0)
    k = down * np.cos(A.H0 - A.K0) - np.array([1., 0, 0]) * np.sin(A.H0 - A.K0)
    side, hold = np.array([0, s * 30., 0]), np.array([f * 128., s * 62, 0])
    chain = dict(A=(side + X * 34, side + X * 34 + [0, s * 42, 0], side + X * 62, side + X * 82, hold + X * 58),
                 H=(hold + u * 62, hold + u * 62 + X * 44, hold + u * 92, hold + u * 112, hold + u * 164),
                 K=(hold + u * 190 + h * 16, hold + u * 190 + h * 66, hold + u * 226 + h * 16, hold + u * 244 + h * 16, hold + u * 304 + h * 16))
    for j, (o_servo, o_fork, o_disc, o_mid, o_leg) in chain.items():
        q, tag, joint = l + j, f"{l} {l}{j}", f"{where} {AXES[j]}"
        n = 10 + 3 * list(LEGS).index(l) + "AHK".index(j)
        part("servo", f"{joint} servo", o_servo, [q + "Servo"], tag, f"Plug J{n} on the main board, cable tag {n - 10:X}")
        part("fork", f"{joint} fork", o_fork, [q + "Fork"], tag, printed("fork"))
        part("disc", f"{joint} disc", o_disc, [q + "Horn"], tag)
        used.add(q + "Screw")
        five = sorted(G[q + "Screw"].split(only_watertight=False), key=lambda m: -abs(m.volume))
        c0 = G[q + "Horn"].bounds.mean(0)
        axis = X if j == "A" else u
        five.sort(key=lambda m: np.linalg.norm(np.cross(m.bounds.mean(0) - c0, axis)))
        near = [m for m in five if np.linalg.norm(np.cross(m.bounds.mean(0) - c0, axis)) < 3]
        far = [m for m in five if m not in near]
        assert len(far) == 4, (q, len(near), len(far))
        part("centre", f"{joint} middle screw", o_mid, [], tag, "Goes in before the leg part", key=q + "mid", meshes=near)
        for i, m in enumerate(far):
            part("legscrew", f"{joint} leg screw", o_leg, [], tag, "Tighten by hand until it stops, then a small bit more", key=f"{q}s{i}", meshes=[m])
    letters = "FL+RR" if l in ("FL", "RR") else "FR+RL"
    part("carrier", f"{where} shoulder frame", hold, [l + "Carrier"], l, printed([k for k in STL if "carrier" in k and l in k.upper()][0]) + f", marked {letters}")
    part("thigh", f"{where} thigh", hold + u * 138, [l + "Thigh"], l, printed([k for k in STL if "thigh" in k and k.lower().endswith(("_l", "left") if s > 0 else ("_r", "right"))][0]))
    part("cowl", f"{where} hip cap", hold + u * 196, [l + "Cowl"], l, printed([k for k in STL if "cowl" in k or "cap" in k][0]))
    part("shin", f"{where} shin", hold + u * 276 + h * 16, [l + "Shin"], l, printed([k for k in STL if "shin" in k][0]))
    part("sole", f"{where} soft sole", hold + u * 276 + h * 16 + k * 26, [l + "Sole"], l, printed([k for k in STL if "sole" in k][0]))
    part("fuse7", f"{where} leg fuse, 7.5 A", (0, s * 62, 30), ["Fuse_" + l], f"power {l}", "Behind the side cover")

part("keel", "Body", (0, 0, 0), ["Keel"], "body power", printed("keel"))
part("door", "Battery door", (0, 0, -130), ["Door"], "body power", printed("door"))
part("battery", "Battery LiFe, 6.6 V", (0, 0, -78), ["Battery"], "power", "101 × 30 × 20 mm, 109 g")
part("hood", "Hood", (0, 0, 300), ["Hood"], "body", printed("hood"))
for n, x in (("Bar0", 1), ("Bar1", -1)):
    part("bar", f"{'Front' if x > 0 else 'Rear'} battery bar", (x * 6, 0, 62), [n], "power", printed("bar"))
part("fuse20", "Main fuse, 20 A", (0, 6, 92), ["Fuse_main"], "power")
part("fuse2", "Fuse of the boards, 2 A", (0, -6, 92), ["Fuse_board"], "power")
part("xt60", "XT60 plug", (-22, 0, 62), ["XT60"], "power", "Above the rear end of the battery")
part("cellplug", "White plug of the battery", (-40, 0, 62), ["XH_plug"], "power")
part("alarm", "Battery alarm", (-6, 0, 262), ["Alarm", "Alarm_display"], "power", "Taped under the hood. Its display faces up, the slots of the hood let the sound out", own=True)
for n, y, w in (("plus", 1, "Left"), ("minus", -1, "Right")):
    part("lever", f"Lever connector for {n}", (0, y * 40, 0), [f"Lever_{n}", f"Lever_{n}_levers"], "power", f"{w} side", own=True)
    part("cradle", f"{w} connector holder", (0, y * 74, 0), [w + "Cradle"], "body power", printed("cradle"))
    part("blade", f"{w} side cover", (0, y * 118, 0), [w + "Blade"], "body", printed([k for k in STL if "blade" in k or "side" in k][0]))
part("shell", "Front end cover", (104, 0, 0), ["FrontShell"], "body nose", printed([k for k in STL if "front" in k and "shell" in k][0]))
part("shell", "Rear end cover", (-104, 0, 0), ["RearShell"], "body power", printed([k for k in STL if "rear" in k and "shell" in k][0]))
part("lid", "Front lid", (216, 0, 0), ["FrontLid"], "body nose", printed("front_lid"))
part("lid", "Rear lid", (-150, 0, 0), ["RearLid"], "body power", printed("rear_lid"))
part("clip", "Sensor holder", (262, 0, 0), ["NoseClip"], "nose", printed("nose_clip"))
part("tof", "Distance sensor GY-530", (240, 0, 0), [n for n in G if n.startswith("Nose_")], "nose", "", key="nose", own=True)
part("head", "ESP32-S3, head", (162, 0, 0), [n for n in G if n.startswith("BoardA_") and "foam" not in n], "nose", "USB sockets face down", key="head", own=True)
foams = [n for n in G if n.startswith("BoardA_foam")]
part("foam", "Foam pads", (136, 0, 0), foams, "nose", qty=len(foams), key="foam")
part("switch", "Main switch", (-216, 0, 0), ["Switch", "Switch_rocker", "Switch_tabs"], "power", "Clicks into the lid from outside", own=True)
part("button", "Push button", (-216, 0, 0), ["Button", "Button_cap"], "power", "Its nut sits inside", own=True)

D = 150.
main = lambda pre: [n for n in G if n.startswith("Main_" + pre) and n not in used]
tails = [n for n in G if n.startswith("tail")]
part("solder", "Soldered pins", (0, 0, D - 10), tails, "main", qty=len(tails), key="solder")
part("pcb", "Main board", (0, 0, D), ["Main_FR4"], "main power")
part("esp", "ESP32-S3, legs", (0, 0, D + 74), ["Main_S3CAM", "Main_WROOM", "Main_USB-1", "Main_USB1"], "main", "USB faces the right side", own=True)
for n in ("Main_socket-1", "Main_socket1"):
    part("socket", "Socket strip for the ESP32", (0, 0, D + 36), [n], "main")
part("imu", "Motion sensor GY-521", (0, 0, D + 54), ["Main_GY521", "Main_IMUpins", "Main_IMUspacer"], "main", "Lies under the ESP32", own=True)
for i, (l, where) in enumerate(LEGS.items()):
    part("header", f"Servo pins, {where.lower()} leg", (0, 0, D + 26), [f"Main_J{10 + 3 * i + n}" for n in range(3)], f"main {l}", f"J{10 + 3 * i} shoulder, J{11 + 3 * i} hip, J{12 + 3 * i} knee")
    part("bigcap", f"Capacitor, {where.lower()} leg", (0, 0, D + 26), [f"Main_C{i + 1}0"], "main")
part("xh", "Socket J2, distance sensor", (0, 0, D + 26), ["Main_J2"], "main nose")
part("xh", "Socket J5, camera board", (0, 0, D + 26), ["Main_J5"], "main nose")
part("pins", "Pins J4, button", (0, 0, D + 26), ["Main_J4"], "main power")
part("pins", "Jumper JP1, 5 V", (0, 0, D + 26), ["Main_JP1"], "main")
part("chip", "Servo chip PCA9685", (0, 0, D + 14), ["Main_U1"], "main")
part("conv", "5 V converter AP63205", (0, 0, D + 14), ["Main_U5"], "main")
part("coil", "Coil, 4.7 µH", (0, 0, D + 14), ["Main_L5"], "main")
for n in main("C") + main("R"):
    r = n[5:]
    v = MAIN[r]["val"]
    part("cap" if r[0] == "C" else "res", ("Capacitor " if r[0] == "C" else "Resistor ") + v.replace("u ", " µF, ").replace("n ", " nF, ").replace("k", " kΩ" if r[0] == "R" and v.endswith("k") else "k") + f" ({r})", (0, 0, D + 14), [n], "main")

missing = [n for n in G if n not in used and not n.startswith("cable_")]
assert not missing, missing
have = Counter()
for p in parts:
    have[p["k"]] += p["q"]
assert set(have) == set(KINDS), set(KINDS) ^ set(have)
expect = dict(servo=12, disc=12, centre=12, legscrew=48, fork=12, carrier=4, thigh=4, shin=4, sole=4, cowl=4, bar=2, cradle=2, lever=2, fuse7=4, blade=2, shell=2, lid=2, header=4, bigcap=4)
assert all(have[k] == n for k, n in expect.items()), {k: have[k] for k in expect if have[k] != expect[k]}

pos, nor, tri, lin, rows, base = [], [], [], [], [], 0
kinds = list(KINDS)
for p in parts:
    lo, hi = p["mesh"].bounds
    t0, l0, runs = sum(map(len, tri)), sum(map(len, lin)), []
    for colour, solid in p["groups"]:
        v, n, t, ln = shade(solid)
        pos.append(v), nor.append(n), tri.append(t.reshape(-1) + base), lin.append(ln + base)
        base += len(v)
        runs.append([t.size, colour])
    rows.append([kinds.index(p["k"]), p["n"], p["i"], p["t"], p["q"], 0, p["o"].round(2).tolist(), lo.round(2).tolist(), hi.round(2).tolist(), t0, runs, l0, sum(map(len, lin)) - l0])
vertex = np.zeros(base, [("p", "<i2", 4), ("n", "<i1", 4)])
vertex["p"][:, :3], vertex["n"][:, :3] = np.round(np.concatenate(pos) * 100).astype("<i2"), np.concatenate(nor).astype("<i1")
tri, lin = np.concatenate(tri).astype("<u4"), np.concatenate(lin).astype("<u4")
blob = base64.b64encode(gzip.compress(vertex.tobytes() + tri.tobytes() + lin.tobytes(), 9, mtime=0)).decode()

# ---------------------------------------------------------------- cables: their measured way, and the two parts they join
J = lambda i: f"Main_J{10 + 3 * (i // 3)}"
END = dict(pack_plus=("Battery", "XT60"), pack_minus=("Battery", "XT60"), cells=("Battery", "XH_plug"), cells_up=("XH_plug", "Alarm"), plug_plus=("XT60", "Fuse_main"), plug_minus=("XT60", "Lever_minus"), fuse_switch=("Fuse_main", "Switch"),
           switch_plus=("Switch", "Lever_plus"), switch_2A=("Switch", "Fuse_board"), board_plus=("Fuse_board", "Main_FR4"), button=("Main_J4", "Button"), nose=("nose", "Main_J2"),
           cam_5V=("Main_J5", "head"), cam_GND=("Main_J5", "head"), cam_to=("Main_J5", "head"), cam_from=("Main_J5", "head"))
for i, l in enumerate(LEGS):
    END |= {l + "_feed": ("Lever_plus", "Fuse_" + l), l + "_plus": ("Fuse_" + l, "Main_FR4"), l + "_minus": ("Lever_minus", "Main_FR4")} | {l + j: (l + j + "Servo", J(3 * i + n)) for n, j in enumerate("AHK")}
assert set(END) == set(WIRES), set(END) ^ set(WIRES)
cables = []
for k, w in WIRES.items():
    a, b = (ID[x] for x in END[k])
    p = np.array(w["path"])
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    q = np.stack([np.interp(np.linspace(0, s[-1], 41), s, p[:, i]) for i in range(3)], 1)
    leg = next((l for l in LEGS if k.startswith(l)), "")
    servo = w["awg"] == "servo" and leg
    what = "Lead of the servo, about 300 mm long. " + f"The way is {w['route']} mm" if servo else {"servo": "Battery's own lead" if k == "cells" else "Ready-made extension, 200 mm", "pair": f"Two thin wires, cut {w['cut']} mm", "four": f"Four thin wires, cut {w['cut']} mm", 26: f"Thin wire, cut {w['cut']} mm"}.get(w["awg"], f"{w['awg']} AWG, cut {w['cut']} mm" if not k.startswith("pack") else "On the battery already")
    cables.append(dict(n=w["name"], a=a, b=b, w=what, r=round(w["d"] / 2, 2), c=["#" + w["color"]], p=[[round(float(v), 1) for v in x] for x in q],
                       t=("power " if w["awg"] in (14, 18, 20, "pair") or k.startswith("cells") else "") + leg + (" main nose" if k == "nose" or k.startswith("cam") else "") + (" main" if servo else "")))

lo = np.array([p["mesh"].bounds[0] + p["o"] for p in parts])
hi = np.array([p["mesh"].bounds[1] + p["o"] for p in parts])
hits = [(parts[i]["n"], parts[k]["n"]) for i in range(len(parts)) for k in np.flatnonzero((np.minimum(hi[i], hi) - np.maximum(lo[i], lo) > .3).all(1)) if k > i]
page = (HERE / "template.html").read_text()


def swap(a, b, n=1):
    global page
    assert page.count(a) == n, (page.count(a), a[:70])
    page = page.replace(a, b)


LABELS = dict(all=["hood", "alarm", "esp", "imu", "header", "pcb", "fuse20", "bar", "battery", "door", "keel", "lever", "cradle", "blade", "shell", "head", "lid", "tof", "clip", "switch", "button", "carrier", "thigh", "cowl", "shin", "sole", "servo:A", "servo:H", "servo:K", "disc:A", "fork:A"],
              leg=["servo:A", "fork:A", "disc:A", "centre:A", "legscrew:A", "carrier", "servo:H", "fork:H", "disc:H", "centre:H", "legscrew:H", "thigh", "cowl", "servo:K", "fork:K", "disc:K", "centre:K", "shin", "legscrew:K", "sole", "fuse7"],
              main=["pcb", "esp", "socket", "imu", "header", "xh", "pins", "bigcap", "chip", "conv", "coil", "cap", "res", "solder"],
              nose=["shell", "foam", "head", "lid", "tof", "clip", "xh"], power=["battery", "door", "xt60", "cellplug", "alarm", "bar", "fuse20", "fuse2", "fuse7", "lever", "cradle", "switch", "button", "lid", "keel", "pcb"])
page, n = re.subn(r"const LABELS=\{.*?\]\};", lambda m: "const LABELS=" + json.dumps(LABELS) + ";", page, count=1, flags=re.S)
assert n == 1
# cables lie on their measured way; pulled apart, each end follows its own part
swap("const a=add(c.pa,P[c.a].o,pull),b=add(c.pb,P[c.b].o,pull),gap=len(sub(a,b)),reach=Math.min(70,gap*.42);\n  const a1=add(a,unit(c.da),reach),b1=add(b,unit(c.db),reach*.8),n=c.rgb.length,r=n>1?.62:.8;\n  const pts=[];for(let i=0;i<=N;i++){const t=i/N,u=1-t;pts.push([0,1,2].map(k=>u*u*u*a[k]+3*u*u*t*a1[k]+3*u*t*t*b1[k]+t*t*t*b[k]))}",
     "const A=P[c.a].o,B=P[c.b].o,n=c.rgb.length,r=c.r;\n  const pts=c.p.map((q,i)=>{const t=i/N,s=t*t*(3-2*t);return q.map((v,k)=>v+pull*(A[k]*(1-s)+B[k]*s))});")
swap("const V=[],I=[],N=26,S=6;", "const V=[],I=[],N=40,S=8;")
swap('nose:{name:"Nose sensor"', 'nose:{name:"Head"')
swap('servo:"servo",horn:"servo arm",nut:"nuts",washer:"washers",earscrew:"screws",hornscrew:"arm screws",hub:"centre screw"', 'servo:"servo",disc:"disc",fork:"fork",centre:"middle screw",legscrew:"leg screws"')
swap('k==="esp"?"ESP32":k==="imu"?"Motion sensor":', 'k==="esp"?"ESP32, legs":k==="head"?"ESP32, head":k==="imu"?"Motion sensor":')
swap('put("h2",p?p.name:k.name);put("p",k.note);if(p&&p.info)put("p",p.info+".");', '''put("h2",p?p.name:k.name);if(k.note)put("p",k.note);if(p&&p.info)put("p",p.info+".");
 const s=D.shop[k.id];if(s){const e=document.createElement("p"),a=document.createElement("a");a.href=s.url;a.target="_blank";a.rel="noopener";a.textContent=s.shop;e.append(s.estimate?"About Rp"+s.price.toLocaleString("id-ID")+", ":"Rp"+s.price.toLocaleString("id-ID")+" each at ",a);c.append(e);if(s.check)put("p",s.check+".")}''')
swap('#card b{color:var(--ink)}', '#card b{color:var(--ink)}\n#card a{color:#0b5cad}')
swap('put("p",`${total} pieces of ${KIND.length} kinds. Drag to turn, scroll or pinch to zoom, and use the slider to pull the robot apart.`);return}', '''put("p",`${total} pieces of ${KIND.length} kinds and ${CABLE.length} cables. Drag to turn, scroll or pinch to zoom, and use the slider to pull the robot apart.`);return}
 if(chosen.cable!==undefined){const w=CABLE[chosen.cable];put("h2",w.n);put("p",w.w+".");put("p","From: "+P[w.a].name);put("p","To: "+P[w.b].name);return}''')
swap("const lit=p=>!chosen||(chosen.part!==undefined?p.id===chosen.part:p.k===chosen.kind);", "const lit=p=>!chosen||(chosen.cable!==undefined?p.id===CABLE[chosen.cable].a||p.id===CABLE[chosen.cable].b:chosen.part!==undefined?p.id===chosen.part:p.k===chosen.kind);")
swap("const on=!chosen||(chosen.part!==undefined&&", "const on=!chosen||r.ci===chosen.cable||(chosen.part!==undefined&&")
swap('if(c&&view!=="all"&&(c.kind?!P.some(p=>p.k===c.kind&&shown(p)):!shown(P[c.part])))setView("all",true);', 'if(c&&view!=="all"&&(c.cable!==undefined?!(shown(P[CABLE[c.cable].a])&&shown(P[CABLE[c.cable].b])):c.kind?!P.some(p=>p.k===c.kind&&shown(p)):!shown(P[c.part])))setView("all",true);')
swap('b.setAttribute("aria-pressed",String(!!c&&b.dataset.k===(c.kind||P[c.part].k).id))', 'b.setAttribute("aria-pressed",String(!!c&&(c.cable!==undefined?b.dataset.k==="cable"+c.cable:b.dataset.k===(c.kind||P[c.part].k).id)))')
swap('for(const [v,o] of Object.entries(VIEWS))', '''{const h=document.createElement("h3"),s=document.createElement("span");h.append("Cables");s.style.flex="none";s.textContent=CABLE.length;h.append(s);$("list").append(h);
 CABLE.forEach((w,i)=>{const b=document.createElement("button"),d=document.createElement("i"),t=document.createElement("span");d.style.background=w.c[0];t.textContent=w.n;b.dataset.k="cable"+i;b.append(d,t);b.onclick=()=>choose(chosen&&chosen.cable===i?null:{cable:i});$("list").append(b)})}
for(const [v,o] of Object.entries(VIEWS))''')
# what is chosen shines through everything in front of it
swap(" gl.bindVertexArray(vao);gl.uniform1f(U.s,.01);gl.enable(gl.POLYGON_OFFSET_FILL);gl.polygonOffset(1,1);\n for(const p of P){if(!shown(p))continue;const on=lit(p),hot=hover===p.id;",
     " for(const pass of chosen?[0,1]:[2]){if(pass===1)gl.clear(gl.DEPTH_BUFFER_BIT);const skip=on=>pass<2&&on!==!!pass;\n gl.bindVertexArray(vao);gl.uniform1f(U.s,.01);gl.enable(gl.POLYGON_OFFSET_FILL);gl.polygonOffset(1,1);\n for(const p of P){if(!shown(p))continue;const on=lit(p),hot=hover===p.id;if(skip(on))continue;")
swap("for(const p of P){if(!shown(p)||!p.ln)continue;const on=lit(p),c=p.k.rgb,", "for(const p of P){if(!shown(p)||!p.ln)continue;const on=lit(p),c=p.k.rgb;if(skip(on))continue;const ")
swap("&&P[chosen.part].k.id!==\"pcb\");\n", "&&P[chosen.part].k.id!==\"pcb\");if(skip(on))continue;\n")
swap(" gl.bindVertexArray(null);tags();", " }gl.bindVertexArray(null);tags();")
swap("<title>sarama, every part</title>", '<title>Sarama, every part in 3D</title>\n<meta name="description" content="Exploded 3D view of a small four-legged robot with twelve MG996R servos: every printed part, bought part and cable, what it does, where it goes and where to buy it in Indonesia.">')
swap("<h1>sarama, every part</h1>", "<h1>Sarama, every part</h1>")
data = dict(kinds=[[k, *v] for k, v in KINDS.items()], parts=rows, cables=cables, vertices=base, triangles=len(tri), lines=len(lin), shop={k: {q: SHOP[v].get(q) for q in ("price", "shop", "url", "check", "estimate") if SHOP[v].get(q)} for k, v in BUY.items()})
for tag, value in (("/*DATA*/null", json.dumps(data, ensure_ascii=False, separators=(",", ":"))), ("/*BLOB*/", blob)):
    swap(tag, value)
(RL / "viewer/sarama-exploded-mg996c.html").write_text(page)
print(f"{len(parts)} parts to click, {sum(have.values())} pieces, {len(KINDS)} kinds, {len(cables)} cables, {len(tri) // 3} triangles, {len(page) / 1e6:.1f} MB, {lo.min(0).round()} to {hi.max(0).round()} mm")
print("boxes that still overlap when exploded:", len(hits), hits[:24])
