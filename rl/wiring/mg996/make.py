# SPDX-License-Identifier: GPL-3.0-only
"""The test on the table in 3D: both camera boards, three small modules, one leg and the battery.

    ~/.local/share/sarama-cad/bin/python rl/wiring/mg996/make.py      writes rl/viewer/sarama-wiring-mg996.html

Every connection is in the list below. The program compares the pins with the release's board files and with our
firmware, and stops if one of them disagrees. The wiring inside the robot is in parts3d/build_mg996c.py. The version
with a LiPo and a 6 V converter is in old/.
"""
import base64
import json
import re
import sys
from pathlib import Path

import numpy as np
import trimesh as tr

HERE = Path(__file__).resolve().parent
RL = HERE.parents[1]
sys.path.insert(0, str(RL / "assembly"))
from shade import shade  # noqa: E402

RELEASE = RL.parents[0]

RED, BLACK, ORANGE, BLUE, GREEN, VIOLET, YELLOW, WHITE = "#d3261f", "#1d2023", "#f07c1e", "#2166d8", "#23944a", "#8a49c9", "#f2c511", "#f4f4f2"
BARE = {14: 3.5, 18: 2.3, 20: 1.8, 26: 1.3}  # AWG: outside diameter in mm

# ---------------------------------------------------------------- what the program and the boards say
pins = {}
for f in ("s3/board.h", "head/main.cpp"):
    t = (RL / "control/firmware" / f).read_text()
    pins[f[:4]] = {k: int(v) for k, v in re.findall(r"\b([A-Z_]+) = (\d+)[,;]", re.findall(r"constexpr int [^;]*(?:SDA|TX)[^;]*;", t)[0])}
L, H = ({k.replace("_PIN", ""): f"IO{v}" for k, v in pins[f].items()} for f in ("s3/b", "head"))
pads = {}
for b in ("Main", "Nose"):
    for r, p in json.loads((RELEASE / f"electronics/{b}.json").read_text())["parts"].items():
        for i, (x, y, net, *_, name) in enumerate(p["pads"]):
            pads[f"{b}.{r}.{i + 1}"] = (net, name, x, -y)
esp = {name: net for k, (net, name, *_) in pads.items() if k.startswith("Main.A1.")}
for name, net in dict(SDA="SDA", SCL="SCL", OE="OE", TX="TXB", RX="RXB", BUTTON="BTN", SENSE="VSEN").items():
    assert esp[L[name]] == net, f"{name}: our program has {L[name]}, the board has {esp[L[name]]} there"
legs = [l + j for l in ("FL", "FR", "RL", "RR") for j in "AHK"]
for i in range(12):
    s = f"S{i:X}"
    assert [pads[f"Main.J{10 + i}.{k}"][0] for k in (1, 2, 3)] == [s, f"V{i // 3 + 1}", "GND"]
    assert {pads[f"Main.R{10 + i}.1"][0], pads[f"Main.R{10 + i}.2"][0]} == {f"P{i:X}", s}
    assert [n for n, name, *_ in (v for k, v in pads.items() if k.startswith("Main.U1.")) if name == f"LED{i}"] == [f"P{i:X}"]
assert [pads[f"Main.J5.{k}"][0] for k in range(1, 6)] == ["DEV5", "GND", "TXB", "RXB", "GND"]
assert [pads[f"Main.J2.{k}"][0] for k in range(1, 5)] == [pads[f"Nose.J1.{k}"][0] for k in range(1, 5)] == ["3V3", "GND", "SCL", "SDA"]
assert [pads[f"Main.J3.{k}"][0] for k in (1, 2, 3, 4, 7)] == ["3V3", "GND", "SCL", "SDA", "GND"]
assert [pads[f"Main.{k}"][0] for k in ("J1.1", "J1.2", "J4.1", "J4.2")] == ["VBAT", "GND", "BTN", "GND"]
for i in range(4):
    assert [pads[f"Main.J{6 + i}.{k}"][0] for k in (1, 2)] == [f"V{i + 1}", "GND"]

# ---------------------------------------------------------------- the connections: name, from, to, colour, AWG
WHERE = dict(FL="Front left", FR="Front right", RL="Rear left", RR="Rear right")
WHAT = dict(A="shoulder", H="hip", K="knee")
table = [
    dict(key="power", title="Battery to the servo board", note="The LiFe battery has 6.6 V, so it feeds the servos without a converter. Never use a LiPo here: its 8.4 V destroy the servos. Check plus and minus with a meter before you plug in the battery. The battery gauge is left out on the table: set MEASURE_BATTERY to 0 in firmware/s3/config.h.", wires=[
        ("Battery + to the 7.5 A fuse", "BAT.+", "F7.a", RED, 14), ("Fuse to the switch", "F7.b", "SW.a", RED, 18), ("Switch to the terminal, V+", "SW.b", "PCA.T+", RED, 18), ("Battery − to the terminal, GND", "BAT.-", "PCA.T-", BLACK, 14)]),
    dict(key="usb", title="USB to both ESP32 boards", note="Each board gets its 5 V from its own USB cable: from the computer, or from a phone charger. Leave both 5V pins empty.", wires=[
        ("USB cable of the legs board", "PCL.out", "LEGS.USB", "#5d666d", "USB"), ("USB cable of the head board", "PCH.out", "HEAD.USB", "#5d666d", "USB")]),
    dict(key="ground", title="One common ground", note="All boards share their minus. Without these wires the boards cannot understand each other. The servo board joins them to the battery’s minus.", wires=[
        ("Ground of the legs board", "FRONT.-2", "LEGS.GND", BLACK, 26), ("Front blue line to the back one", "FRONT.-3", "BACK.-6", BLACK, 26), ("Ground of the head board", "BACK.-5", "HEAD.GND", BLACK, 26),
        ("Motion sensor GND", "BACK.-1", "GY.GND", BLACK, 26), ("Distance sensor GND", "BACK.-3", "TOF.GND", BLACK, 26), ("Servo board GND", "BACK.-4", "PCA.GND", BLACK, 26)]),
    dict(key="three", title="3.3 V for the small boards", note="The three small boards get 3.3 V from the legs board, never 5 V. With 5 V on VCC they can put 5 V on the ESP32’s pins, which take 3.3 V.", wires=[
        ("3.3 V to the back red line", "LEGS.3V3", "BACK.+3", ORANGE, 26), ("Motion sensor VCC", "BACK.+1", "GY.VCC", ORANGE, 26), ("Distance sensor VCC", "BACK.+4", "TOF.VCC", ORANGE, 26), ("Servo board VCC", "BACK.+5", "PCA.VCC", ORANGE, 26)]),
    dict(key="bus", title="The two sensor wires, SDA and SCL", note="All three small boards share these two wires. Each one answers to its own number: servo board 0x40, motion sensor 0x68, distance sensor 0x29.", wires=[
        ("SDA to the motion sensor", f"LEGS.{L['SDA']}", "GY.SDA", BLUE, 26), ("SDA on to the distance sensor", "GY.SDA", "TOF.SDA", BLUE, 26), ("SDA on to the servo board", "TOF.SDA", "PCA.SDA", BLUE, 26),
        ("SCL to the motion sensor", f"LEGS.{L['SCL']}", "GY.SCL", GREEN, 26), ("SCL on to the distance sensor", "GY.SCL", "TOF.SCL", GREEN, 26), ("SCL on to the servo board", "TOF.SCL", "PCA.SCL", GREEN, 26)]),
    dict(key="off", title="Servos off", note="High on this wire stops the pulses to all servos. On this loose board they may start again while the ESP32 restarts, so keep your fingers off the leg.", wires=[
        ("OE to the servo board", f"LEGS.{L['OE']}", "PCA.OE", VIOLET, 26)]),
    dict(key="talk", title="Between the two ESP32 boards", note="The two wires cross: what one board sends, the other receives. The camera stays unplugged on the legs board, because its socket uses these same pins.", wires=[
        ("Legs board speaks", f"LEGS.{L['TX']}", f"HEAD.{H['RX']}", YELLOW, 26), ("Head board speaks", f"HEAD.{H['TX']}", f"LEGS.{L['RX']}", WHITE, 26)]),
    dict(key="button", title="Button", note="A short press makes the robot stand up or stop.", wires=[
        ("Pin to the button", f"LEGS.{L['BUTTON']}", "BTN.a", WHITE, 26), ("Button to ground", "BTN.b", "FRONT.-4", BLACK, 26)]),
    dict(key="servos", title="Three servos, front right leg", note="Begin with one leg. Orange to the PWM row, red in the middle, brown to GND. This small board cannot carry the current of all twelve servos.", wires=[
        (f"{WHERE['FR']} {WHAT[j]}, channel {3 + i}", f"SERVO{i}.lead", f"PCA.C{3 + i}", "servo", 26) for i, j in enumerate("AHK")]),
]
for g in table:
    g["wires"] = [dict(name=n, a=a, b=b, color=c, awg=w, d=BARE.get(w, 3.8)) for n, a, b, c, w in g["wires"]]
talk = {w["a"]: w["b"] for g in table if g["key"] == "talk" for w in g["wires"]}  # what one board sends has to arrive where the other listens
assert talk == {f"LEGS.{L['TX']}": f"HEAD.{H['RX']}", f"HEAD.{H['TX']}": f"LEGS.{L['RX']}"} and esp[L["TX"]] == "TXB"


# ---------------------------------------------------------------- the body, light enough for a phone
def pack():
    """One servo with its disc is all the table needs."""
    out, V, N, F, at, first = [], [], [], [], 0, 0
    for name, col in (("FRAServo", "#1b1d21"), ("FRAHorn", "#aeb8c0")):
        v, n, f = shade(tr.load_scene(RL / "mg996/clip/sarama-clip.glb").geometry[name])
        f = np.asarray(f).reshape(-1)
        out.append(dict(kind=name, color=col, v=at, vn=len(v), i=first, n=len(f)))
        V.append(np.round(v * 100).astype("<i2")), N.append(np.c_[np.round(n * 127), np.zeros(len(n))].astype("i1")), F.append(f.astype("<u4"))
        at, first = at + len(v), first + len(f)
    a = np.concatenate(V).tobytes()
    data = a + b"\0" * (-len(a) % 4) + np.concatenate(N).tobytes() + np.concatenate(F).tobytes()
    print(len(out), "pieces,", first // 3, "triangles,", round(len(data) / 1e6, 1), "MB")
    return dict(points=at, normals=len(a) + (-len(a) % 4), triangles=len(a) + (-len(a) % 4) + 4 * at, pieces=out, data=base64.b64encode(data).decode())


W = json.loads((RL / "mg996/clip/wires.json").read_text())["FRA"]["path"]  # the lead leaves the servo where the cable router starts
p, q = np.array(W[0]), np.array(W[2])
d = (q - p) / np.linalg.norm(q - p)
data = dict(table=table, exits=dict(FRA=dict(p=p.round(2).tolist(), d=d.round(3).tolist())), body=pack())
page = (HERE / "page.html").read_text()
assert page.count("/*DATA*/null") == 1
to = RL / "viewer/sarama-wiring-mg996.html"
to.write_text(page.replace("/*DATA*/null", json.dumps(data, separators=(",", ":"), ensure_ascii=False)))
print(to, round(to.stat().st_size / 1e6, 1), "MB;", sum(len(g["wires"]) for g in table), "wires")
