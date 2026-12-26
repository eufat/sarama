# SPDX-License-Identifier: GPL-3.0-only
"""The robot's program, tried end to end on this computer: real packets, real pulses, simulated body.

    rl/.venv/bin/python rl/control/test/firmware.py       both boards of the MG996R robot, about 90 s
"""
import http.client
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "practice"))
from robot import HOME, MG996, SIGN, Robot  # noqa: E402

ORDERS = "none get_up rest halt cut play jog jog_end set_mid set_sign set_scale approve".split()
STATES = "limp getting_up standing driving moving lying_down resting".split()
TROUBLE = "fine fell no_imu late not_level flat no_servos no_legs".split()
SKILLS = "walk trot back side turn balance recover wave sit lie shake bow nod look pee".split()


class Phone:
    """Talks like the app: the whole wish, 60 times a second."""

    def __init__(self, driver=True, start=1000):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("127.0.0.1", 0)), self.s.settimeout(1)
        self.n, self.driver, self.order, self.on = start, driver, (0, 0, 0, 0), True
        self.stick, self.seen, self.trips = [0, 0, 0], None, []
        threading.Thread(target=self.talk, daemon=True).start()
        threading.Thread(target=self.hear, daemon=True).start()

    def send(self):
        self.n = (self.n + 1) & 0xFFFF
        f, l, r = (int(np.clip(v, -1, 1) * 127) for v in self.stick)
        self.s.sendto(struct.pack("<2sBBHIbbbBBBh", b"S>", 2, 2 | 4 * self.driver, self.n,
                                  int(time.perf_counter() * 1e4) & 0xFFFFFFFF, f, l, r, *self.order), ("127.0.0.1", 7272))

    def talk(self):
        while True:
            if self.on:
                self.send()
            time.sleep(1 / 60)

    def hear(self):
        while True:
            try:
                d = self.s.recv(100)
            except (TimeoutError, OSError):
                continue
            v = struct.unpack("<2sBBHI5Bb4h2H2B12hBb2HHBB", d)
            self.trips.append((int(time.perf_counter() * 1e4) - v[4]) / 10)
            self.seen = dict(has=v[2], state=STATES[v[5]], trouble=TROUBLE[v[6]], skill=v[7], done=v[8], answer=("done", "not_now", "locked", "bad")[v[9]], signal=v[10],
                             roll=v[11] / 10, pitch=v[12] / 10, range=v[14], approved=v[15], powered=v[16], step=v[17] * .05, late=v[18], angle=np.array(v[19:31]) / 100, volts=v[35] / 1000, charge=v[36], cells=v[37])

    def ask(self, what, arg=0, value=0, wait=1.):
        k = (self.order[1] + 1) & 255
        self.order = (ORDERS.index(what), k, arg, value)
        t = time.time()
        while time.time() - t < wait:
            if self.seen and self.seen["done"] == k:
                return self.seen["answer"]
            time.sleep(.005)
        return "no answer"


ok = True


def check(name, good, note=""):
    global ok
    ok &= bool(good)
    print(f"{'ok  ' if good else 'FAIL'}  {name}{'   ' + str(note) if str(note) else ''}", flush=True)


def watch(seconds):
    """Reads the camera's pictures as the app does. Returns the pictures and the seconds between them."""
    web = http.client.HTTPConnection("127.0.0.1", 81, timeout=3)
    web.request("GET", "/stream")
    f, got, t0 = web.getresponse(), [], time.time()
    while time.time() - t0 < seconds:
        line = f.readline()
        if line.lower().startswith(b"content-length:"):
            size = int(line.split(b":")[1])
            f.readline()
            got.append((time.time(), f.read(size)))
    web.close()
    return [d for _, d in got], np.diff([t for t, _ in got])


def pixels(jpeg):
    """The picture as (h, w, 3) numbers, decoded by macOS."""
    d = Path(tempfile.mkdtemp())
    (d / "a.jpg").write_bytes(jpeg)
    subprocess.run(["sips", "-s", "format", "bmp", str(d / "a.jpg"), "--out", str(d / "a.bmp")], check=True, capture_output=True)
    b = (d / "a.bmp").read_bytes()
    at, w, h, bits = struct.unpack_from("<I", b, 10)[0], *struct.unpack_from("<ii", b, 18), struct.unpack_from("<H", b, 28)[0]
    rows = np.frombuffer(b, np.uint8, offset=at)[:abs(h) * ((w * bits // 8 + 3) & ~3)].reshape(abs(h), -1)[:, :w * bits // 8].reshape(abs(h), w, -1)
    return (rows if h < 0 else rows[::-1])[..., 2::-1].astype(int)


def until(p, state, wait):
    t = time.time()
    while time.time() - t < wait:
        if p.seen["state"] == state:
            return time.time() - t
        time.sleep(.004)
    return None


def told(p, trouble, wait):
    t = time.time()
    while time.time() - t < wait:
        if p.seen["trouble"] == trouble:
            return time.time() - t
        time.sleep(.01)
    return None


def two_boards(bot, p):
    """What only the MG996R robot can do wrong: a second board, a servo board, a camera."""
    p.ask("get_up", wait=3), until(p, "standing", 4)
    bot.lib.plugMore(0, bot.line[0].fileno())
    t0 = time.time()
    while bot.us.any() and time.time() - t0 < 1:
        time.sleep(.001)
    check("servo board unplugged: servos off", not bot.us.any(), f"after {1000 * (time.time() - t0):.0f} ms")
    check("the phone is told why", until(p, "limp", 1) is not None and p.seen["trouble"] == "no_servos")
    check("and it does not try to get up", p.ask("get_up", wait=3) == "not_now" and not bot.us.any())
    bot.lib.plugMore(1, bot.line[0].fileno())
    bot.put_back(), time.sleep(3)
    check("plugged in again, the fault goes away", p.seen["trouble"] == "fine")
    for name, off, on, word in (("servo board", (0, bot.line[0].fileno()), (1, bot.line[0].fileno()), "no_servos"), ("motion sensor", (0, 0), (1, 0), "no_imu")):
        pull = bot.lib.plugMore if word == "no_servos" else bot.lib.plug
        pull(*off)
        t = told(p, word, 2.5)
        check(f"{name} missing while it lies: the phone says so", t is not None and p.seen["state"] == "limp", t and f"after {t:.1f} s")
        pull(*on)
        check("and stops saying so once it is back", told(p, "fine", 4) is not None)
    time.sleep(2)
    check("plugged in again it gets up", p.ask("get_up", wait=3) == "done" and until(p, "standing", 4))

    p.stick = [.5, 0, 0]
    until(p, "driving", 2), time.sleep(1)
    bot.join(False)
    t0 = time.time()
    while bot.about()["state"] == 3 and time.time() - t0 < 3:
        time.sleep(.005)
    check("line between the boards pulled out: it stops walking", bot.about()["state"] == 2, f"after {time.time() - t0:.2f} s")
    check("the phone is told why", p.seen["trouble"] == "no_legs" and p.seen["state"] == "limp")
    p.stick = [0, 0, 0]
    bot.join(True)
    time.sleep(.3)
    check("put back, the phone sees the robot again", p.seen["state"] == "standing" and p.seen["trouble"] == "fine")

    check("the phone knows there is a camera", p.seen["has"] & 128)
    x = np.linspace(0, 255, 640).astype(np.uint8)
    bot.show(np.stack([np.tile(x, (480, 1)), np.full((480, 640), 128, np.uint8), np.tile(x[::-1], (480, 1))], 2))
    p.trips.clear()
    p.stick = [1, 0, 0]
    pictures, gaps = watch(4)
    p.stick = [0, 0, 0]
    im = pixels(pictures[-1])
    check("the camera's pictures arrive whole", im.shape == (480, 640, 3) and abs(im[240, 600] - [x[600], 128, x[39]]).max() < 12, f"{len(pictures)} pictures, {len(pictures[-1]) // 1000} kB each")
    check("about 15 a second", 60 < 1000 * np.median(gaps) < 90, f"one every {1000 * np.median(gaps):.0f} ms")
    check("steering is as quick while it films", np.median(p.trips) < 3 and p.seen["state"] == "driving", f"middle {np.median(p.trips):.2f} ms")
    until(p, "standing", 3), p.ask("rest"), until(p, "resting", 5)


def main():
    memory = Path(tempfile.mkdtemp()) / "memory.bin"
    bot = Robot(memory, new=True)
    threading.Thread(target=bot.run, daemon=True).start()
    time.sleep(2.5)
    p = Phone()
    time.sleep(.5)
    check("the robot answers", p.seen, p.seen and p.seen["state"])
    check("the servos have no power yet", bot.about()["power"] == 0)
    check("it reads the battery", abs(p.seen["volts"] - (6.65 if MG996 else 8.05)) < .15 and 74 < p.seen["charge"] < 101 and p.seen["cells"] == 0, f"{p.seen['volts']:.2f} V, {p.seen['charge']} %")
    check("locked: it does not get up with unchecked servos", p.ask("get_up") == "locked" and p.seen["powered"] == 0)
    check("one servo moves alone", p.ask("jog", 4, 50) == "done" and (time.sleep(.1) or p.seen["powered"]) == 1 << 4, f"{bot.us[4]:.0f} us for +5 degrees")
    near = 2.6 if MG996 else 1  # us: the PCA9685 counts in steps of 4.9
    check("the pulse is right", abs(bot.us[4] - (1500 + SIGN[4] * 50)) < near)
    p.ask("jog", 0, -100)
    time.sleep(.1)
    check("no further than the limit", abs(bot.us[0] - (1500 + SIGN[0] * -60)) < near, f"{bot.us[0]:.0f} us for -10 degrees asked on a first joint")
    check("home, direction and scale are kept", [p.ask("set_mid", 2, 1523), p.ask("set_sign", 2, -1), p.ask("set_scale", 2, 1050)] == ["done"] * 3)
    p.ask("jog", 2, 0), time.sleep(.1)
    check("and used", abs(bot.us[2] - 1523) < near, f"{bot.us[2]:.0f} us")
    check("nonsense is refused", p.ask("set_mid", 2, 900) == "bad" and p.ask("approve", 14, 1) == "bad" and p.ask("play", 200) == "not_now")
    [p.ask("set_mid", 2, 1500), p.ask("set_sign", 2, 1), p.ask("set_scale", 2, 1000)]
    for i in range(11):
        p.ask("approve", i, 1)
    p.ask("jog", 11, 50), time.sleep(.15)
    check("checked servos of the same leg stand still in their middle", p.seen["powered"] == 0b111 << 9 and max(abs(bot.us[k] - 1500) for k in (9, 10)) < near, f"{bot.us[9]:.0f} and {bot.us[10]:.0f} us")
    p.ask("jog_end")
    bot.tip = np.pi  # on its back, as the guide wants it for the gauge
    time.sleep(.6)
    done = p.ask("jog", 11, 30)
    time.sleep(1.2)
    check("on its back, with the gauge, the servos can be set", done == "done" and p.seen["powered"] == 0b111 << 9 and abs(bot.us[11] - (1500 + SIGN[11] * 30)) < near, f"{bot.us[11]:.0f} us for +3 degrees")
    check("and it does not try to get up there", p.ask("get_up") != "done" and p.seen["state"] in ("limp", "resting"))
    p.ask("jog_end"), bot.put_back(), time.sleep(1.2)
    check("eleven of twelve is not enough", p.ask("get_up") == "locked")
    p.ask("approve", 11, 1)
    time.sleep(.1)
    check("twelve is", p.seen["has"] & 16 and p.ask("get_up") == "done")
    t = until(p, "standing", 4)
    check("it gets up from the belly", t and bot.z > (.135 if MG996 else .11), t and f"{t:.1f} s, body {1000 * bot.z:.0f} mm high")

    time.sleep(.5)
    # From the thumb to the step that uses it. Its pulse follows 5 ms after a step begins.
    waits = []
    for k in range(30):
        time.sleep(.45 + .0137 * k % .1)
        t0 = time.perf_counter()
        p.stick = [1, 0, 0]
        p.send()  # the app sends at once when the thumb moves
        while time.perf_counter() - t0 < .2 and bot.about()["state"] != 3:
            time.sleep(.0002)
        waits.append(1000 * (time.perf_counter() - t0))
        time.sleep(.06)
        p.stick = [0, 0, 0]
    check("the next step uses the thumb", np.max(waits) < 24, f"middle {np.median(waits):.0f} ms, worst {np.max(waits):.0f} ms (this computer, without radio)")
    check("answers come back", np.median(p.trips) < 3, f"middle {np.median(p.trips[-300:]):.2f} ms (this computer, without radio)")

    until(p, "standing", 3)
    x = bot.x
    p.stick = [1, 0, 0]
    time.sleep(4)
    check("it trots forward", bot.x - x > (.45 if MG996 else .3) and SKILLS[p.seen["skill"]] == "trot", f"{100 * (bot.x - x) / 4:.0f} cm/s")
    q = Phone(start=9)
    q.stick = [-1, 0, 0]
    time.sleep(.6)
    check("a second phone can watch but not steer", q.seen and not q.seen["has"] & 4 and p.seen["has"] & 4 and SKILLS[p.seen["skill"]] == "trot")
    q.driver = False
    old = p.n
    p.on = False
    t0 = time.time()
    while bot.about()["state"] == 3 and time.time() - t0 < 3:
        time.sleep(.005)
    check("phone gone: it stops walking by itself", bot.about()["state"] == 2, f"after {time.time() - t0:.2f} s")
    t0 = time.time()
    while bot.about()["state"] not in (5, 6) and time.time() - t0 < 12:
        time.sleep(.01)
    check("and lies down when the phone stays away", bot.about()["state"] in (5, 6), f"after {time.time() - t0 + .8:.0f} s")
    p.on, p.stick = True, [0, 0, 0]
    t = until(p, "resting", 6)
    time.sleep(.1)
    check("lying down it switches the servos off", t is not None and p.seen["powered"] == 0, f"body {1000 * bot.z:.0f} mm high")

    p.ask("get_up"), until(p, "standing", 4), time.sleep(.3)
    check("it waves", p.ask("play", SKILLS.index("wave")) == "done")
    time.sleep(3.2)
    p.stick = [1, 0, 0]
    t = until(p, "driving", 6)
    check("a push of the stick ends the wave", t, t and f"walks after {t:.1f} s")
    bot.put_wall(.60)
    time.sleep(5)
    check("it stops before a wall", p.seen["state"] == "standing" and p.seen["has"] & 8, f"{p.seen['range']} mm away")
    p.stick = [-1, 0, 0]
    time.sleep(1.5)
    check("and can walk backwards from it", p.seen["state"] == "driving")
    p.stick, bot.wall = [0, 0, 0], None
    until(p, "standing", 3)

    bot.lib.plug(0, 0)
    t0 = time.time()
    while bot.us.any() and time.time() - t0 < 1:
        time.sleep(.001)
    check("motion sensor unplugged: servos off", not bot.us.any(), f"after {1000 * (time.time() - t0):.0f} ms")
    check("the phone is told why", until(p, "limp", 1) is not None and p.seen["trouble"] == "no_imu")
    bot.lib.plug(1, 0)
    time.sleep(3.5)
    check("plugged in again it can get up", p.ask("get_up") == "done" and until(p, "standing", 4))
    p.stick = [1, 0, 0]
    time.sleep(1)
    bot.tip = 1.2
    t = until(p, "limp", 2)
    time.sleep(.1)
    check("tipped over: servos off", t is not None and p.seen["trouble"] == "fell" and p.seen["powered"] == 0)
    check("on its side it refuses to get up", p.ask("get_up", wait=3) == "not_now" and p.seen["powered"] == 0)
    p.stick = [0, 0, 0]
    bot.put_back()
    time.sleep(1.5)
    check("put back on its belly it gets up", p.ask("get_up") == "done" and until(p, "standing", 4))
    p.ask("cut")
    time.sleep(.05)
    check("cut power: all pulses off", not bot.us.any() or not (time.sleep(.05) or bot.us.any()))
    time.sleep(2)
    check("lying still, the servos lose their power", bot.about()["power"] == 0)

    if MG996:
        two_boards(bot, p)
    else:
        bot.balance = False
        time.sleep(4)
        check("balance plug forgotten: the phone is told", p.seen["cells"] & 4)
        bot.balance = True
        time.sleep(4)
    p.ask("get_up", wait=3), until(p, "standing", 4)
    p.stick = [1, 0, 0]
    time.sleep(1)
    bot.charge = .12 if MG996 else .05  # LiFe cells hold their voltage longer and then drop at once
    t0 = time.time()
    while not p.seen["cells"] & 1 and time.time() - t0 < 12:
        time.sleep(.01)
    check("battery low: the phone is told while it still walks", p.seen["cells"] & 1 and p.seen["state"] == "driving", f"{p.seen['volts']:.2f} V, {p.seen['charge']} %")
    bot.charge = .04 if MG996 else 0
    t = until(p, "resting", 15)
    time.sleep(.1)
    check("battery empty: it lies down by itself, thumb or not", t and p.seen["trouble"] == "flat" and p.seen["powered"] == 0, t and f"after {t:.1f} s")
    p.stick = [0, 0, 0]
    check("and refuses to get up", p.ask("get_up", wait=3) == "not_now" and p.seen["trouble"] == "flat")
    bot.lib.cells(5200 if MG996 else 6200, 3100)
    real, bot.lib = bot.lib, type("Flat", (), {"cells": staticmethod(lambda *a: None), "__getattr__": lambda s, n: getattr(real, n)})()
    time.sleep(19)
    check("run flat, it switches itself off to save the cells", bot.about()["asleep"] == 1)
    a = bot.about()
    print(f"      steps that began more than 2 ms late on this computer: {a['late']}")
    print("ALL GOOD" if ok else "SOMETHING FAILED")
    sys.stdout.flush()
    import os
    os._exit(0 if ok else 1)


if __name__ == "__main__":
    main()
