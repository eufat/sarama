# SPDX-License-Identifier: GPL-3.0-only
"""A short film of everything the clip-on robot has learned, for a phone.

    ~/.local/share/sarama-cad/bin/python rl/mg996/clip/moves.py names NAMES.npz        # the words, drawn once
    swiftc -O -o MOVES rl/mg996/clip/moves.swift
    SARAMA_BODY=mg996c rl/.venv/bin/python rl/mg996/clip/moves.py film NAMES.npz MOVES OUT.mp4 [RUN] [walk,wave]

The policies play in the training simulator, on one of its random robots.
"""
import subprocess
import sys
from pathlib import Path

import numpy as np

W, H, FPS = 1280, 720, 60
# movement, words on the screen, from and to (s), camera: direction, tilt, nearness
SCENES = [
    ("recover", "Gets up", 0, 3.6, 130, -14, .74),
    ("walk", "Walks", 1, 5.4, 112, -10, .74),
    ("trot", "Trots", 1, 5, 112, -10, .78),
    ("back", "Walks backwards", 1, 4.6, 118, -11, .78),
    ("side", "Steps sideways", 1, 4.8, 165, -14, .78),
    ("turn", "Turns on the spot", 1, 5.4, 125, -28, .8),
    ("balance", "Takes a push", 1, 5, 140, -14, .78),
    ("wave", "Waves", 0, 5.6, 152, -11, .72),
    ("shake", "Shakes hands", 0, 4.6, 146, -10, .72),
    ("sit", "Sits down", 0, 4.4, 108, -9, .74),
    ("bow", "Bows", 0, 4.4, 108, -9, .74),
    ("nod", "Nods", 0, 4.6, 112, -9, .74),
    ("look", "Looks around", 0, 5, 158, -22, .76),
    ("pee", "Lifts a leg", 0, 4.6, 42, -11, .74),
    ("lie", "Lies down", 0, 4.2, 116, -10, .74),
]


def names(out):
    from PIL import Image, ImageDraw, ImageFont

    def words(text, size, weight):
        f = ImageFont.truetype("/System/Library/Fonts/SFNS.ttf", size)
        f.set_variation_by_name(weight)
        box = f.getbbox(text)
        im = Image.new("L", (box[2] + 6, size + size // 2))
        ImageDraw.Draw(im).text((0, 0), text, 255, f)
        return np.array(im)
    d = {s[0]: words(s[1], 58, "Bold") for s in SCENES}
    d["note"] = words("Simulation of the clip-on robot", 24, "Medium")
    np.savez(out, **d)
    print(len(d), "labels ->", out)


def film(labels, writer, out, run="mg996c-v3", only=""):
    here = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(here))
    import evaluate as ev
    from envs import DT
    from strip import Stage, play
    ink, text = np.array([26, 23, 21.]), np.load(labels)
    stage = Stage(W, H)
    pipe = subprocess.Popen([writer, out, str(W), str(H), str(FPS), "3000000"], stdin=subprocess.PIPE)
    for skill, _, t0, t1, az, el, near in SCENES:
        if only and skill not in only.split(","):
            continue
        p = ev.load(run, skill, "best")
        q = play(skill, lambda o, p=p: p.policy_only(o))
        t1 = min(t1, (len(q) - 1.001) * DT)
        reach = np.arange(-20, 21) * DT  # the camera follows the middle of 0.8 s, so the body's own movement stays visible
        for k in range(round((t1 - t0) * FPS)):
            x = (t0 + k / FPS) / DT
            i, f = int(x), x % 1
            b = q[i] * (1 - f) + q[i + 1] * f
            b[3:7] /= np.linalg.norm(b[3:7])
            at = np.mean([q[int(np.clip(x + r / DT, 0, len(q) - 1)), :2] for r in reach], 0)
            im = stage.draw(b, close=near, at=at, eye=(az + 5 * (k / FPS - (t1 - t0) / 2) / 2, el)).astype(np.float32)[..., ::-1]
            for a, left, top, strong in ((text[skill], 64, H - 128, 1), (text["note"], 64, 48, .55)):
                h, w = a.shape
                m = a[..., None] / 255 * strong * (min(1, k / FPS / .25) if strong == 1 else 1)
                im[top:top + h, left:left + w] = im[top:top + h, left:left + w] * (1 - m) + ink * m
            pipe.stdin.write(np.dstack([im, np.full((H, W, 1), 255, np.float32)]).astype(np.uint8).tobytes())
        print(skill, round(t1 - t0, 1), "s", flush=True)
    pipe.stdin.close()
    sys.exit(pipe.wait())


if __name__ == "__main__":
    names(sys.argv[2]) if sys.argv[1] == "names" else film(*sys.argv[2:])
