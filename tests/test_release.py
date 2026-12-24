# SPDX-License-Identifier: GPL-3.0-only
"""Cross-check independent release artifacts without connecting a robot."""

from pathlib import Path
import csv, json, re, unittest, zipfile, xml.etree.ElementTree as ET
from collections import Counter

ROOT = Path(__file__).resolve().parents[1]


def table(p):
    with (ROOT / p).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def data(p):
    return json.loads((ROOT / p).read_text())


class Release(unittest.TestCase):
    def test_servo_contract(self):
        code = re.sub(r"\s+", "", (ROOT / "firmware/sarama/sarama.ino").read_text())
        for flag in ("CALIBRATED", "TINY_HOP"):
            self.assertIn(flag + "=false;", code)

        def values(name):
            return [float(s) for s in re.search(name + r"\[\]=\{([^}]+)", code)[1].split(",")]

        servo = table("assembly/Servo-map.csv")
        wires = table("assembly/Servo-wiring.csv")
        blank = table("assembly/Calibration-worksheet.csv")
        board = data("electronics/Main.json")["parts"]
        axes = data("cad/axes.json")
        self.assertEqual([len(a) for a in [servo, wires, blank]], [12] * 3)
        for i, (s, w, c) in enumerate(zip(servo, wires, blank)):
            ref = "J" + str(i + 10)
            j = ("FL", "FR", "RL", "RR")[i // 3] + "AHK"[i % 3]
            self.assertEqual(w["Ref"], ref)
            self.assertEqual(j, w["Joint"])
            self.assertEqual(j, s["corner"] + s["axis"])
            self.assertEqual(j, c["Leg"] + c["Joint"])
            for rec in (s, w, c):
                self.assertEqual(rec.get("key", rec.get("Key")), "0123456789AB"[i])
                self.assertEqual(int(rec.get("channel", rec.get("PCA9685 channel"))), values("channel")[i])
            self.assertEqual(values("signum")[i], int(s["assumed_sign"]))
            self.assertEqual(values("mid")[i], 1500)
            self.assertEqual(values("scaleUS")[i], 10)
            p = board[ref]["pads"]
            self.assertEqual([a[2] for a in p], ["S" + w["Key"], "V" + s["rail"], "GND"])
            self.assertEqual(w["6V rail"], s["rail"])
            # Signal pins face the board centre, so the left legs run toward -y.
            self.assertEqual(p[0][1] < p[2][1], j[1] == "R")
            for k, x in zip("XYZ", axes[j[:2]][j[2]][0]):
                self.assertAlmostEqual(x, float(s["horn_" + k + "_mm"]), delta=0.002)

    def test_production_archives(self):
        for name, count in [("Main", 9), ("Nose", 8)]:
            with zipfile.ZipFile(ROOT / f"electronics/fab/sarama-r0.1-{name}-PCBWay.zip") as z:
                self.assertIsNone(z.testzip())
                self.assertEqual(len(z.namelist()), count)
                for p in z.namelist():
                    self.assertEqual(Path(p).name, p)
                    self.assertTrue(p.startswith("sarama-" + name))
                    self.assertIn(
                        Path(p).suffix,
                        {".gbl", ".gtl", ".gbs", ".gts", ".gbo", ".gto", ".gm1", ".drl"},
                    )

    def test_plates(self):
        expected = data("cad/print-check.json")
        self.assertEqual(sum(v[0] for v in expected.values()), 24)
        parts = Counter()
        for p in (ROOT / "print").glob("*.3mf"):
            with zipfile.ZipFile(p) as z:
                model = ET.fromstring(z.read("3D/3dmodel.model"))
                self.assertEqual(model.get("unit"), "millimeter")
                items = {i.get("id"): i.get("name") for i in model.findall(".//{*}object")}
                parts.update(items[t.get("objectid")] for t in model.findall(".//{*}item"))
        self.assertEqual(parts, Counter({k: max(1, v[0]) for k, v in expected.items()}))
        self.assertEqual(set(parts), {p.stem for p in (ROOT / "print").glob("*.stl")})

    def test_motion_record(self):
        self.assertEqual(len(table("reports/trials.csv")), 648)
        poses = table("reports/clearance.csv")
        self.assertEqual(len({(p["Leg"], p["A"], p["H"], p["K"]) for p in poses}), 1372)
        self.assertTrue(all(float(p["min gap"]) > 0 and float(p["PCB gap"]) > 0 for p in poses))
        self.assertEqual(
            (ROOT / "reports/replay.txt").read_text().count("first hit by pair {}"), 12
        )

    def test_viewer(self):
        g = data("cad/groups.json")
        steps = data("viewer/steps.json")
        self.assertEqual(len(steps), 12)
        for step in steps:
            self.assertLessEqual(step["labs"].keys(), step["parts"].keys())
            self.assertLessEqual(step["parts"].keys(), g.keys())
        html = (ROOT / "viewer/sarama.html").read_text()
        self.assertIn((ROOT / "viewer/steps.json").read_text(), html)
        for key in ("PARTDATA", "STEPDATA", "FRAMESET"):
            self.assertNotIn(key, html)

    def test_fabrication_budget(self):
        t = table("assembly/Indonesia-budget.csv")
        self.assertEqual(sum(int(x["IDR line"]) for x in t[:-1]), int(t[-1]["IDR line"]))


if __name__ == "__main__":
    unittest.main()
