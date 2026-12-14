# SPDX-License-Identifier: GPL-3.0-only
"""Fail closed on ERC, DRC or schematic parity. Export clean CAM directories only."""

from pathlib import Path
import os, subprocess, tempfile, zipfile, sys

root = Path(__file__).resolve().parents[1]
os.chdir(root)


def cli(*args):
    subprocess.run(["kicad-cli", *args], check=True)


for name in ("Main", "Nose"):
    stem = "sarama-" + name
    src = Path("electronics") / name / stem
    pcb = src.with_suffix(".kicad_pcb")
    sch = src.with_suffix(".kicad_sch")
    cli(
        "sch",
        "erc",
        "--severity-all",
        "--exit-code-violations",
        "-o",
        f"reports/{name}-ERC.txt",
        sch,
    )
    cli(
        "pcb",
        "drc",
        "--refill-zones",
        "--all-track-errors",
        "--schematic-parity",
        "--severity-all",
        "--exit-code-violations",
        "-o",
        f"reports/{name}-DRC.txt",
        pcb,
    )
    if "--check" in sys.argv:
        continue
    # Refill in a temporary project to avoid modifying checked-in routing.
    import shutil

    with tempfile.TemporaryDirectory() as work:
        base = Path(work)
        dest = base / name
        shutil.copytree(pcb.parent, dest)
        pcb = dest / pcb.name
        cli(
            "pcb",
            "drc",
            "--refill-zones",
            "--save-board",
            "--exit-code-violations",
            "-o",
            base / "refill.txt",
            pcb,
        )
        cam = base / "cam"
        cam.mkdir()
        for layers, target in [
            ("F.Cu,B.Cu,F.Mask,B.Mask,F.Silkscreen,B.Silkscreen,Edge.Cuts", cam),
            ("F.Paste", base),
        ]:
            cli(
                "pcb",
                "export",
                "gerbers",
                "--layers",
                layers,
                "--no-x2",
                "--no-netlist",
                "--subtract-soldermask",
                "-o",
                str(target) + "/",
                pcb,
            )
        cli(
            "pcb",
            "export",
            "drill",
            "--excellon-separate-th",
            "--excellon-units",
            "mm",
            "-o",
            str(cam) + "/",
            pcb,
        )
        shutil.copyfile(next(base.glob("*.gtp")), Path("assembly") / name / (stem + "-F_Paste.gtp"))
        art = sorted(
            p
            for p in cam.iterdir()
            if p.suffix in {".gtl", ".gbl", ".gts", ".gbs", ".gto", ".gbo", ".gm1", ".drl"}
            and not (name == "Nose" and "NPTH" in p.name)
        )
        assert len(art) == (9 if name == "Main" else 8), art
        with zipfile.ZipFile(
            f"electronics/fab/sarama-r0.1-{name}-PCBWay.zip", "w", zipfile.ZIP_DEFLATED
        ) as z:
            for p in art:
                z.write(p, p.name)
