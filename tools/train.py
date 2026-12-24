# SPDX-License-Identifier: GPL-3.0-only
"""Keep training experiments away from the firmware being assembled."""

from pathlib import Path
import shutil, subprocess, sys
from tempfile import mkdtemp

# Each run is independent. Explicit promotion prevents accidental changes to a calibrated build.
out = Path(mkdtemp(dir="build", prefix="training-")).resolve()
print(out, flush=True)
(out / "sim").mkdir()
for src in Path("sim").glob("*.py"):
    shutil.copy2(src, out / "sim")
shutil.copy2("sim/start.npy", out / "sim")
shutil.copytree("firmware/sarama", out / "firmware/sarama")
for cmd in [
    [
        *["train.py", "--iters", "48", "--pairs", "12", "--workers", "6", "--seed", "18"],
        *["--init", str(out / "sim/start.npy")],
    ],
    ["verify.py"],
    ["litert.py"],
]:
    subprocess.run([sys.executable, str(out / "sim" / cmd[0]), *cmd[1:]], cwd=out, check=True)

# Compare the reference run without changing the deployed weights.
for name in ("sim/policy.npy", "sim/policy.tflite", "firmware/sarama/weights.h"):
    print(
        name,
        (
            "matches release"
            if (out / name).read_bytes() == Path(name).read_bytes()
            else "candidate differs, review before promotion"
        ),
    )
