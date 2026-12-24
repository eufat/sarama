# SPDX-License-Identifier: GPL-3.0-only
"""Package release files by path. No version-control checkout required."""

from pathlib import Path
import hashlib, zipfile

root = Path(__file__).resolve().parents[1]
dst = root / "build" / "sarama-r0.1.zip"
dst.parent.mkdir(exist_ok=True)
files = []
# Do not archive a developer's environment, training runs, local config or build products.
for name in [
    ".gitignore",
    "LICENSE",
    "README.md",
    "AGENTS.md",
    "Makefile",
    "requirements.lock",
    "requirements.txt",
    "assembly",
    "cad",
    "docs",
    "electronics",
    "firmware",
    "models",
    "print",
    "reports",
    "sim",
    "tests",
    "tools",
    "viewer",
]:
    base = root / name
    assert base.exists(), name
    for p in ([base] if base.is_file() else base.rglob("*")):
        rel = p.relative_to(root)
        if rel != Path(".gitignore") and any(
            a.startswith(".") or a == "__pycache__" or a.endswith("-backups") for a in rel.parts
        ):
            continue
        # Fetched ESP-IDF components and the generated camera config
        if "managed_components" in rel.parts or p.name == "sdkconfig.vision":
            continue
        if p.name.endswith(("~", ".bak", ".pyc", ".kicad_prl", ".lck", ".log", ".tmp")):
            continue
        assert not p.is_symlink(), rel
        if p.is_file():
            files.append(rel)


def digest(p):
    return hashlib.sha256((root / p).read_bytes()).hexdigest()


manifest = "".join(f"{digest(p)}  {p.as_posix()}\n" for p in sorted(files))
with zipfile.ZipFile(dst, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=8) as z:
    for p in sorted(files + [Path("SHA256SUMS")]):
        # Normalize member dates and permissions. The source CAD and PDF tools may embed dates.
        info = zipfile.ZipInfo("sarama/" + p.as_posix(), (1980, 1, 1, 0, 0, 0))
        info.external_attr = 0o100644 << 16
        z.writestr(
            info,
            manifest.encode() if p.name == "SHA256SUMS" else (root / p).read_bytes(),
            compress_type=zipfile.ZIP_DEFLATED,
            compresslevel=8,
        )
with zipfile.ZipFile(dst) as z:
    assert all(
        n.startswith("sarama/")
        and not {".git", "build", ".venv", ".pio", "__pycache__", ".."}.intersection(Path(n).parts)
        for n in z.namelist()
    )
    assert z.testzip() is None and len(z.namelist()) == len(files) + 1
print(dst.name, len(files), "files plus manifest")
