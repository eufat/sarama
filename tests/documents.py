# SPDX-License-Identifier: GPL-3.0-only
"""Guard drawing identity, form state, template scale and text layout."""

from pathlib import Path
import math, fitz

pdfs = list(Path("docs").glob("*.pdf"))
assert len(pdfs) == 4
for path in pdfs:
    doc = fitz.open(path)
    manual = path.stem == "sarama-assembly"
    assert doc.metadata["title"] == "sarama" and len(doc) == (32 if manual else 1)
    for n, page in enumerate(doc, 1):
        text = page.get_text()
        assert "sarama" in text and "r0.1" in text
        spans = [
            s
            for b in page.get_text("dict", flags=0)["blocks"]
            if b["type"] == 0
            for l in b["lines"]
            for s in l["spans"]
        ]
        for i, s in enumerate(spans):
            a = fitz.Rect(s["bbox"])
            assert page.rect.contains(a) and "\ufffd" not in s["text"], (path, n, s)
            assert len(set(s["color"].to_bytes(3, "big"))) == 1
            for v in spans[i + 1 :]:
                b = fitz.Rect(v["bbox"])
                assert (a & b).get_area() <= max(5, 0.2 * min(a.get_area(), b.get_area())), (
                    path,
                    n,
                    s["text"],
                    v["text"],
                )
        # Render even the vector-only sheets to catch broken resources.
        pix = page.get_pixmap(matrix=fitz.Matrix(0.5, 0.5))
        assert not pix.is_unicolor
        if not manual:
            continue
        widgets = list(page.widgets())
        assert len(widgets) == {13: 7, 27: 48}.get(n, 0)
        assert all(w.field_value in ("Off", None, "") for w in widgets)
        if n in (7, 23):
            sizes = [
                round(math.dist(e[1], e[2]) * 25.4 / 72, 3)
                for d in page.get_drawings()
                for e in d["items"]
                if e[0] == "l"
            ]
            assert sizes.count(50) == (2 if n == 7 else 1)
            assert {24, 70} <= set(sizes) if n == 7 else {62, 65} <= set(sizes)
    if manual:
        assert len(doc.get_toc()) == 32 and sum(len(p.get_links()) for p in doc) == 53
    print(path, len(doc), "sheets checked")
