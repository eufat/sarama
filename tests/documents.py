# SPDX-License-Identifier: GPL-3.0-only
"""Guard drawing identity, form state, template scale and text layout."""

from pathlib import Path
import math, re, fitz

pdfs = list(Path("docs").glob("*.pdf"))
assert len(pdfs) == 4
for path in pdfs:
    doc = fitz.open(path)
    manual = path.stem == "sarama-assembly"
    assert doc.metadata["title"] == "sarama" and len(doc) == (16 if manual else 1)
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
        assert len(widgets) == {7: 7, 14: 48}.get(n, 0)
        assert all(w.field_value in ("Off", None, "") for w in widgets)
        if n in (4, 12):
            sizes = [
                round(math.dist(e[1], e[2]) * 25.4 / 72, 3)
                for d in page.get_drawings()
                for e in d["items"]
                if e[0] == "l"
            ]
            assert sizes.count(50) == (2 if n == 4 else 1)
            assert {36.6, 54.6} <= set(sizes) if n == 4 else {74.4, 78} <= set(sizes)
    if manual:
        # Every sheet and every panel has a bookmark. Every link lands on the panel it names.
        toc = doc.get_toc(simple=False)
        sheets = [t for t in toc if t[0] == 1]
        assert [t[2] for t in sheets] == list(range(1, 17))
        panels = {t[1].split()[0]: t for t in toc if t[0] == 2}
        assert len(panels) == len(toc) - 16 and {int(k.split(".")[0]) for k in panels} == set(
            range(1, 17)
        )
        refs = 0
        for n, page in enumerate(doc, 1):
            for l in page.get_links():
                if l["kind"] == fitz.LINK_URI:
                    assert l["uri"].startswith("https://")
                    continue
                # PyMuPDF gives whole-page targets as one-based text and points as zero-based integers.
                to = int(l["page"]) if isinstance(l["page"], str) else l["page"] + 1
                words = page.get_textbox(l["from"]).split()
                m = re.search(r"\d+\.\d$", " ".join(words))
                if m:
                    assert to == panels[m[0]][2], (n, m[0], l)
                    refs += 1
                elif n == 1 and re.fullmatch(r"\d\d", words[0]):
                    assert to == int(words[0]), (words, l)
                else:
                    assert to == 1 and "INDEX" in words, (n, words, l)
        assert refs >= 40
    print(path, len(doc), "sheets checked")
