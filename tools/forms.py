# SPDX-License-Identifier: GPL-3.0-only
import fitz, json, os

# Exercise every widget on a disposable copy. The distributed file stays blank.
out = "docs/sarama-assembly.pdf"
D = fitz.open("build/pages.pdf")
D.set_metadata(
    {
        **D.metadata,
        "title": "sarama",
        "author": "sarama engineering",
        "subject": "3D printing, electronics, assembly and commissioning",
    }
)


def field(p, rect, key, label, check=False):
    w = fitz.Widget()
    w.field_name = key
    w.field_label = label
    w.rect = fitz.Rect(rect)
    w.field_type = fitz.PDF_WIDGET_TYPE_CHECKBOX if check else fitz.PDF_WIDGET_TYPE_TEXT
    w.text_font = "Helv"
    w.text_color = (0, 0, 0)
    w.text_fontsize = 10
    w.border_width = 0
    if not check:
        w.text_maxlen = 7
    p.add_widget(w)


# manual.py records each blank where it draws the box around it.
records = json.load(open("build/fields.json"))
for n in sorted({f["page"] for f in records}):
    p = D[n - 1]
    for f in records:
        if f["page"] == n:
            field(p, f["rect"], f["key"], f["label"], f["check"])
D.save(out, garbage=4, deflate=True)
D.close()
D = fitz.open(out)
assert len(D) == 16
for p in D:
    assert abs(p.rect.width - 595.276) < 0.01 and abs(p.rect.height - 841.89) < 0.01
    assert all(l["kind"] == fitz.LINK_URI or 0 <= int(l["page"]) <= 16 for l in p.get_links())
for j in [6, 13]:
    p = D[j]
    ws = list(p.widgets())
    assert len(ws) == (7 if j == 6 else 48)
    for w in ws:
        assert int(D.xref_get_key(w.xref, "F")[1]) & 4
        if w.field_type == fitz.PDF_WIDGET_TYPE_CHECKBOX:
            w.field_value = w.on_state()
        elif "sign" in w.field_name:
            w.field_value = "+"
        elif "mid" in w.field_name:
            w.field_value = "1500"
        elif "scale" in w.field_name:
            w.field_value = "10.2"
        else:
            w.field_value = "5.03"
        w.update()
    p = D.reload_page(p)
    p.get_pixmap(matrix=fitz.Matrix(1.13, 1.13)).save("build/w" + str(j + 1) + ".jpg")
D.save("build/check-forms.pdf")
test = fitz.open("build/check-forms.pdf")
assert all(w.field_value not in ["", "Off", None] for p in test for w in p.widgets())
assert all(w.field_value in ["", "Off", None] for p in fitz.open(out) for w in p.widgets())
print("55 fields, filled copy and blank original verified. Size", os.stat(out).st_size)
