# SPDX-License-Identifier: GPL-3.0-only
import fitz, os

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


p = D[12]
for i in range(7):
    x = 31 + i * 77 + 17
    field(p, (x, 710, x + 48, 727), "rail_" + str(i + 1), f"No-load voltage V{i+1} in volts")
p = D[26]
for i in range(12):
    y = 209 + 24 * i
    for k, x in enumerate((282, 356, 433, 513)):
        name = ["sign", "mid", "scale", "passed"][k]
        title = [
            "Final sign (+ or -)",
            "Midpoint in microseconds",
            "Microseconds per degree",
            "Calibration checked",
        ][k]
        rect = (x, y, x + 46, y + 16) if k < 3 else (x, y + 5, x + 10, y + 15)
        field(p, rect, "J" + str(i + 10) + "_" + name, f"J{i+10} {title}", k == 3)
D.save(out, garbage=4, deflate=True)
D.close()
D = fitz.open(out)
assert len(D) == 32
for p in D:
    assert abs(p.rect.width - 595.276) < 0.01 and abs(p.rect.height - 841.89) < 0.01
    assert all(l["kind"] == fitz.LINK_URI or 1 <= int(l["page"]) <= 32 for l in p.get_links())
for j in [12, 26]:
    p = D[j]
    ws = list(p.widgets())
    assert len(ws) == (7 if j == 12 else 48)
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
