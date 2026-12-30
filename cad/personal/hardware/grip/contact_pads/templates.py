"""1:1 cutting sheet: templates.svg and templates_letter.pdf (three Letter pages). A few seconds.

Page 1: outlines seen from the glove side, each with its height map and a cross at the hinge-pin centre.
Page 2: card gauges. Stand the finished pad on a table; the notch should just pass over it.
Page 3: the index wrap from wrap.py.
"""
import json

import numpy as np
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

from geometry import HERE

W, H = 215.9, 279.4
D = json.loads((HERE / "pads.json").read_text())
PADS = D["pads"]


def recipe(p):
    t = p["stock_mm"]
    return {1: "1 mm", 2: "2 mm", 3: "3 mm", 5: "3 + 2 mm"}[round(t)]


class Page:
    def __init__(self, c, n):
        self.c, self.s, self.n = c, [], n

    def path(self, q, close=True, width=0.25, dash=False, name=""):
        c = self.c
        d = c.beginPath()
        d.moveTo(q[0][0] * mm, (H - q[0][1]) * mm)
        for x, y in q[1:]:
            d.lineTo(x * mm, (H - y) * mm)
        if close:
            d.close()
        c.setLineWidth(width * mm)
        c.setDash(*(([1.2 * mm, 0.8 * mm], 0) if dash else ()))
        c.drawPath(d)
        self.s.append(f'<path {f"""id="{name}" """ if name else ""}d="M' + "L".join(f"{x:.3f} {y:.3f}" for x, y in q) + ("Z" if close else "")
                      + f'" fill="none" stroke="#000" stroke-width="{width}"' + (' stroke-dasharray="1.2 .8"' if dash else "") + "/>")

    def text(self, x, y, t, size=2.6, mid=False):
        self.c.setFont("Helvetica", size * mm)
        (self.c.drawCentredString if mid else self.c.drawString)(x * mm, (H - y) * mm, t)
        self.s.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}"' + (' text-anchor="middle"' if mid else "") + f">{t}</text>")

    def bar(self, x, y, up=False):
        q = [(x, y), (x, y - 100)] if up else [(x, y), (x + 100, y)]
        self.path(q, False, 0.3)
        for k in range(0, 101, 10):
            a, b = (x, y - k) if up else (x + k, y)
            e = 2 if k % 50 == 0 else 1.2
            self.path([(a - e, b), (a, b)] if up else [(a, b - e), (a, b)], False, 0.2)
        self.text(*((x - 9, y - 102) if up else (x + 102, y + 1)), "100 mm", 2.6)


def height(p, s, v):
    """Finished foam thickness from the two gauge profiles, for the printed height map."""
    a, l = p["across_gauge"], p["along_gauge"]
    ref = np.interp(a["at_v"], l["s"], l["crown_t"])
    return np.interp(s, a["s"], a["crown_t"]) + np.interp(v, l["s"], l["crown_t"]) - ref


def outlines(g):
    g.text(13, 13, "FINGER CONTACT PADS, RIGHT HAND: CUT OUTLINES 1:1", 3.8)
    for k, t in enumerate(("Print at 100 %. Both bars must read 100 mm within 0.5 mm. White closed-cell EVA foam. Cut on the line or just inside.",
                           "You see the glove side. Fingertip is up. Numbers are finished foam thickness in mm, left to right, 1.2 mm in from the tip end and the hand end.",
                           "Cross: centre of the hinge pin at the hand end of that link. Dashed line: middle of the taped face.",
                           "Thumb pads go on the side of the thumb that faces the index finger. The arrow points to the back of the thumb.")):
        g.text(13, 18.5 + 4.2 * k, t, 2.7)
    g.bar(13, 38)
    g.bar(207, 145, True)
    names = list(PADS)
    rows = [names[0:12:3], names[1:12:3], names[2:12:3], names[12:]]
    y = 50.0
    for row in rows:
        tall = max(PADS[n]["from_hinge_mm"][1] for n in row)
        base = y + tall + 7
        for i, n in enumerate(row):
            p = PADS[n]
            x = 32 + 46 * i
            q = np.array(p["outline_flat"])
            g.path([(x + u, base - v) for u, v in q[:-1]], name=n)
            g.path([(x, base), (x, base - p["from_hinge_mm"][0] + 1)], False, 0.12, True)
            g.path([(x - 2, base), (x + 2, base)], False, 0.15)
            g.path([(x, base - 2), (x, base + 2)], False, 0.15)
            v0, v1 = p["from_hinge_mm"]
            u0, u1 = q[:, 0].min(), q[:, 0].max()
            across = (u0 + 1.2, u1 - 1.2) if p["window"] else (u0 + 1.2, (u0 + u1) / 2, u1 - 1.2)
            g.text(x + 9, base - v1 + 1.5, n[4:].replace("_", " "), 2.6)
            for k, t in enumerate((f"stack {recipe(p)}", f"{v0:.1f} to {v1:.1f} from pin",
                                   "tip  " + " / ".join(f"{height(p, u, v1 - 1.2):.1f}" for u in across),
                                   "hand " + " / ".join(f"{height(p, u, v0 + 1.2):.1f}" for u in across))):
                g.text(x + 9, base - v1 + 5 + 3.2 * k, t, 2.2)
            if n.startswith("pad_thumb"):
                m = base - v0 - 3
                g.path([(x - 5, m), (x - 9, m)], False, 0.25)
                g.path([(x - 7.8, m - 1), (x - 9, m), (x - 7.8, m + 1)], False, 0.25)
                g.text(x - 8, m + 3.6, "back", 2.0, True)
        y = base + 3


def gauges(g):
    g.text(13, 13, "HEIGHT GAUGES 1:1, CUT FROM THIN CARD", 3.8)
    for k, t in enumerate(("Glue to card and cut out the notch. Stand the loose, finished pad on a flat table, tape side down.",
                           "ACROSS: fingertip end pointing away from you, same left and right as page 1. ALONG: fingertip end to the right.",
                           "The card should touch the table on both sides with the foam just brushing the notch. If it rocks, sand the pad.")):
        g.text(13, 18.5 + 4.2 * k, t, 2.7)
    g.bar(13, 34)
    for i, (n, p) in enumerate(PADS.items()):
        col, row = i % 2, i // 2
        x0, y0 = 13 + col * 97, 58 + row * 30
        g.text(x0, y0 - 14.5, n[4:].replace("_", " "), 2.6)
        for j, (kind, label) in enumerate((("across_gauge", "across"), ("along_gauge", "along"))):
            a = p[kind]
            s, t = np.array(a["s"]), np.maximum(np.array(a["t"]), 0.3)
            x = x0 + 5 + j * 42
            s = s - s[0] + x + 5 + (0 if j == 0 else 1)
            top = y0 - 11.5
            g.path([(x, y0), (s[0] - .15, y0), *[(a_, y0 - b_ - .1) for a_, b_ in zip(s, t)], (s[-1] + .15, y0), (s[-1] + 5, y0), (s[-1] + 5, top), (x, top)],
                   name=f"{n}_{label}")
            g.text((x + s[-1] + 5) / 2, y0 - 7.2, label + (f" at {a['at_v']:.1f}" if j == 0 else ""), 2.2, True)


def wrap(g):
    w = json.loads((HERE / "wrap.json").read_text())
    q = np.array(w["outline"])
    y0, y1 = w["from_hinge_mm"]
    g.text(13, 13, "INDEX WRAP WITH PAD WINDOW 1:1", 3.8)
    for k, t in enumerate(("Replaces wrap_index on the glove card. Keep that card's thumb wrap and both patches.",
                           f"Cut one from {w['sheet_mm']:.0f} mm soft white foam. You see the glove side. Fingertip is up.",
                           f"Lower edge sits {y0:.0f} mm from the knuckle pin, upper edge {y1:.0f} mm. The seam stays open over the clamp screw.",
                           "The window goes round the index proximal pad on the palm side. Tape both arms down.")):
        g.text(13, 18.5 + 4.2 * k, t, 2.7)
    g.bar(13, 38)
    g.path([(45 + x, 75 - y) for x, y in q], name="wrap_index")
    g.text(45 + (q[3, 0] + q[4, 0]) / 2 - 5.5, 75 - 14, "pad here", 2.0, True)
    g.text(45, 80, "hand end", 2.2, True)


def main():
    c = canvas.Canvas(str(HERE / "templates_letter.pdf"), pagesize=(W * mm, H * mm), invariant=1)
    c.setTitle("Finger contact pads, 1:1")
    body = []
    for k, f in enumerate((outlines, gauges, wrap)):
        g = Page(c, k)
        f(g)
        c.showPage()
        body.append(f'<g transform="translate({k * W} 0)">' + "\n".join(g.s) + "</g>")
    c.save()
    (HERE / "templates.svg").write_text(f'<svg xmlns="http://www.w3.org/2000/svg" width="{3 * W}mm" height="{H}mm" viewBox="0 0 {3 * W} {H}" '
                                        f'font-family="Helvetica,Arial,sans-serif"><rect width="{3 * W}" height="{H}" fill="#fff"/>\n' + "\n".join(body) + "\n</svg>\n")


if __name__ == "__main__":
    main()
