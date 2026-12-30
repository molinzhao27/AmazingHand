"""Two Letter pages at 100 %: the test card, and the foam cutting templates with a glove-measuring guide.

    python card.py      # a second. Reads fillers.json, cuff.json and report.json. Writes test_card.pdf and readings.csv
"""
import csv
import json
import math
from pathlib import Path

from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

import slip

HERE = Path(__file__).resolve().parent
W, H = 215.9, 279.4


def rows():
    """The blank readings file, in the order to do it."""
    out = []
    for c in slip.CONDITIONS:
        out += [{"test": "slip", "condition": c}] * slip.MIN_PULLS
    for kind in ("linepull", "return"):
        out += [{"test": kind, "item": n, "power": "off"} for n in slip.FINGERS for _ in range(slip.REPEATS)]
    for c in slip.CONDITIONS:
        out += [{"test": "hold", "condition": c, "load_g": g, "power": "off"} for g in slip.STEPS for _ in range(slip.REPEATS)]
        out += [{"test": "margin", "condition": c, "load_g": slip.MASS, "power": "off"}] * slip.REPEATS
    return out


class Page:
    def __init__(self, c):
        self.c = c

    def text(self, x, y, t, size=3.0, bold=False):
        self.c.setFont("Helvetica-Bold" if bold else "Helvetica", size * mm)
        self.c.drawString(x * mm, (H - y) * mm, t)

    def line(self, x0, y0, x1, y1, w=0.2):
        self.c.setLineWidth(w * mm)
        self.c.line(x0 * mm, (H - y0) * mm, x1 * mm, (H - y1) * mm)

    def poly(self, pts, w=0.3):
        p = self.c.beginPath()
        p.moveTo(pts[0][0] * mm, (H - pts[0][1]) * mm)
        for x, y in pts[1:]:
            p.lineTo(x * mm, (H - y) * mm)
        p.close()
        self.c.setLineWidth(w * mm)
        self.c.drawPath(p)

    def ruler(self, x, y, length=100, step=1):
        self.line(x, y, x + length, y, 0.3)
        for i in range(0, length + 1, step):
            t = 4 if i % 10 == 0 else 3 if i % 5 == 0 else 1.8
            self.line(x + i, y, x + i, y - t, 0.12)
            if i % 10 == 0:
                self.text(x + i - 1.2, y - 4.8, str(i), 2.2)

    def table(self, x, y, heads, widths, body, row=6.0):
        xs = [x]
        for w in widths:
            xs.append(xs[-1] + w)
        for i, r in enumerate([heads, *body]):
            for a, t in zip(xs, r):
                self.text(a + 1, y + (i + 0.7) * row, str(t), 2.5, i == 0)
        for i in range(len(body) + 2):
            self.line(xs[0], y + i * row, xs[-1], y + i * row, 0.12)
        for a in xs:
            self.line(a, y, a, y + (len(body) + 1) * row, 0.12)
        return y + (len(body) + 1) * row


def front(p):
    w = slip.MASS / 1000 * slip.G
    p.text(13, 14, "WHITE GLOVE TEST CARD", 5, True)
    p.text(13, 19.5, "Motors unplugged for every line on this page. Pull the lines by hand and lock them off at the bench. Eye protection on.", 2.7)
    p.text(13, 23.5, "Stop at the first failure. Copy readings into readings.csv, then run: python slip.py readings.csv", 2.7)
    p.text(13, 27.5, "Glove brand / lot / size __________________________   film, one wall ________ mm   date __________   foam: yes / no", 2.7)
    y = 34
    p.text(13, y, "1  Slip on a flat strip of the real bottle wall", 3.4, True)
    for i, t in enumerate((
            "Tape the strip down. Stretch glove film over a flat block with 2 mm foam under it, textured side out. Block + weight about 200 g = 2 N.",
            "Pull level with a luggage scale, slowly. Write the highest reading before it moves. Five pulls dry, then five damp.",
            "Damp = one spray of water, one wipe. Mark the film edge on the block. Moved against the block: 'inside'. Moved on the strip: 'outside'.")):
        p.text(13, y + 4 + 3.6 * i, t, 2.5)
    y = p.table(13, y + 13.5, ["pull", "1", "2", "3", "4", "5", "slid where"], [38, 21, 21, 21, 21, 21, 45],
                [["dry: weight N / pull N"] + [""] * 6, ["damp: weight N / pull N"] + [""] * 6], 7) + 6
    p.text(13, y, f"2  Travel and return: 20 slow bends first. Limits: +{slip.PULL_LIMIT:g} N, +{slip.RETURN_LIMIT:g} mm, no film caught", 3.4, True)
    p.text(13, y + 4, "Bend-line pull that just holds the bottle pose, bare then gloved. Then release and measure fingertip distance from its straight mark.", 2.5)
    y = p.table(13, y + 6, ["digit", "pull bare, N (x3)", "pull gloved, N (x3)", "gap bare, mm (x3)", "gap gloved, mm (x3)", "film caught?"],
                [20, 35, 35, 35, 35, 28], [[n] + [""] * 5 for n in slip.FINGERS], 6.5) + 6
    p.text(13, y, f"3  Unpowered bottle holds: {slip.HOLD} s each, three in a row, slide {slip.SLIDE_LIMIT:g} mm or less", 3.4, True)
    for i, t in enumerate((
            "Capped plastic bottle, 65 mm. Catch first: padded tray no more than 20 mm below it, plus a loose cord loop round the neck tied to the stand.",
            "Line on the bottle at the top edge of the index finger. Time 30 s with nothing touching the bottle. Measure how far the line dropped.",
            "Next load only after three passes in a row. Damp only after dry. Never hold it over electronics or the servo board.")):
        p.text(13, y + 4 + 3.6 * i, t, 2.5)
    y = p.table(13, y + 13.5, ["load", "dry 1", "dry 2", "dry 3", "damp 1", "damp 2", "damp 3"], [38, 25, 25, 25, 25, 25, 25],
                [[f"{g} g  slide mm"] + [""] * 6 for g in slip.STEPS], 7) + 6
    p.text(13, y, f"4  Margin: with {slip.MASS} g held and the catch in place, pull down with the scale until it slips", 3.4, True)
    p.text(13, y + 4, f"Bottle weight is {w:.1f} N. Pass = {(slip.MARGIN - 1) * w:.1f} N or more extra, three times. That is {slip.MARGIN:g} times the weight in total.", 2.5)
    p.table(13, y + 6, ["extra pull, N", "1", "2", "3"], [38, 30, 30, 30], [["dry", "", "", ""], ["damp", "", "", ""]], 6.5)
    p.text(13, 272, "Limits in 2 and 3 are working values. Passing says this glove held this bottle here. It is not a load rating.", 2.5)


def back(p, fill, cuff, fit):
    p.text(13, 14, "FOAM TEMPLATES AND GLOVE SIZE CHECK", 5, True)
    p.text(13, 19.5, "Print at 100 %. The ruler must read 100 mm within 0.5 mm. Cut all four pieces from 2 mm soft white closed-cell foam (craft EVA).", 2.7)
    p.ruler(13, 33)
    p.text(118, 33, "Also use it to read slide and return.", 2.5)
    x, y = 13, 48
    for n in ("wrap_index", "wrap_thumb"):
        o = fill[n]["outline"]
        x0, h = min(q[0] for q in o), max(q[1] for q in o)
        p.poly([(x + q[0] - x0, y + h - q[1]) for q in o])
        p.text(x, y - 2, f"{n.replace('_', ' ').upper()}  fingertip end up", 2.8, True)
        a, b = fill[n]["from_hinge_mm"]
        p.text(x, y + h + 4, f"{a:.1f} to {b:.1f} mm from the knuckle pin", 2.4)
        p.text(x, y + h + 7.4, "seam open over the clamp screw", 2.4)
        x += 68
    y = 92
    for i, n in enumerate(("patch_nuts", "patch_heads")):
        o = fill[n]["outline"]
        x = 13 + 68 * i
        x0, y1 = min(q[0] for q in o), max(q[1] for q in o)
        p.text(x, y - 2, n.replace("_", " ").upper(), 2.8, True)
        p.poly([(x + q[0] - x0, y + y1 - q[1]) for q in o])
        for hx, hy, r in fill[n]["holes"]:
            p.poly([(x + hx - x0 + r * math.cos(t / 24 * math.pi), y + y1 - hy + r * math.sin(t / 24 * math.pi)) for t in range(48)], 0.2)
        p.text(x, y + 12, ("back" if i == 0 else "palm side") + " of the thumb base", 2.4)
    y = 116
    p.text(13, y, "Measure the glove lying flat, unstretched, before you put it on", 3.4, True)
    p.text(13, y + 4, "Mid finger = halfway from its crotch to the middle joint. Tip = 12 mm from the end. Outside both ranges: try the next size.", 2.5)
    m = fit["measure_on_glove"]
    y = p.table(13, y + 6, ["digit", "mid width, mm", "yours", "tip width, mm", "yours", "finger at least, mm", "yours"], [22, 31, 20, 31, 20, 36, 20],
                [[n, "{:.0f} to {:.0f}".format(*v["flat_width_mid_finger"]), "", "{:.0f} to {:.0f}".format(*v["flat_width_tip"]), "",
                  f"{v['shortest_finger_mm']:.0f}", ""] for n, v in m.items()], 6.5)
    k = fit["hand_girth"]["knuckles_no_thumb"]
    p.text(13, y + 5, f"Across the palm: {k / 2 / 1.15:.0f} to {k / 2:.0f} mm flat. The bare hand is {k:.0f} mm round the knuckles without the thumb.", 2.7)
    y += 14
    p.text(13, y, "Wrist, at actual size, seen from behind", 3.4, True)
    from cuff import FOLD, heel
    cx, cz = 45, y + 20
    p.poly([(cx + a, cz - b) for a, b in list(heel().exterior.coords)[:-1]])
    for r in cuff["exits"].values():
        a, b = r["xz_mm"]
        p.poly([(cx + a + 1.3 * math.cos(t / 8 * math.pi), cz - b + 1.3 * math.sin(t / 8 * math.pi)) for t in range(16)], 0.15)
    lo, hi = cuff["band_loop_unstretched_mm"]
    for i, t in enumerate((
            f"Hem and band stay on this solid block, {FOLD:g} to {cuff['band_y'][1]:g} mm from the wrist face.",
            "Nothing white goes over, between or behind the line exits.",
            f"Band: 5 to 6 mm wide, loop {lo} to {hi} mm unstretched.",
            f"About {cuff['hem_mm']:.0f} mm of glove is left over. Roll it outward for the first fit.",
            f"Exits checked: {cuff['exits_checked']} of {cuff['exits_wanted']}. The others need the same rule.")):
        p.text(84, y + 9 + 4.6 * i, t, 2.7)


def main():
    read = lambda n: json.loads((HERE / n).read_text())  # noqa: E731
    c = canvas.Canvas(str(HERE / "test_card.pdf"), pagesize=(W * mm, H * mm), invariant=1)
    c.setTitle("White glove test card and foam templates, 1:1")
    front(Page(c))
    c.showPage()
    back(Page(c), read("fillers.json"), read("cuff.json"), read("report.json"))
    c.save()
    blank = HERE / "readings.csv"
    with open(blank, "w", newline="") as f:
        w = csv.DictWriter(f, slip.FIELDS, lineterminator="\n")
        w.writeheader()
        w.writerows(rows())


if __name__ == "__main__":
    main()
