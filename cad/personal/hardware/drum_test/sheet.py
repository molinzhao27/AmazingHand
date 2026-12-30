"""1:1 paper dials and a line scale for the unpowered stroke check. Letter paper, print at 100 %.

Run:  python sheet.py      writes sheet.pdf (needs report.json from check.py)
"""

import json
import sys
from math import atan2, cos, degrees, radians, sin
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import letter
from reportlab.lib.units import mm
from reportlab.pdfgen.canvas import Canvas

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "desk"))
import rack as R  # noqa: E402

REP = json.loads((HERE / "report.json").read_text())
INK, GREY, OK, STOP = (HexColor(c) for c in ("#1d2528", "#7d888c", "#2f9c95", "#c8452d"))
OUTER, TAB_W, TAB_Y = 12.1, 17.0, R.BAR_Y - 0.1  # clears the keeper screw heads, tab squares on the bar
HOLE = {"flex": 9.25, "side": 5.75}  # just outside the drum's rim, 9.0 and 5.5
NAME = {"flex": "Bend drum", "side": "Side drum"}
W, H = letter[0] / mm, letter[1] / mm


def spot(cx, cy, r, w, k=1.0):
    """Point at wrap angle w. Zero is the exit side (+x); W grows clockwise seen from above, so the knot is at -W."""
    return (cx + k * r * cos(radians(-w))) * mm, (cy + k * r * sin(radians(-w))) * mm


def arc(c, cx, cy, r, a, b, k):
    p = c.beginPath()
    p.moveTo(*spot(cx, cy, r, a, k))
    for i in range(1, 121):
        p.lineTo(*spot(cx, cy, r, a + (b - a) * i / 120, k))
    c.drawPath(p)


def text(c, x, y, s, size=9, color=INK, font="Helvetica", align="l"):
    c.setFont(font, size)
    c.setFillColor(color)
    {"l": c.drawString, "c": c.drawCentredString, "r": c.drawRightString}[align](x * mm, y * mm, s)


def dial(c, cx, cy, kind, k=1.0):
    lo, hi = REP[kind]["recommended_wrap_deg"]
    mid, hole = REP[kind]["middle_deg"], HOLE[kind]
    c.setStrokeColor(INK)
    c.setLineWidth(0.35)
    p = c.beginPath()  # ring with the squaring tab
    x0, y0 = TAB_W / 2, (OUTER ** 2 - TAB_W ** 2 / 4) ** 0.5
    a0 = degrees(atan2(y0, x0))
    p.moveTo((cx + k * x0) * mm, (cy + k * y0) * mm)
    p.lineTo((cx + k * x0) * mm, (cy + k * TAB_Y) * mm)
    p.lineTo((cx - k * x0) * mm, (cy + k * TAB_Y) * mm)
    p.lineTo((cx - k * x0) * mm, (cy + k * y0) * mm)
    p.arcTo((cx - k * OUTER) * mm, (cy - k * OUTER) * mm, (cx + k * OUTER) * mm, (cy + k * OUTER) * mm, 180 - a0, 180 + 2 * a0)
    c.drawPath(p)
    c.circle(cx * mm, cy * mm, k * hole * mm)
    c.setStrokeColor(OK)
    c.setLineWidth(0.5 * k * mm)
    arc(c, cx, cy, hole + 0.45, lo, hi, k)
    for w in range(0, 360, 5):
        c.setStrokeColor(INK if lo <= w <= hi else GREY)
        c.setLineWidth(0.12 * k * mm)
        c.line(*spot(cx, cy, hole + 0.1, w, k), *spot(cx, cy, hole + (1.3 if w % 10 == 0 else 0.9), w, k))
    for w in (lo, hi, mid):
        c.setStrokeColor(INK if w == mid else STOP)
        c.setLineWidth(0.25 * k * mm)
        for a, b in ((hole, min(hole + 1.3, OUTER)), (hole + 3.0, OUTER)) if kind == "side" else ((hole, OUTER),):
            c.line(*spot(cx, cy, a, w, k), *spot(cx, cy, b, w, k))  # broken where it would cross a number
    for w in range(0, 360, 30):  # numbers follow the ring, read from outside the lower half
        up = w % 360 > 180 or w == 0
        c.saveState()
        c.translate(*spot(cx, cy, hole + (1.55 if up else 2.55), w, k))
        c.rotate(-w - 90 if up else 90 - w)
        c.setFont("Helvetica", 1.35 * k * mm)
        c.setFillColor(INK)
        c.drawCentredString(0, 0, str(w))
        c.restoreState()


def scale(c, x, y, length, title):
    c.setStrokeColor(INK)
    c.setLineWidth(0.35)
    c.rect(x * mm, y * mm, (length + 10) * mm, 12 * mm)
    for i in range(length + 1):
        c.setLineWidth(0.3)
        c.line((x + 5 + i) * mm, (y + 12) * mm, (x + 5 + i) * mm, (y + (6.5 if i % 10 == 0 else 8 if i % 5 == 0 else 9.5)) * mm)
        if i % 10 == 0:
            text(c, x + 5 + i, y + 3.4, str(i), 7, align="c")
    text(c, x + length + 9, y + 1, title, 5.5, GREY, align="r")


def main():
    c = Canvas(str(HERE / "sheet.pdf"), pagesize=letter, invariant=1)
    c.setTitle("Drum stroke check, 1:1")
    lo, hi = REP["flex"]["recommended_wrap_deg"]
    slo, shi = REP["side"]["recommended_wrap_deg"]
    head = R.PITCH / 2, 6.0, 2.75  # nearest keeper screw: x, y, head radius
    assert OUTER < (head[0] ** 2 + head[1] ** 2) ** 0.5 - head[2] and TAB_W / 2 < head[0] - head[2] and TAB_Y < R.BAR_Y
    pick = REP["middle_flex"]["options"]["+-1430"]
    text(c, 18, H - 20, "Drum stroke check, no servo and no power", 15, font="Helvetica-Bold")
    text(c, 18, H - 26, "Print at 100 %. Both bars must measure 100.0 mm, or the dials and scale are wrong.", 9)
    c.setStrokeColor(INK)
    c.setLineWidth(0.6)
    bx, by = 18, H - 33
    c.line(bx * mm, by * mm, (bx + 100) * mm, by * mm)
    c.line(200 * mm, (H - 140) * mm, 200 * mm, (H - 40) * mm)
    for i in (0, 100):
        c.line((bx + i) * mm, (by - 1.5) * mm, (bx + i) * mm, (by + 1.5) * mm)
        c.line(198.5 * mm, (H - 140 + i) * mm, 201.5 * mm, (H - 140 + i) * mm)
    text(c, bx + 102, by - 1, "100 mm", 8)
    text(c, 197, H - 91, "100 mm", 8, align="r")

    # enlarged picture of how the dial is read
    k, ex, ey = 3.0, 62, H - 82
    dial(c, ex, ey, "flex", k)
    text(c, 18, H - 124, "Bend dial, drawn 3x. For reading only.", 8, GREY)
    a, b = spot(ex, ey, 8.6, 195, k), spot(ex, ey, 6.0, 195, k)
    c.setStrokeColor(STOP)
    c.setLineWidth(1.6)
    c.line(*a, *b)
    text(c, ex - 5, ey - 2, "ink line on the drum,", 7, STOP)
    text(c, ex - 5, ey - 5, "from the knot pocket", 7, STOP)
    text(c, ex - 5, ey - 8, "straight out to the rim", 7, STOP)
    text(c, ex, ey + 43.5, "this edge against the bar", 7, GREY, align="c")
    c.setStrokeColor(GREY)
    c.setLineWidth(0.8)
    lx = ex + 3 * 6.75
    c.setDash(2, 2)
    c.line(lx * mm, (ey + 43) * mm, lx * mm, (ey + 47) * mm)
    c.setDash()
    text(c, lx + 1.5, ey + 45.5, "line leaves here", 7, GREY)

    x, y = 112, H - 52
    for head, body in (("Red marks", f"ends of the test range: {lo:.0f} and {hi:.0f} bend, {slo:.0f} and {shi:.0f} side"),
                       ("Black mark", "middle: 195 bend, 188 side"),
                       ("Pay out", "ink line moves to smaller numbers"),
                       ("Wind in", "ink line moves clockwise to larger numbers"),
                       ("Never", f"below 60, or above {int(REP['flex']['wrap_allowed_deg'][1])} bend / {int(REP['side']['wrap_allowed_deg'][1])} side")):
        text(c, x, y, head, 8.5, font="Helvetica-Bold")
        text(c, x, y - 4, body, 8.5)
        y -= 11

    text(c, 18, H - 137, "Cut out, 1:1", 11, font="Helvetica-Bold")
    text(c, 18, H - 142, "Use thin card. Cut the outline and the inner circle. Spares are for miscuts.", 9)
    for i, (kind, x) in enumerate((("flex", 35), ("flex", 72), ("side", 109), ("side", 146))):
        dial(c, x, H - 164, kind)
        text(c, x, H - 181, NAME[kind], 8, align="c")
    scale(c, 18, H - 202, 40, "line travel, mm")
    scale(c, 75, H - 202, 40, "line travel, mm")

    text(c, 18, H - 212, "Record, bend drum", 11, font="Helvetica-Bold")
    small, big = pick["line_mm_low_high"]
    rows = [("Line travel between the red marks", f"{small:.1f} to {big:.1f} mm, drawn {pick['line_mm']:.1f}"),
            ("Knot with trimmed tail: width / height above the pocket floor", "1.8 to 2.8 / 2.0 mm at most"),
            ("Line slides under or over the keeper when slack", "no"),
            ("Middle finger, straight to fist, on the line scale", "about 21.4 mm")]
    y = H - 219
    for what, want in rows:
        c.setLineWidth(0.3)
        c.setStrokeColor(GREY)
        c.line(18 * mm, (y - 2) * mm, 200 * mm, (y - 2) * mm)
        text(c, 18, y, what, 8.5)
        text(c, 112, y, want, 8.5)
        text(c, 163, y, "measured", 7, GREY)
        y -= 7.5
    text(c, 18, y - 1, "Pull by hand, 2 N at most. Remove the dial and the dummy servo before anything is powered.", 8.5, STOP)
    c.showPage()
    c.save()


if __name__ == "__main__":
    main()
