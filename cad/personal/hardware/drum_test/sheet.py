"""1:1 paper dials and a line scale for the unpowered stroke check. Letter paper, print at 100 %.

Run:  python sheet.py      writes sheet.pdf (needs report.json from check.py)
"""

import json
import sys
from math import cos, radians, sin
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import letter
from reportlab.lib.units import mm
from reportlab.pdfgen.canvas import Canvas
from shapely.geometry import Point, box

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "desk"))
import rack as R  # noqa: E402

REP = json.loads((HERE / "report.json").read_text())
INK, GREY, OK, STOP = (HexColor(c) for c in ("#1d2528", "#7d888c", "#2f9c95", "#c8452d"))
TAB_W, TAB_Y = 17.0, R.BAR_Y - 0.1  # tab squares on the bar
HOLE = {k: v["top"] + 0.25 for k, v in R.KINDS.items()}  # just outside the drum's rim
OUTER = {"flex": 13.6, "side": 12.1}  # the bend dial is notched round the keeper screw heads, the side dial clears them
HEAD, NOTCH = (R.PITCH / 2, 6.0), 3.1  # keeper screws from the shaft, 5.5 mm heads
NUMBERS = {"flex": [w for w in range(0, 360, 20) if w not in (20, 160, 200, 340)], "side": range(0, 360, 30)}
TRIAL = json.loads((HERE.parent / "wear/trial.json").read_text())["lines"]["middle_flex"]["preset_stroke_mm"]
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


def outline(kind):
    """Card outline with the shaft at 0, 0 in mm."""
    s = Point(0, 0).buffer(OUTER[kind], 90).union(box(-TAB_W / 2, 0, TAB_W / 2, TAB_Y))
    for x in (-HEAD[0], HEAD[0]):
        for y in (-HEAD[1], HEAD[1]):
            s = s.difference(Point(x, y).buffer(NOTCH, 32))
    return s


def text(c, x, y, s, size=9, color=INK, font="Helvetica", align="l"):
    c.setFont(font, size)
    c.setFillColor(color)
    {"l": c.drawString, "c": c.drawCentredString, "r": c.drawRightString}[align](x * mm, y * mm, s)


def dial(c, cx, cy, kind, k=1.0):
    lo, hi = REP[kind]["recommended_wrap_deg"]
    mid, hole = REP[kind]["middle_deg"], HOLE[kind]
    c.setStrokeColor(INK)
    c.setLineWidth(0.35)
    p = c.beginPath()
    for i, (x, y) in enumerate(outline(kind).exterior.coords):
        (p.lineTo if i else p.moveTo)((cx + k * x) * mm, (cy + k * y) * mm)
    p.close()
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
        for a, b in ((hole, hole + 1.3), (hole + 3.0, OUTER[kind])) if kind == "side" else ((hole, hole + 1.3),):
            c.line(*spot(cx, cy, a, w, k), *spot(cx, cy, b, w, k))  # broken where it would cross a number
    for w in NUMBERS[kind]:  # numbers follow the ring, read from outside the lower half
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
    pick = REP["middle_flex"]["options"][f"+-{REP['flex']['half_steps']}"]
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
    text(c, 18, H - 126, "Bend dial, drawn 3x. For reading only.", 8, GREY)
    a, b = spot(ex, ey, R.KINDS["flex"]["top"] - 0.2, 195, k), spot(ex, ey, R.KINDS["flex"]["core"] - 0.15, 195, k)
    c.setStrokeColor(STOP)
    c.setLineWidth(1.6)
    c.line(*a, *b)
    text(c, ex - 5, ey - 2, "ink line on the drum,", 7, STOP)
    text(c, ex - 5, ey - 5, "from the knot pocket", 7, STOP)
    text(c, ex - 5, ey - 8, "straight out to the rim", 7, STOP)
    text(c, ex, ey + 43.5, "this edge against the bar", 7, GREY, align="c")
    c.setStrokeColor(GREY)
    c.setLineWidth(0.8)
    lx = ex + k * R.KINDS["flex"]["pitch"]
    c.setDash(2, 2)
    c.line(lx * mm, (ey + 43) * mm, lx * mm, (ey + 47) * mm)
    c.setDash()
    text(c, lx + 1.5, ey + 45.5, "line leaves here", 7, GREY)

    x, y = 112, H - 52
    for head, body in (("Red marks", f"ends of the test range: {lo:.0f} and {hi:.0f} bend, {slo:.0f} and {shi:.0f} side"),
                       ("Black mark", f"middle: {REP['flex']['middle_deg']:.0f} bend, {REP['side']['middle_deg']:.0f} side"),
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
            ("Middle finger, straight to fist, on the line scale", f"about {TRIAL['sharp']:.1f} mm, {TRIAL['rounded']:.1f} with rounded rims")]
    y = H - 219
    for what, want in rows:
        c.setLineWidth(0.3)
        c.setStrokeColor(GREY)
        c.line(18 * mm, (y - 2) * mm, 200 * mm, (y - 2) * mm)
        text(c, 18, y, what, 8.5)
        text(c, 112, y, want, 8.5)
        text(c, 172, y, "measured", 7, GREY)
        y -= 7.5
    text(c, 18, y - 1, "Pull by hand, 2 N at most. Remove the dial and the dummy servo before anything is powered.", 8.5, STOP)
    c.showPage()
    c.save()


if __name__ == "__main__":
    main()
