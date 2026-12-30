"""Draw the pose card, line scale and data sheet for the hand-pulled index trial. From cad/personal:

    python -m hardware.pose_gauge.gauge       # about 15 s: pose_gauge.pdf, pose_card.svg, gauge.json

Angles and line travel come from assembly/postures.json every time. Nothing about a pose is typed in here.
"""

import json

import numpy as np
import pymupdf
from PIL import Image
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import letter
from reportlab.lib.units import mm
from reportlab.lib.utils import simpleSplit
from reportlab.pdfgen.canvas import Canvas

from hardware.frames import write
from hardware.pose_gauge import limits as L
from hardware.pose_gauge.geometry import BOARD, CAMERA, CARD_X, DOT, GAP, HERE, POSES, SOURCES, T, Scene, digest

INK, MUTE, GRID, PALE = "#1d2528", "#5d6b70", "#d3dadc", "#eef2f2"
STYLE = {"straight": ("#1f5fa8", (5, 2)), "rest": ("#12734f", None), "fist": ("#b5432a", (6, 1.5, 1, 1.5))}
Z0, Z1, Y1 = -76.0, 25.0, 199.0  # card edges in the hand frame
LIP_Z, LIP_Y = -15.0, 54.0  # in front of the foot the card hangs lower, behind a full curl
FOLD = T.CUT  # top of the foot
TAB = T.FOOT_X[1] - CARD_X
MARKS = {"A": (-70.0, 194.0), "B": (20.0, 194.0), "C": (20.0, 65.0), "D": (-70.0, 65.0)}
OX, OY = 14.0 - Z0, 84.0 - (FOLD - TAB)  # hand z, y to page 1
STICKER = (6.0, 17.0, 2.0)  # start and end past the DIP pin, half height: the flat part of the link
STRIP = (128.0, 128.0, 26.0, 62.0)  # line scale on page 1: x, y, width, height
STRIP_ZERO, STRIP_END = 40.0, 28  # height of its zero above the bottom edge, last mm


class Pen:
    """Millimetre drawing calls sent to a PDF page, and to SVG when a list is given."""

    def __init__(self, canvas, svg=None, shift=(0, 0), k=1.0):
        self.c, self.svg, self.shift, self.k = canvas, svg, shift, k

    def at(self, p):
        return p[0] * self.k + self.shift[0], p[1] * self.k + self.shift[1]

    def path(self, pts, color=INK, w=0.25, fill=None, dash=None, close=False):
        pts = [self.at(p) for p in pts]
        c = self.c
        c.saveState()
        c.setLineWidth(w * mm)
        if color:
            c.setStrokeColor(HexColor(color))
        if fill:
            c.setFillColor(HexColor(fill))
        c.setDash([d * mm for d in dash] if dash else [])
        p = c.beginPath()
        p.moveTo(pts[0][0] * mm, pts[0][1] * mm)
        for q in pts[1:]:
            p.lineTo(q[0] * mm, q[1] * mm)
        if close:
            p.close()
        c.drawPath(p, stroke=int(bool(color)), fill=int(bool(fill)))
        c.restoreState()
        if self.svg is not None:
            d = "M" + " L".join(f"{x:.3f} {-y:.3f}" for x, y in pts) + (" Z" if close else "")
            extra = f' stroke-dasharray="{" ".join(map(str, dash))}"' if dash else ""
            self.svg.append(f'<path d="{d}" stroke="{color or "none"}" stroke-width="{w}" fill="{fill or "none"}"{extra}/>')

    def line(self, a, b, color=INK, w=0.25, dash=None):
        self.path([a, b], color, w, dash=dash)

    def dot(self, p, r, color=INK, fill=None, w=0.25):
        t = np.linspace(0, 2 * np.pi, 41)
        self.path([(p[0] + r * np.cos(a) / self.k, p[1] + r * np.sin(a) / self.k) for a in t[:-1]], color, w, fill, close=True)

    def text(self, x, y, s, size=9, color=INK, bold=False, align="l", turn=0):
        x, y = self.at((x, y))
        c = self.c
        c.saveState()
        c.setFillColor(HexColor(color))
        c.setFont("Helvetica-Bold" if bold else "Helvetica", size)
        c.translate(x * mm, y * mm)
        c.rotate(turn)
        {"l": c.drawString, "c": c.drawCentredString, "r": c.drawRightString}[align](0, 0, s)
        c.restoreState()
        if self.svg is not None:
            anchor = {"l": "start", "c": "middle", "r": "end"}[align]
            self.svg.append(f'<text transform="translate({x:.3f} {-y:.3f}) rotate({-turn})" font-family="Helvetica,Arial,sans-serif" '
                            f'font-size="{size / mm:.3f}" font-weight="{"bold" if bold else "normal"}" fill="{color}" '
                            f'text-anchor="{anchor}">{s}</text>')

    def para(self, x, y, width, s, size=9, color=INK, lead=1.28):
        """Wrapped text from the baseline y down. Returns the next free baseline."""
        for row in simpleSplit(s, "Helvetica", size, width * mm):
            self.text(x, y, row, size, color)
            y -= size * lead / mm
        return y


def palm_angles(scene, q):
    return np.r_[q[1] - scene.seat, q[2:]]


def fmt(a):
    return " / ".join(f"{v:g}°" for v in np.round(a, 1))


def tab_outline():
    z0, z1, r = T.FOOT_Z[0], T.FOOT_Z[1], 5.0
    return [(z0, FOLD), (z0, FOLD - TAB + r), (z0 + r, FOLD - TAB), (T.EDGE_Z - 1.5, FOLD - TAB), (T.EDGE_Z, FOLD - TAB + 2.5),
            (T.EDGE_Z + 1.5, FOLD - TAB), (z1 - r, FOLD - TAB), (z1, FOLD - TAB + r), (z1, FOLD)]


def card(pen, scene):
    """The upright face and its tab, in hand (z, y)."""
    mcp = scene.eye[[2, 1]]
    for z in range(-70, 21, 10):
        pen.line((z, LIP_Y if z < LIP_Z else FOLD), (z, Y1), GRID, 0.12)
    for y in range(60, 191, 10):
        pen.line((Z0, y), (Z1, y), GRID, 0.12)
    for (z, y) in ((mcp[0], None), (None, mcp[1])):  # sight lines through the knuckle pin
        a, b = ((z, FOLD), (z, Y1)) if y is None else ((Z0, y), (Z1, y))
        pen.line(a, b, INK, 0.3)
    for k, q in scene.poses.items():
        color, dash = STYLE[k]
        pen.path(list(scene.outline(q).exterior.coords)[:-1], color, 0.5, dash=dash, close=True)
        for p in scene.see(scene.marks(q), scene.eye)[1:]:
            pen.dot(p, 0.7, None, color)
    pen.dot(mcp, 1.0, INK, w=0.3)
    where = {"straight": ((-9, 178), "r"), "rest": ((-39, 181), "r"), "fist": ((-42, 121), "r")}
    for k, ((z, y), side) in where.items():
        pen.text(z, y, POSES[k].upper(), 8.5, STYLE[k][0], True, side)
        pen.text(z, y - 4, fmt(palm_angles(scene, scene.poses[k])), 7.5, STYLE[k][0], align=side)
    for n, (z, y) in MARKS.items():
        pen.line((z - 3, y), (z + 3, y), INK, 0.25)
        pen.line((z, y - 3), (z, y + 3), INK, 0.25)
        pen.dot((z, y), 1.5, INK, w=0.25)
        pen.text(z + (2.2 if z < 0 else -2.2), y - 4.6, n, 8, INK, True, "l" if z < 0 else "r")
    pen.text(Z0 + 2, 145, "PALM SIDE", 6.5, MUTE, turn=90)
    pen.text(Z1 - 2, 160, "BACK OF HAND", 6.5, MUTE, turn=-90)
    pen.text(mcp[0] + 8, mcp[1] + 1.2, "knuckle pin", 6.5, INK)
    pen.path([(Z0, LIP_Y), (Z0, Y1), (Z1, Y1), (Z1, FOLD), (T.FOOT_Z[1], FOLD), *tab_outline()[::-1][1:], (LIP_Z, FOLD), (LIP_Z, LIP_Y)],
             INK, 0.3, close=True)
    pen.line((T.FOOT_Z[0], FOLD), (T.FOOT_Z[1], FOLD), INK, 0.3, (1.5, 1))
    mid = sum(T.FOOT_Z) / 2 + 1
    pen.text(mid, FOLD - 4.3, "fold back 90°", 7, MUTE, align="c")
    pen.text(mid, FOLD - 8, "this side down on the foot", 6.5, MUTE, align="c")


def bar(pen, a, b, label, turn=0):
    a, b = np.array(a, float), np.array(b, float)
    n = np.array([-(b - a)[1], (b - a)[0]]) / 100
    pen.line(a, b, INK, 0.6)
    for i in range(0, 101, 10):
        p, h = a + (b - a) * i / 100, 2.2 if i in (0, 100) else 1.2
        pen.line(p - n * h, p + n * h, INK, 0.25)
    m = (a + b) / 2 + n * 3.4
    pen.text(*m, label, 8, INK, True, "c", turn)


def strip(pen, scene, x, y, w, h):
    pen.path([(x, y), (x + w, y), (x + w, y + h), (x, y + h)], INK, 0.3, close=True)
    c, zero = x + w / 2, y + STRIP_ZERO
    pen.text(c, y + h - 4, "LINE TRAVEL, mm", 6.5, INK, True, "c")
    pen.text(c, y + h - 8, "0 goes at the flag", 5.5, MUTE, align="c")
    pen.text(c, y + h - 11.5, "tape to the desk front", 5.5, MUTE, align="c")
    pen.line((c, y + h - 14), (c, y + 1.5), GRID, 0.3)
    for i in range(-5, STRIP_END + 1):
        r = 7 if i % 10 == 0 else 5 if i % 5 == 0 else 3
        pen.line((c, zero - i), (c + r, zero - i), INK, 0.2)
        if i % 5 == 0:
            pen.text(c + 7.8, zero - i - 0.9, str(i), 6.5)
    for k, name in (("straight", "0"), ("rest", "REST"), ("fist", "FULL")):
        t = zero - scene.travel[k]
        pen.line((x + 0.8, t), (c + 3, t), STYLE[k][0], 0.5)
        pen.text(x + 1.2, t + 0.9, f"{name} {scene.travel[k]:.1f}" if k != "straight" else "STRAIGHT", 5.8, STYLE[k][0], True)
    stop = zero - scene.hard_stop
    pen.path([(x + 0.3, stop - 0.6), (c, stop - 0.6), (c, stop), (x + 0.3, stop)], None, 0.1, "#1d2528", close=True)
    pen.text(x + 1.2, stop - 3.2, "joint stops", 5.8, INK)


def sticker(pen, x, y):
    """Runs from the round knuckle edge to the tip, line on the axis, dot where reduce.py expects it."""
    a, b, h = STICKER
    pen.path([(x, y - h), (x + b - a, y - h), (x + b - a, y + h), (x, y + h)], INK, 0.2, close=True)
    pen.line((x, y), (x + b - a, y), INK, 0.25)
    pen.dot((x + DOT[1] - a, y), 0.8, None, INK)


def header(pen, page, title, right):
    pen.text(14, 266, title, 17, INK, True)
    pen.text(202, 266, right, 8.5, MUTE, align="r")
    pen.line((14, 262), (202, 262), MUTE, 0.25)
    pen.text(202, 9, f"{page} / 3", 8, MUTE, align="r")


def page_card(c, scene, svg):
    pen = Pen(c)
    header(pen, 1, "Index pose card", "US Letter, print at 100 %")
    card(Pen(c, svg, (OX, OY)), scene)
    bar(pen, (15, 72), (115, 72), "100 mm: measure this bar first")
    bar(pen, (198, 120), (198, 220), "100 mm: and this one", 90)
    x = 124
    pen.text(x, 254, "Check, then cut", 11, INK, True)
    y = pen.para(x, 248, 66, "Both bars must measure 100 mm, within 0.3 mm. If not, print again with scaling off.")
    y = pen.para(x, y - 1.5, 66, f"Glue the card to stiff board, {BOARD:g} mm at most. Leave the tab bare. Cut the outline, then crease the dashed line "
                                 "and fold the tab away from you.")
    pen.para(x, y - 1.5, 66, "Glue the line scale to board as well. Cut out one sticker.")
    strip(pen, scene, *STRIP)
    pen.text(STRIP[0], STRIP[1] + STRIP[3] + 2.5, "Line scale", 9, INK, True)
    pen.text(162, 192.5, "Tip stickers", 9, INK, True)
    for i in range(3):
        sticker(pen, 165, 184 - 8 * i)
    pen.para(162, 161, 28, "Line on the middle of the last link, aimed at its pin. Dot nearest the tip. One spare each for a miscut.", 7.5, MUTE)
    y = pen.para(124, 112, 78, "Outlines show the finger as it looks from 1 m, plus an even 2 mm gap. Angles are knuckle / middle / tip, "
                               "with the knuckle measured from straight up.", 8.5)
    pen.para(124, y - 1.5, 78, f"The project files count the index knuckle from its tilted seat, {scene.seat:g}° more: "
             + ", ".join(f"{POSES[k].lower()} {scene.poses[k][1]:g}°" for k in POSES) + ".", 8.5, MUTE)
    c.showPage()


def side_view(pen, scene):
    """What the camera sees, true shapes at the pen's scale."""
    q = scene.poses["rest"]
    desk = T.CUT - T.FOOT_T
    pen.path([(T.EDGE_Z, desk), (62, desk), (62, desk - 26), (T.EDGE_Z, desk - 26)], MUTE, 0.2, "#e3d8c8", close=True)
    pen.path([(Z0, LIP_Y), (Z0, Y1), (Z1, Y1), (Z1, FOLD), (LIP_Z, FOLD), (LIP_Z, LIP_Y)], MUTE, 0.2, PALE, close=True)
    pen.path(list(scene.outline(q).exterior.coords)[:-1], STYLE["rest"][0], 0.3, close=True)
    for part, fill in (("foot", "#9fc3c6"), ("base", "#efc27e"), ("proximal", "#ffffff"), ("middle", "#ffffff"), ("distal", "#ffffff")):
        pen.path(list(scene.shadow(part, q).exterior.coords)[:-1], INK, 0.15, fill, close=True)
    for p in scene.see(scene.pin_ends(q)):
        pen.dot(p, 0.6, None, INK)
    clamp = [(6, desk - 32), (6, desk + 11), (50, desk + 11), (50, desk - 32)]
    pen.path([(6, FOLD), clamp[1], clamp[2], clamp[3], clamp[0], (6, desk - 26)], MUTE, 0.7)
    z = -5.3
    pen.line((z, desk), (z, desk - 60), "#d5681b", 0.4)
    pen.path([(z - 5, desk - 24), (z, desk - 24), (z, desk - 27), (z - 5, desk - 27)], None, 0.1, "#d5681b", close=True)
    pen.path([(T.EDGE_Z, desk), (T.EDGE_Z - 1.2, desk), (T.EDGE_Z - 1.2, desk - 46), (T.EDGE_Z, desk - 46)], INK, 0.1, INK, close=True)


def page_method(c, scene, facts):
    pen = Pen(c)
    header(pen, 2, "Set up and pull", "Unpowered, hand pull only")
    k = 0.52
    side_view(Pen(c, shift=(56, 156), k=k), scene)
    s = lambda z, y: (56 + k * z, 156 + k * y)

    def tag(txt, frm, to, align="l"):
        pen.line(frm, to, MUTE, 0.15)
        pen.text(to[0] + (1 if align == "l" else -1), to[1] - 1, txt, 8, INK, align=align)

    tag("card", s(20, 180), (75, s(0, 180)[1]))
    tag("2 clamps", s(50, 62), (90, s(0, 74)[1]))
    tag("desk", s(60, 45), (92, s(0, 45)[1]))
    tag("line scale", s(-3, 20), (68, s(0, 14)[1]))
    tag("flag on the bend line", s(-10, 29.5), (43, s(0, 29.5)[1]), "r")
    pen.text(s(-5.3, -12)[0], s(0, -12)[1], "pull straight down", 8, "#b2540f", align="c")

    # from above, you sit at the bottom: the camera is on the knuckle pin's axis, on the thumb side
    ox, oy = 132, 222
    pen.text(202, 254, "From above, not to scale. You sit at the bottom.", 8, MUTE, align="r")
    pen.path([(112, oy - 5), (202, oy - 5), (202, oy + 24), (112, oy + 24)], MUTE, 0.2, "#e3d8c8", close=True)
    pen.path([(ox - 11, oy - 8), (ox + 11, oy - 8), (ox + 11, oy + 8), (ox - 11, oy + 8)], INK, 0.15, "#9fc3c6", close=True)
    pen.path([(ox - 3, oy - 14), (ox + 3, oy - 14), (ox + 3, oy + 3), (ox - 3, oy + 3)], INK, 0.15, "#ffffff", close=True)
    pen.line((ox - 5, oy - 19), (ox - 5, oy + 6), INK, 0.7)
    pen.line((ox - 5, oy), (194, oy), "#b5432a", 0.25, (1.5, 1))
    pen.path([(196, oy - 4), (199, oy - 4), (199, oy + 4), (196, oy + 4)], INK, 0.2, INK, close=True)
    pen.path([(194, oy - 1.5), (196, oy - 1.5), (196, oy + 1.5), (194, oy + 1.5)], INK, 0.2, INK, close=True)
    pen.text(199, oy + 6, "phone", 8, align="r")
    pen.text(169, oy + 1.5, "1 m along the desk edge", 8, "#b5432a", align="c")
    pen.text(ox - 6.5, oy - 18, "card", 8, align="r")
    pen.text(ox + 5, oy - 13, "finger", 8)
    pen.text(114, oy + 19, "desk", 8, MUTE)
    lens = scene.eye[1] - (T.CUT - T.FOOT_T)
    y = pen.para(112, oy - 28, 90, "You face the palm side, the thumb side is on your right. The phone stands on the desk on your right, "
                                   f"lens {lens:.0f} mm above the desk top. Use 2x to 3x zoom, not a closer position.", 8.5)
    pen.para(112, y - 1, 90, "Tools: two small clamps, spring scale 0 to 10 N, phone and stand, tape, 1 m tape measure, small binder clip, thin board.", 8.5)

    y = 139
    pen.line((14, y + 5), (202, y + 5), MUTE, 0.2)
    rest, full = scene.travel["rest"], scene.travel["fist"]
    steps = [
        ("Place the card", "Build and clamp the trial as in hardware/trials. Slide the tab under the clamp on the little-finger side. Its long edge is flush "
         "with the end of the foot and the V sits on the end of the groove. The card stands upright and touches nothing that moves. "
         "Clamp screws point down, and the top jaws stay under 25 mm high so the phone can see the knuckle pin."),
        ("Remove parallax", "Hold the finger near Rest. Move the phone until the knuckle pin sits exactly where the two long black lines "
         "would cross. That puts the lens on the pin's axis. Fix the phone there. By eye, do the same from 1 m with one eye closed."),
        ("Zero the line", "Side line slack. Tape a small flag to the bend line, 30 mm below the foot. Let the finger rest on its open stop. It should fill the blue outline. "
         "Tape the scale to the desk front with 0 at the flag. Zero the spring scale hanging as you will use it."),
        ("Warm up", f"Pull slowly to full curl and release, twice. Stop at {L.STOP_N:g} N, at the joint stops, or at any crack or snag."),
        ("Five cycles", f"(a) Pull to REST {rest:.1f} without backing up. Read N and photograph. (b) Pull until the finger fills the red outline. "
         f"Read mm and N. (c) Ease back to REST {rest:.1f} without pulling again. Read N and photograph. (d) Let go and read where the flag stops."),
        ("Turn it", f"At REST {rest:.1f}, pinch the line under the foot with the binder clip. Tape the tab down, unclamp, and hold the foot against the front "
         "of a board or desk with the three holes past its edge. Aim again and photograph, palm down and then palm up."),
        ("Glove", "Refit, put the glove finger on, and mark the three pins and the tip on the fabric at Rest. Repeat step 5."),
    ]
    for i, (head, body) in enumerate(steps, 1):
        pen.text(14, y, str(i), 11, "#12734f", True)
        pen.text(20, y, head, 9.5, INK, True)
        y = pen.para(52, y, 150, body, 9) - 2.1
    pen.line((14, y + 1), (202, y + 1), MUTE, 0.2)
    pen.para(14, y - 4, 188, "Read the photo: note the pixel positions of card marks A B C D, the three pin ends and the tip dot. reduce.py photo turns them into angles. "
             f"With the lens within 30 mm of the axis the method adds {facts['photo_error_deg']:.1f}° at most, before your own picking error.", 9, MUTE)
    c.showPage()


def table(pen, x, y, widths, rows, h=7.0, size=8.5, head=1):
    """rows of strings, first `head` rows shaded. Returns the y below."""
    total = sum(widths)
    pen.path([(x, y), (x + total, y), (x + total, y - h * head), (x, y - h * head)], None, 0.1, PALE, close=True)
    for i, row in enumerate(rows):
        cx = x
        for w, s in zip(widths, row):
            pen.text(cx + (1.5 if cx == x else w / 2), y - h * i - h / 2 - 1.1, s, size, INK, i < head, "l" if cx == x else "c")
            cx += w
    for i in range(len(rows) + 1):
        pen.line((x, y - h * i), (x + total, y - h * i), MUTE, 0.15)
    cx = x
    for w in [0, *widths]:
        cx += w
        pen.line((cx, y), (cx, y - h * len(rows)), MUTE, 0.15)
    return y - h * len(rows)


def page_data(c, scene, facts):
    pen = Pen(c)
    header(pen, 3, "Index pull record", "Date ____________   Cord ____________   Cord pull ______ N")
    pen.text(14, 255, "Targets", 10.5, INK, True)
    n = facts["planned_line_n"]
    rows = [["", "Line from straight, mm", "Knuckle", "Middle", "Tip", "Planned pull, N"]]
    for k in POSES:
        rows.append([POSES[k], f"{scene.travel[k]:.1f}", *[f"{v:g}°" for v in palm_angles(scene, scene.poses[k])], f"{n[k]:g}" if k in n else "slack"])
    y = table(pen, 14, 252, [34, 42, 28, 28, 28, 28], rows, 6)
    head = ["Cycle", "(a) N at REST, pulling", "(b) mm full", "(b) N full", "(c) N at REST, easing", "(d) mm released"]
    for name in ("Bare finger", "With glove"):
        pen.text(14, y - 7, name, 10.5, INK, True)
        y = table(pen, 14, y - 10, [18, 38, 30, 30, 40, 32], [head, *[[str(i)] + [""] * 5 for i in range(1, 6)]], 6.6)
    pen.text(14, y - 7, "Angles from the photos", 10.5, INK, True)
    pen.text(202, y - 7, "from straight up / from the last link", 8, MUTE, align="r")
    rows = [["", "Knuckle", "Middle", "Tip", "", "Knuckle", "Middle", "Tip"],
            ["Rest, pulling", "", "", "", "Palm down", "", "", ""],
            ["Rest, easing", "", "", "", "Palm up", "", "", ""],
            ["Full curl", "", "", "", "Glove, rest", "", "", ""]]
    y = table(pen, 14, y - 10, [28, 22, 22, 22, 28, 22, 22, 22], rows, 6.4)
    pen.text(14, y - 7, "Obvious problems", 10.5, INK, True)
    y -= 12.5
    w = facts["weight_as_line_n"]
    checks = [
        (f"(b) is not {scene.travel['fist']:.1f} ± {L.TRAVEL_MM:g} mm", "Too long: flag slipped, knot seating, or line stretch. Too short: a joint did not close."),
        (f"(d) is more than {L.ZERO_MM:g} mm from 0", "The finger does not reopen. Friction, or too little cord tension."),
        ("(c) is less than half of (a)", "Friction eats the pull. Clear line mouths and joints before changing the cord."),
        (f"Rest is off by over {L.REST_DEG[0]:g}°, or {L.REST_DEG[2]:g}° at the tip", "Too open: that cord span is too tight. Too bent: too loose."),
        (f"Pulling and easing differ by over {L.LAG_DEG:g}°", "A joint sticks. Find it by hand with the line slack."),
        (f"Turning shifts a joint over {L.TURN_DEG:g}°", f"Rest depends on hand position. Bare links alone act like {w['palm_down']['rest']:.1f} N on the line, "
         f"palm down, against {n['rest']:g} N planned."),
        (f"Glove changes (b) by over {L.GLOVE_MM:g} mm, or fails (c) or (d)", "It bunches, rubs the line or holds the finger. Recut the glove, not the cord."),
    ]
    for a, b in checks:
        pen.text(14, y, a, 8.5, INK, True) if len(a) < 48 else pen.para(14, y, 72, a, 8.5)
        y2 = pen.para(90, y, 112, b, 8.5)
        y = min(y2, y - (8 if len(a) >= 48 else 0)) - 1.2
    pen.text(14, 9, "Line needed here = largest (b). Sheath, desk line and motor slack come on top.", 8.5, INK)
    c.showPage()


def facts_of(scene):
    from hardware.pose_gauge.reduce import camera_error

    loads = json.loads(SOURCES["loads"].read_text())["loads_n"]["index_flex"]
    down = {"finger_up": [0, -1, 0], "palm_down": [0, 0, -1], "palm_up": [0, 0, 1]}
    return {
        "planned_line_n": {"rest": loads["rest"], "fist": loads["fist"]},
        "weight_as_line_n": {n: {k: round(scene.weight(q, d)[1], 2) for k, q in scene.poses.items()} for n, d in down.items()},
        "photo_error_deg": float(np.ceil(camera_error(scene) * 10) / 10),
        "line_mm_per_deg": {k: scene.slope(q).round(4) for k, q in scene.poses.items()},
    }


def main():
    scene = Scene()
    drift = [abs(scene.pull(q) - scene.pull(scene.poses["straight"]) - scene.travel[k]) for k, q in scene.poses.items()]
    if max(drift) > 0.01:
        raise SystemExit("postures.json: angles and pull_from_rest_mm disagree. Rebuild the hand first.")
    if json.loads((T.DEST / "manifest.json").read_text())["palm_source"]["sha256_16"] != digest(SOURCES["hand"]):
        print("WARNING: the trial foot was cut from another hand_10.step. Run hardware.trials.trials first.")
    facts = facts_of(scene)
    svg = []
    c = Canvas(str(HERE / "pose_gauge.pdf"), pagesize=letter, invariant=1)
    c.setTitle("Index pose card and pull record")
    c.setViewerPreference("PrintScaling", "None")
    page_card(c, scene, svg)
    page_method(c, scene, facts)
    page_data(c, scene, facts)
    c.save()
    x0, y0, x1, y1 = Z0 + OX, FOLD - TAB + OY, Z1 + OX, Y1 + OY
    size = f'width="{x1 - x0 + 2:g}mm" height="{y1 - y0 + 2:g}mm" viewBox="{x0 - 1:g} {-y1 - 1:g} {x1 - x0 + 2:g} {y1 - y0 + 2:g}"'
    (HERE / "pose_card.svg").write_text(f'<svg xmlns="http://www.w3.org/2000/svg" {size}>\n' + "\n".join(svg) + "\n</svg>\n")
    write(HERE / "gauge.json", {
        "units": "mm, deg, N", "status": "CAD only, nothing printed or pulled",
        "sources_sha256_16": {n: digest(p) for n, p in SOURCES.items()},
        "card": {"plane_x": CARD_X, "camera_mm": CAMERA, "outline_gap": GAP, "marks_zy": MARKS, "knuckle_pin_zy": scene.eye[[2, 1]],
                 "seat_deg": scene.seat},
        "poses": {k: {"model_deg": q, "from_straight_up_deg": palm_angles(scene, q), "line_from_straight": round(scene.travel[k], 4),
                      "points_from_1m_zy": scene.see(scene.marks(q), scene.eye).round(3)} for k, q in scene.poses.items()},
        "joint_stops_line_mm": round(scene.hard_stop, 3), "limits": {k: v for k, v in vars(L).items() if k.isupper()}, **facts})
    pages = [p.get_pixmap(dpi=75) for p in pymupdf.open(HERE / "pose_gauge.pdf")]
    Image.fromarray(np.hstack([np.frombuffer(p.samples, np.uint8).reshape(p.h, p.w, 3) for p in pages])).save(HERE / "preview.png")
    for k, q in scene.poses.items():
        print(f"{POSES[k]:10s} {fmt(palm_angles(scene, q)):22s} line {scene.travel[k]:.2f} mm")


if __name__ == "__main__":
    main()
