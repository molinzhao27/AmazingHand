"""Print a 1:1 alignment card for the passive index jig from the finger STEP."""

import json
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import pymupdf
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import letter
from reportlab.lib.units import mm
from reportlab.pdfgen.canvas import Canvas

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(ROOT))
from fit.index_card import projection
from digits.digit import pose_digit
from mechanism import dimensions

PDF = ROOT.parents[1] / "output/pdf/jig_alignment.pdf"
ink, green, pale, copper, muted, grey = map(
    HexColor, ("#1c3036", "#12654e", "#e2f1e9", "#b84924", "#445e63", "#dbe3e3")
)


def write():
    meta = json.loads((HERE / "fixture.json").read_text())
    d = dimensions()["index"]
    pitch = meta["tab_pitch_deg"]
    assert pitch == d.seat_deg
    frame = meta["mcp_axis_from_rail_front_mm"]
    pad = meta["mcp_axis_from_palm_edge_mm"]
    theta = np.deg2rad(pitch)
    rot = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
    raw = (
        cq.importers.importStep(str(ROOT / "digits/bench/index_straight.step"))
        .solids()
        .vals()
    )
    keys = ("base", "proximal", "middle", "distal", "pin0", "pin1", "pin2")
    parts = dict(zip(keys, raw, strict=True))
    out = Canvas(str(PDF), pagesize=letter, invariant=1)
    out.setTitle("Hand 10   /   Passive index jig alignment")
    out.setViewerPreference("PrintScaling", "None")
    out.scale(mm, mm)
    out.setLineJoin(1)

    def label(x, y, s, pt=9, c=ink, heavy=False, align="left"):
        out.setFillColor(c)
        out.setFont("Helvetica-Bold" if heavy else "Helvetica", pt / mm)
        {
            "left": out.drawString,
            "center": out.drawCentredString,
            "right": out.drawRightString,
        }[align](x, y, s)

    def rule(a, b, c=grey, w=0.22):
        out.setLineWidth(w)
        out.setStrokeColor(c)
        out.line(*a, *b)

    def cross(x, y):
        out.setFillColor(copper)
        out.circle(x, y, 1.0, fill=1, stroke=0)
        rule((x - 2.6, y), (x + 2.6, y), copper, 0.19)
        rule((x, y - 2.6), (x, y + 2.6), copper, 0.19)

    def pose(x, y, angles):
        # A look down on the jig, along its hinge pins. Place the knob to the left.
        group = pose_digit(parts, d.lengths, angles)
        pos = np.array([x, y])
        centers = (
            np.array([group[s].Center().toTuple()[1:] for s in keys[4:]]) @ rot.T + pos
        )
        assert np.allclose(centers[0], pos) and np.allclose(
            np.linalg.norm(np.diff(centers, axis=0), axis=1), d.lengths[:2]
        )
        out.setFillColor(grey)
        edge = x - frame
        out.rect(15, y - pad, edge - 15, 44, stroke=0, fill=1)
        rule((edge, y - pad), (edge, y + 20), muted, 0.32)
        for dy in (-pad, 20):
            rule((15, y + dy), (edge, y + dy), muted, 0.24)
        label(17, y + 12, "RAIL", 8, muted, True)
        label(17, y + 7, "Knob to left", 8, muted)
        label(17, y - 19, "Palm edge", 8, muted)
        for dy in (-18.5, 13.5):
            out.setStrokeColor(muted)
            out.circle(x - 30, y + dy, 1.7, fill=0, stroke=1)
        for name in keys[:4]:
            q = projection(group[name]) @ rot.T + pos
            p = out.beginPath()
            p.moveTo(*q[0])
            for u in q[1:]:
                p.lineTo(*u)
            p.close()
            out.setFillColor(pale)
            out.setStrokeColor(green)
            out.setLineWidth(0.23)
            out.drawPath(p, stroke=1, fill=1)
        for u in centers:
            cross(*u)
        return centers

    label(15, 261, "RIGHT HAND     /     BENCH   02", 8.5, green, True)
    label(201, 261, "ACTUAL SIZE     /     US LETTER", 8.5, muted, True, "right")
    label(15, 248, "Index spring jig", 22, ink, True)
    label(
        15,
        239,
        "Print at 100%. Align the front and long edges of the rail with the grey marks. Let the rear hang off the page.",
    )
    label(
        15,
        233,
        "Look straight down. Match the centres of the three steel pins to the orange dots. Keep all motors disconnected.",
    )
    rule((15, 227), (201, 227), muted)
    for i, (y, name, angles, goal, note) in enumerate(
        [
            (192, "Rest", d.rest, "Set the bias", "Aim for the natural curve."),
            (101, "Loose curl", d.curl, "Pull by hand", "Watch for a sticking joint."),
        ]
    ):
        label(15, y + 27, f"0{i + 1}    {name}", 11, green, True)
        label(
            201,
            y + 27,
            " / ".join(str(t) + "°" for t in [angles[0] - pitch, *angles[1:]])
            + "   from the rail",
            9,
            muted,
            False,
            "right",
        )
        pts = pose(69, y, angles)
        label(163, y + 10, goal, 9, ink, True)
        label(163, y + 4, note, 8.5, muted)
        label(163, y - 6, "Shuttle mark", 8.5, muted)
        rule((163, y - 15), (192, y - 15), muted)
        label(201, y - 15, "mm", 8, muted, False, "right")
        label(163, y - 26, "Tension", 8.5, muted)
        rule((163, y - 35), (192, y - 35), muted)
        label(201, y - 35, "N", 8, muted, False, "right")
        if not i:
            rule((15, 134), (201, 134))
    rule((15, 22), (201, 22))
    label(15, 15, "50 mm", 8.5, ink, True)
    rule((30, 16), (80, 16), ink, 0.36)
    for i in range(11):
        x = 30 + 5 * i
        rule((x, 14 if i % 2 == 0 else 15), (x, 18 if i % 2 == 0 else 17), ink, 0.25)
    label(
        201,
        15,
        "Targets for a bare finger. The glove changes tension.",
        8.5,
        muted,
        False,
        "right",
    )
    out.showPage()
    out.save()
    pdf = pymupdf.open(PDF)
    assert len(pdf) == 1
    page = pdf[0]
    checks = []
    for drawing in page.get_drawings():
        for entry in drawing["items"]:
            if entry[0] == "l":
                a, b = entry[1:3]
                if abs(abs(a.x - b.x) / mm - 50.0) < 0.001:
                    checks.append(abs(a.x - b.x) / mm)
    assert checks
    print(PDF.name, "50 mm line read back", checks[0])
    page.get_pixmap(matrix=pymupdf.Matrix(1.32, 1.32)).save(ROOT / "out/jig-page.png")


if __name__ == "__main__":
    write()
