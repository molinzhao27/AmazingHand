"""One Letter-size manual bench check, projected from the actual index STEP in mm."""

import json
from pathlib import Path
import sys
import cadquery as cq
import numpy as np
import pymupdf
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import letter
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas
from shapely import polygons, union_all

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from digits.digit import pose_digit

SOURCE = ROOT / "digits/bench"
PDF = ROOT.parents[1] / "output/pdf/index_bench.pdf"
COAL, GREEN, LIGHT, RUST, GREY = map(
    HexColor, ("#1e3033", "#186451", "#e3efeb", "#b54e2b", "#4c6265")
)


def projection(shape):
    vertices, faces = shape.tessellate(0.015, 0.085)
    pts = np.array([v.toTuple()[1:] for v in vertices])
    tri = pts[np.asarray(faces)]
    # Project each visible surface and union them. Avoid hulls across hinges.
    u, v = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    forward = u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0] > 1e-9
    part = union_all(polygons(tri[forward]), grid_size=0.0001).simplify(0.014)
    if part.geom_type != "Polygon" or not part.is_valid:
        raise ValueError("Unexpected shadow of finger segment")
    return np.array(part.exterior.coords)


def make():
    data = json.loads((SOURCE / "report.json").read_text())
    hand = json.loads((ROOT / "assembly/hardware.json").read_text())["digits"]["index"]
    assert data["lengths"] == hand["lengths_mm"] and data["rest"] == hand["rest_deg"]
    names = ("base", "proximal", "middle", "distal", "pin0", "pin1", "pin2")
    solids = (
        cq.importers.importStep(str(SOURCE / "index_straight.step")).solids().vals()
    )
    parts = dict(zip(names, solids, strict=True))
    PDF.parent.mkdir(exist_ok=True, parents=True)
    c = canvas.Canvas(str(PDF), pagesize=letter, invariant=1)
    c.setTitle("Index finger  |  Unpowered checks at actual size")
    c.setViewerPreference("PrintScaling", "None")
    c.scale(mm, mm)
    c.setLineJoin(1)

    def label(x, y, s, size=9, color=COAL, bold=False, end=False):
        c.setFillColor(color)
        c.setFont("Helvetica-Bold" if bold else "Helvetica", size / mm)
        (c.drawRightString if end else c.drawString)(x, y, s)

    def line(x1, y1, x2, y2, color=GREY, width=0.22):
        c.setStrokeColor(color)
        c.setLineWidth(width)
        c.line(x1, y1, x2, y2)

    centers = []

    def draw(x, y, angles):
        pose = pose_digit(parts, data["lengths"], angles)
        dot = np.array([pose["pin" + str(i)].Center().toTuple()[1:] for i in range(3)])
        assert np.allclose(
            np.linalg.norm(np.diff(dot, axis=0), axis=1), data["lengths"][:2]
        )
        assert np.allclose(dot[0], 0)
        line(x - 20, y, x + 9, y, GREY, 0.15)
        for name in names[:4]:
            q = projection(pose[name]) + [x, y]
            poly = c.beginPath()
            poly.moveTo(*q[0])
            for vertex in q[1:]:
                poly.lineTo(*vertex)
            poly.close()
            c.setFillColor(LIGHT)
            c.setStrokeColor(GREEN)
            c.setLineWidth(0.23)
            c.drawPath(poly, fill=1, stroke=1)
        for a, b in dot + [x, y]:
            centers.append((a, b))
            c.setFillColor(RUST)
            c.circle(a, b, 1, fill=1, stroke=0)
            line(a - 2.3, b, a + 2.3, b, RUST)
            line(a, b - 2.3, a, b + 2.3, RUST)

    label(
        15,
        261,
        "TALON   /   RIGHT HAND                                           BENCH    01",
        8,
        GREEN,
        True,
    )
    label(15, 249, "Index finger", 22, bold=True)
    label(201, 249, "1:1   /   mm   /   US Letter", 10, GREY, end=True)
    label(
        15,
        241,
        "Print at actual size. Check the scale below. Lay the bare finger on its side and align the three pin centers.",
    )
    line(15, 236, 201, 236)
    label(15, 229, "01    Free movement", 11, GREEN, True)
    draw(35, 216, [0, 0, 0])
    label(141, 220, "With both lines loose", 9, bold=True)
    label(141, 214, "Move each hinge by hand.")
    label(141, 208, "Check for binding or pin drift.")
    label(
        15,
        199,
        "Keep the tab level here. Subtract 10° from the first reading for the angle relative to the installed palm.",
        9,
        GREY,
    )
    line(15, 194, 201, 194)
    label(15, 186, "02    Rest with line tension", 11, GREEN, True)
    label(122, 186, "03    Loose curl", 11, GREEN, True)
    label(
        15, 179, " / ".join(str(t) + "°" for t in data["rest"]) + "    from the tab", 9
    )
    label(
        122, 179, " / ".join(str(t) + "°" for t in data["curl"]) + "    from the tab", 9
    )
    draw(35, 166, data["rest"])
    draw(142, 166, data["curl"])
    line(15, 82, 201, 82)
    a = sum(j["flexor_travel_rest_mm"] for j in hand["tendon_model_at_2N"])
    b = hand["pull_rest_to_curl_mm"]
    label(15, 74, "Pull the line by hand", 11, bold=True)
    label(
        15,
        67,
        f"Mark the line at the guide. Expect about {a:.1f} mm from straight to rest, then {b:.2f} mm more for the curl.",
    )
    label(
        15,
        61,
        "These are geometric estimates. Stop at resistance. Check the pin positions before increasing tension.",
    )
    label(
        15,
        55,
        "Repeat with a white sleeve. Stop if it bunches, rubs the line or changes the return position.",
    )
    for y, name in [(44, "Bare"), (34, "With sleeve")]:
        label(15, y, name, 9, GREEN, True)
        for x, k in [(47, "To rest"), (99, "Extra to curl"), (162, "Return OK")]:
            label(x, y, k, 8, GREY)
            line(x + 19, y - 0.4, x + 39, y - 0.4)
    line(15, 19, 115, 19, COAL, 0.7)
    for x in range(15, 116, 10):
        line(x, 19, x, 19 + (4 if x in (15, 115) else 2), COAL, 0.35)
    label(122, 18, "100 mm    /    Check before use", 9, bold=True)
    c.showPage()
    c.save()
    page = pymupdf.open(PDF)[0]
    strokes = page.get_drawings()
    bar = [
        p["rect"].width / mm
        for p in strokes
        if abs((p.get("width") or 0) / mm - 0.7) < 0.001
    ]
    assert len(bar) == 1 and abs(bar[0] - 100) < 0.01
    dots = [p["rect"] for p in strokes if p["type"] == "f"]
    assert len(dots) == len(centers) == 9
    for r, (x, y) in zip(dots, centers):
        assert np.allclose(
            np.array([r.x0, page.rect.height - r.y1, r.x1, page.rect.height - r.y0])
            / mm,
            [x - 1, y - 1, x + 1, y + 1],
            atol=0.005,
        )
    print(PDF, "100 mm scale and nine projected pivot centers verified.")


if __name__ == "__main__":
    make()
