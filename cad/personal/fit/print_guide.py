"""Two US Letter pages for checking the hand size on paper at 1:1.

Page 1 is the open hand seen from the back, page 2 the rest pose seen from the
thumb side. Both outlines are parallel projections of the committed STL files.
Run with --check to measure an existing PDF against the models.
"""

import argparse
from pathlib import Path
import sys

import numpy as np
import trimesh
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import letter
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas
from shapely import STRtree, points, polygons, union_all
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import linemerge, unary_union

PERSONAL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PERSONAL))
from rig import NAMES, Hand  # noqa: E402

PDF = PERSONAL.parents[1] / "output/pdf/right_hand_fit.pdf"
INK, SOFT, SKIN, ACCENT = map(HexColor, ("#1d2b31", "#66757b", "#eaf0ef", "#b9501c"))

# Page positions in mm from the lower left corner.
MARGIN = 14.0
WRIST = 34.0
RULER = 194.0
VIEWS = {
    # name: horizontal axis, axis pointing toward the viewer with sign, page x of the origin
    "spread": (0, (2, 1), 110.0),
    "rest": (2, (0, -1), 126.0),
}


class View:
    """Parallel projection of one pose. y = 0 is the wrist end of the outline."""

    def __init__(self, name):
        axis, (deep, sign), self.x = VIEWS[name]
        self.name = name
        self.mesh = trimesh.load(PERSONAL / f"models/{name}.stl")
        self.base = self.mesh.bounds[0, 1]
        self.p = self.flat(self.mesh.vertices, axis)
        self.depth = sign * self.mesh.vertices[:, deep]
        self.triangles = polygons(self.p[self.mesh.faces])
        # The small grid closes rounding gaps between neighbouring triangles.
        shape = union_all(self.triangles, grid_size=1e-4)
        if shape.geom_type != "Polygon":
            raise ValueError(f"{name}: expected one outline")
        # Keep real openings, such as the one between thumb and index at rest.
        gaps = [r for r in shape.interiors if Polygon(r).area > 0.05]
        self.outline = Polygon(shape.exterior, gaps)
        self.facing = sign * self.mesh.face_normals[:, deep]
        self.tips = {}
        hand = Hand()
        for n, joints in hand.landmarks(name).items():
            a, b = self.flat(joints[-2:], axis)
            u = (b - a) / np.linalg.norm(b - a)
            near = self.p[np.linalg.norm(self.mesh.vertices - joints[-1], axis=1) < 12]
            self.tips[n] = near[np.argmax(near @ u)], u, near[:, 1].max()

    def flat(self, v, axis):
        return np.c_[v[:, axis], v[:, 1] - self.base]

    def front(self, pts):
        """Depth of the surface nearest the viewer at each point."""
        hit, tri = STRtree(self.triangles).query(points(pts), predicate="intersects")
        faces = self.mesh.faces[tri]
        a, b, c = np.moveaxis(self.p[faces], 1, 0)
        e1, e2, q = b - a, c - a, pts[hit] - a
        det = e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]
        ok = np.abs(det) > 1e-9
        e1, e2, q, det, z = e1[ok], e2[ok], q[ok], det[ok], self.depth[faces[ok]]
        s = (q[:, 0] * e2[:, 1] - q[:, 1] * e2[:, 0]) / det
        t = (e1[:, 0] * q[:, 1] - e1[:, 1] * q[:, 0]) / det
        out = np.full(len(pts), -np.inf)
        np.maximum.at(out, hit[ok], z[:, 0] + s * (z[:, 1] - z[:, 0]) + t * (z[:, 2] - z[:, 0]))
        return out

    def folds(self, step=4.0, shortest=14.0, clear=3.0):
        """Visible edges where one digit passes at least `step` mm in front of the next surface."""
        m = self.mesh
        toward = self.facing[m.face_adjacency] > 0
        turn = toward[:, 0] != toward[:, 1]
        edges, toward = m.face_adjacency_edges[turn], toward[turn]
        apex = m.face_adjacency_unshared[turn][np.arange(len(edges)), np.where(toward[:, 0], 0, 1)]
        mid, d = self.p[edges].mean(1), self.depth[edges].mean(1)
        along = self.p[edges[:, 1]] - self.p[edges[:, 0]]
        out = np.c_[-along[:, 1], along[:, 0]]
        out /= np.maximum(np.linalg.norm(out, axis=1), 1e-9)[:, None]
        out *= -np.sign(np.sum(out * (self.p[apex] - mid), axis=1))[:, None]
        keep = self.outline.buffer(-0.4).contains(points(mid))
        keep &= self.front(mid) < d + 0.6
        keep &= self.front(mid + 0.4 * out) < d - step
        lines = linemerge([LineString(self.p[e]) for e in edges[keep]])
        lines = getattr(lines, "geoms", [lines])
        # Leave out fragments and lines that only shadow the outline, but keep a
        # short one that joins the outer edge to an opening.
        rims = [self.outline.exterior, *self.outline.interiors]
        rim = self.outline.boundary
        kept = []
        for group in unary_union([g.buffer(0.02) for g in lines]).geoms:
            part = [g for g in lines if g.intersects(group)]
            far = max(rim.distance(points(np.array(g.coords))).max() for g in part)
            if sum(r.distance(group) < 1 for r in rims) > 1:
                kept += part
            elif far > clear:
                kept += [g for g in part if g.length > shortest]
        return [np.array(g.coords) for g in kept]


class Page:
    def __init__(self, c, view):
        self.c, self.v = c, view

    def line(self, pts, color=INK, width=0.25, dash=(), close=False, cap=1):
        c = self.c
        c.setStrokeColor(color)
        c.setLineWidth(width * mm)
        c.setLineCap(0 if dash else cap)
        c.setLineJoin(1)
        c.setDash([d * mm for d in dash])
        c.drawPath(self.path(pts, close))

    def path(self, pts, close=False):
        return self.trace(self.c.beginPath(), pts, close)

    @staticmethod
    def trace(path, pts, close):
        for i, (x, y) in enumerate(pts):
            (path.lineTo if i else path.moveTo)(x * mm, y * mm)
        if close:
            path.close()
        return path

    def text(self, x, y, s, size=9.5, color=INK, bold=False, align="Left"):
        self.c.setFillColor(color)
        self.c.setFont("Helvetica-Bold" if bold else "Helvetica", size)
        draw = {"Left": self.c.drawString, "Right": self.c.drawRightString,
                "Center": self.c.drawCentredString}[align]
        draw(x * mm, y * mm, s)

    def place(self, pts):
        return np.asarray(pts) + [self.v.x, WRIST]

    def hand(self):
        shape = self.v.outline
        rings = [self.place(r.coords)[:-1] for r in (shape.exterior, *shape.interiors)]
        path = self.c.beginPath()
        for ring in rings:
            self.trace(path, ring, True)
        self.c.setFillColor(SKIN)
        self.c.drawPath(path, stroke=0, fill=1, fillMode=0)
        for ring in rings:
            self.line(ring, width=0.35, close=True)

    def ruler(self, length):
        """Runs up from the wrist line, with the first 100 mm as the scale check."""
        self.line([(RULER, WRIST), (RULER, WRIST + length)], width=0.2)
        self.line([(RULER, WRIST), (RULER, WRIST + 100)], width=1, cap=0)
        self.text(RULER + 5.2, WRIST + length + 3.4, "mm", 8.5, SOFT)
        for y in range(0, length + 1, 5):
            size = 4 if y % 50 == 0 else 2.6 if y % 10 == 0 else 1.5
            self.line([(RULER, WRIST + y), (RULER + size, WRIST + y)], width=0.2)
            if y % 50 == 0:
                self.text(RULER + 5.2, WRIST + y - 1.1, str(y), 8.5, bold=y == 100)

    def bar(self):
        x, y = MARGIN, 17.0
        self.line([(x, y), (x + 100, y)], width=1, cap=0)
        for i in range(0, 101, 10):
            size = 3 if i % 50 == 0 else 1.8
            self.line([(x + i, y), (x + i, y + size)], width=0.2)
        self.text(x + 104, y - 0.2, "100 mm", 8.5, bold=True)

    def wrist(self):
        self.line([(MARGIN, WRIST), (RULER, WRIST)], ACCENT, 0.35)
        self.text(MARGIN, WRIST + 2, "Wrist crease here", 9.5, ACCENT, True)

    def level(self, start, y, label, color=SOFT):
        self.line([(start, WRIST + y), (RULER, WRIST + y)], color, 0.2, (0.8, 0.8))
        self.text(RULER - 2, WRIST + y + 1.4, label, 9, color, color is ACCENT, "Right")

    def beyond(self, name):
        """Two marks past a fingertip, 5 and 10 mm along the finger."""
        tip, u, _ = self.v.tips[name]
        side = np.array([-u[1], u[0]])
        for reach in (5, 10):
            p = self.place(tip + reach * u)
            self.line([p - 3 * side, p + 3 * side], SOFT, 0.2)

    def head(self, title, lines):
        self.text(MARGIN, 262, title, 19, bold=True)
        for i, s in enumerate(lines):
            self.text(MARGIN, 255 - 5 * i, s, 10)
        self.text(RULER + 9, 264.4, "Print at 100% / Actual size", 9.5, ACCENT, True, "Right")
        self.text(RULER + 9, 259.9, "Both thick bars must measure 100 mm", 8.5, SOFT, align="Right")


def open_page(c, view):
    p = Page(c, view)
    p.hand()
    tops = {n: t[2] for n, t in view.tips.items()}
    x = {n: view.x + t[0][0] for n, t in view.tips.items()}
    p.wrist()
    p.level(x["middle"], tops["middle"], f"Middle {tops['middle']:.0f}")
    p.level(x["index"], tops["ring"], f"Index and ring {tops['ring']:.0f}", ACCENT)
    p.level(x["little"], tops["little"], f"Little {tops['little']:.0f}")
    # Pick out the ring fingertip on the true outline.
    tip = Point(view.tips["ring"][0])
    arc = view.outline.exterior.intersection(tip.buffer(11))
    arc = linemerge(arc) if arc.geom_type != "LineString" else arc
    p.line(p.place(arc.coords), ACCENT, 0.8)
    for n in NAMES:
        p.beyond(n)
    p.ruler(200)
    p.bar()
    p.head("Right hand, open", [
        "Lay your right hand palm down with the crease on the orange line.",
        "Spread your fingers to match. Marks past each tip are 5 and 10 mm.",
    ])


def rest_page(c, view):
    p = Page(c, view)
    p.hand()
    for pts in view.folds():
        p.line(p.place(pts), SOFT, 0.25)
    p.wrist()
    tip = max(view.tips.values(), key=lambda t: t[2])
    p.level(view.x + tip[0][0], tip[2], f"Reach {tip[2]:.0f}")
    p.ruler(200)
    p.bar()
    p.head("Right hand, at rest", [
        "Stand your right hand on its little-finger edge, palm facing left.",
        "Let the fingers curl on their own, then look straight down.",
    ])


def build(path, views):
    path.parent.mkdir(parents=True, exist_ok=True)
    c = canvas.Canvas(str(path), pagesize=letter, invariant=1)
    c.setTitle("Right hand size check, actual size")
    c.setViewerPreference("PrintScaling", "None")
    for view, page in zip(views, (open_page, rest_page)):
        page(c, view)
        c.showPage()
    c.save()


def check(path, views):
    """Read the drawn paths back from the PDF and compare them with the STL in mm."""
    import pymupdf

    doc = pymupdf.open(path)
    assert len(doc) == 2
    for page, view in zip(doc, views):
        size = np.array([page.rect.width, page.rect.height]) / mm
        assert np.allclose(size, [215.9, 279.4], atol=0.01), size
        drawn = page.get_drawings()
        fill = [d for d in drawn if "f" in d["type"]]
        assert len(fill) == 1
        rings = [[]]
        for item in fill[0]["items"]:
            if rings[-1] and item[1] != rings[-1][-1]:
                rings.append([])
            rings[-1] += [item[1], item[2]] if not rings[-1] else [item[2]]
        rings = [np.array(r) / mm for r in rings]
        rings = [np.c_[r[:, 0] - view.x, size[1] - r[:, 1] - WRIST] for r in rings]
        assert len(rings) == 1 + len(view.outline.interiors)
        q = rings[0]
        off = Polygon(q, rings[1:]).boundary.hausdorff_distance(view.outline.boundary)
        # Every vertex of the mesh lies inside, and the extents match the raw STL.
        extent = np.abs(np.r_[q.min(0) - view.p.min(0), q.max(0) - view.p.max(0)]).max()
        assert off < 0.02 and extent < 0.02, (off, extent)
        thick = [d["rect"] for d in drawn
                 if d["type"] == "s" and abs(d["width"] / mm - 1) < 0.01]
        bars = sorted(max(r.width, r.height) / mm for r in thick)
        assert len(bars) == 2 and np.allclose(bars, 100, atol=0.01), bars
        ink = pymupdf.Rect()
        for r in [d["rect"] for d in drawn] + [pymupdf.Rect(b[:4]) for b in page.get_text("blocks")]:
            ink = r if ink.is_empty and ink.width <= 0 and ink.height <= 0 else pymupdf.Rect(
                min(ink.x0, r.x0), min(ink.y0, r.y0), max(ink.x1, r.x1), max(ink.y1, r.y1))
        gap = np.array([ink.x0, ink.y0, page.rect.x1 - ink.x1, page.rect.y1 - ink.y1]) / mm
        assert gap.min() > 10, gap
        print(f"{view.name}: outline {np.ptp(q, 0).round(2)} mm, worst error {off:.4f} mm, "
              f"bars {np.round(bars, 3)} mm, margins {gap.round(1)} mm")
        print("  tips above wrist line:", {n: round(float(t[2]), 2) for n, t in view.tips.items()})


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out", type=Path, default=PDF)
    cli.add_argument("--check", action="store_true", help="measure the PDF without rebuilding it")
    args = cli.parse_args()
    views = [View(n) for n in VIEWS]
    if not args.check:
        build(args.out, views)
    check(args.out, views)
