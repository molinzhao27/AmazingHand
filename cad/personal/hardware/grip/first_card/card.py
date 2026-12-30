"""first_print.pdf: one US Letter page to print, pull and log the lip coupon. Millimetres in, points out.

    cd cad/personal && python -m hardware.grip.first_card.card      # about 3 s, no HAND_OUT needed

Both parts and the slicer settings are read from first_print/plates/1_lip_coupon.3mf. The cord routes
come from hardware/assist/geometry.py and are checked against that mesh before anything is drawn.
"""

import json
import re
import sys
import zipfile
from functools import reduce
from pathlib import Path

import numpy as np
import trimesh as tm
import vtk
from PIL import Image
from reportlab.lib.colors import HexColor
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.utils import ImageReader
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas
from reportlab.platypus import Paragraph
from shapely import Polygon, box, unary_union
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy

from hardware.assist.geometry import BORE, LINE, Assist, side_view
from hardware.frames import LINKS

HERE = Path(__file__).resolve().parent
FIRST = HERE.parent / "first_print"
PLATE = FIRST / "plates/1_lip_coupon.3mf"
OUT = HERE / "first_print.pdf"

MM = 72 / 25.4
W, H, EDGE = 612, 792, 34
INK, SOFT, RULE, TINT = "#1C2B33", "#5A6870", "#B9C3C7", "#F1F4F4"
CUT, ASSIST, MAIN, ELASTIC, STOP, GO = "#D5DFDF", "#1F49C4", "#D8551B", "#6E7B82", "#B3202A", "#1E6B4A"
PLASTIC, STEEL = "#E6E3DA", "#7C878D"
KNOT, POCKET = 3.2, 4.2  # largest knot, pocket length

FONTS = Path("/System/Library/Fonts/Supplemental")
FACE, HEAVY = "Helvetica", "Helvetica-Bold"
if (FONTS / "Arial.ttf").exists():  # embedded, so every viewer and printer shows the same page
    FACE, HEAVY = "Arial", "Arial-Bold"
    pdfmetrics.registerFont(TTFont(FACE, FONTS / "Arial.ttf"))
    pdfmetrics.registerFont(TTFont(HEAVY, FONTS / "Arial Bold.ttf"))
    pdfmetrics.registerFontFamily(FACE, normal=FACE, bold=HEAVY, italic=FACE, boldItalic=HEAVY)


# --- Source data -----------------------------------------------------------------------------------

def plate():
    """Meshes standing on z = 0 and centred, plus settings, from the 3MF itself."""
    with zipfile.ZipFile(PLATE) as z:
        meshes = {}
        for n in z.namelist():
            if n.startswith("3D/Objects/"):
                t = z.read(n).decode()
                v = np.array(re.findall(r'<vertex x="([^"]+)" y="([^"]+)" z="([^"]+)"', t), float)
                f = np.array(re.findall(r'<triangle v1="(\d+)" v2="(\d+)" v3="(\d+)"', t), int)
                m = tm.Trimesh(v, f)
                b = m.bounds
                m.apply_translation([*-b.mean(0)[:2], -b[0, 2]])
                meshes[Path(n).name.split(".stl")[0]] = m
        conf = json.loads(z.read("Metadata/project_settings.config"))
        info = z.read("Metadata/slice_info.config").decode()
    one = lambda k: conf[k][0] if isinstance(conf[k], list) else conf[k]
    got = {k: one(k) for k in ("layer_height", "wall_loops", "sparse_infill_density", "brim_width", "enable_support",
                               "filament_type", "nozzle_temperature", "textured_plate_temp", "printer_settings_id")}
    got["grams"] = float(re.search(r'key="weight" value="([\d.]+)"', info)[1])
    got["minutes"] = int(re.search(r'key="prediction" value="(\d+)"', info)[1]) / 60
    want = {"layer_height": "0.16", "wall_loops": "4", "sparse_infill_density": "40%", "brim_width": "3", "enable_support": "0",
            "filament_type": "PETG", "printer_settings_id": "Anycubic Kobra X 0.4 nozzle"}
    if wrong := {k: got[k] for k, v in want.items() if got[k] != v}:
        raise SystemExit(f"plate settings differ from the README: {wrong}")
    return meshes, got


def prices():
    """One whole pack of pins and one whole spool of braid, from the order list."""
    text = (HERE.parent / "order/README.md").read_text()
    rows = {k: float(re.search(rf"^\| {k} \|.*?\| \$([\d.]+) \|", text, re.M)[1]) for k in ("H1", "H5")}
    if round(sum(rows.values()), 2) != 16.97:
        raise SystemExit(f"order list changed: {rows}")
    return rows


def routes():
    """Cord centrelines in the print frame of the coupon."""
    a = Assist()
    k, s = a.at["index"], a.at["index"].side
    part = json.loads((FIRST / "manifest.json").read_text())["parts"]["lip_coupon"]
    M = np.linalg.inv(np.array(part["print_to_hand"])) @ a.h.neutral[LINKS["index"][0]]
    put = lambda p: np.asarray(p, float) @ M[:3, :3].T + M[:3, 3]
    ku, ky, _ = k.knot
    cy, cz = k.lip_centre
    knot = np.array([s * ku, ky + KNOT / 2, -k.lip_z])
    inside = [[s * k.lip_u, cy, -k.lip_z - BORE + LINE], [s * ku, ky, -k.lip_z], knot]

    def pull(eye):
        side = side_view(k, eye, 0)[0]
        return put(np.vstack([np.column_stack([np.full(len(side), s * k.lip_u), side]), inside]))

    way = np.radians(60)
    tail0 = np.array([s * 3.7, ky + POCKET, -k.lip_z])
    out = np.array([s * 0.6, 0.8, 0])
    return {
        "straight": pull((-13.0, -k.disc)),
        "bent": pull((cy - 8 * np.cos(way), cz - 8 * np.sin(way))),
        "tail": put([knot, tail0, tail0 + out * 10]),
        "knot": put([knot])[0], "pin": put([[-6, 0, 0], [6, 0, 0]]),
    }


def check_routes(mesh, r, main, elastic):
    """Every cord must run through air. Returns the smallest gap from a centreline to plastic."""
    gaps = {}
    for name, path, radius in (("straight", r["straight"], LINE), ("bent", r["bent"], LINE), ("tail", r["tail"][1:], LINE),
                               ("main", main, LINE), ("elastic", elastic, 0.5), ("pin", r["pin"], 1.0)):
        pts = np.vstack([np.linspace(p, q, max(2, int(np.linalg.norm(q - p) / 0.15))) for p, q in zip(path, path[1:])])
        near = (pts > mesh.bounds[0] - 1).all(1) & (pts < mesh.bounds[1] + 1).all(1)
        d = -tm.proximity.signed_distance(mesh, pts[near])
        gaps[name] = round(float(d.min()), 2)
        if d.min() < radius - 0.07:  # mesh facets and the undrawn squash of a taut cord
            raise SystemExit(f"{name} runs into plastic: {gaps[name]} mm from its centre, needs {radius}")
    return gaps


# --- Shaded views ----------------------------------------------------------------------------------

class View:
    """Orthographic camera whose picture and labels share one scale."""

    def __init__(self, toward, up, centre, wide, high, scale):
        f = np.asarray(toward, float) / np.linalg.norm(toward)
        self.right = np.cross(f, up) / np.linalg.norm(np.cross(f, up))
        self.up, self.f, self.c = np.cross(self.right, f), f, np.asarray(centre, float)
        self.w, self.h, self.k = wide, high, scale  # points, points, points per mm

    def at(self, p):
        d = np.asarray(p, float) - self.c
        return np.array([d @ self.right * self.k + self.w / 2, d @ self.up * self.k + self.h / 2])

    def shot(self, solids, dots=5.5):
        ren = vtk.vtkRenderer()
        ren.SetBackground(1, 1, 1)
        for poly, color, lines in solids:
            norm = vtk.vtkPolyDataNormals()
            norm.SetInputData(poly)
            norm.SetFeatureAngle(28)
            norm.SplittingOn()
            rgb = HexColor(color).rgb()
            self._add(ren, norm, rgb, ambient=0.5, diffuse=0.6)
            if lines:
                e = vtk.vtkFeatureEdges()
                e.SetInputData(poly)
                e.SetFeatureAngle(28)
                e.BoundaryEdgesOff()
                e.NonManifoldEdgesOff()
                e.ColoringOff()
                self._add(ren, e, HexColor(INK).rgb(), ambient=1, diffuse=0, width=0.55 * dots)
        ren.RemoveAllLights()
        for (r, u, b), power in (((-0.5, 0.9, 1), 0.85), ((0.7, -0.6, 1), 0.45)):
            light = vtk.vtkLight()
            light.SetPositional(False)
            light.SetPosition(*(self.c + self.right * r + self.up * u - self.f * b))
            light.SetFocalPoint(*self.c)
            light.SetIntensity(power)
            ren.AddLight(light)
        cam = ren.GetActiveCamera()
        cam.ParallelProjectionOn()
        cam.SetFocalPoint(*self.c)
        cam.SetPosition(*(self.c - self.f * 200))
        cam.SetViewUp(*self.up)
        cam.SetParallelScale(self.h / 2 / self.k)
        cam.SetClippingRange(50, 400)
        win = vtk.vtkRenderWindow()
        win.SetOffScreenRendering(1)
        win.SetMultiSamples(8)
        win.SetSize(int(self.w * dots), int(self.h * dots))
        win.AddRenderer(ren)
        win.Render()
        grab = vtk.vtkWindowToImageFilter()
        grab.SetInput(win)
        grab.ReadFrontBufferOff()
        grab.Update()
        img = grab.GetOutput()
        x, y, _ = img.GetDimensions()
        return Image.fromarray(vtk_to_numpy(img.GetPointData().GetScalars()).reshape(y, x, -1)[::-1, :, :3].copy())

    @staticmethod
    def _add(ren, source, rgb, ambient, diffuse, width=1.0):
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(source.GetOutputPort())
        mapper.ScalarVisibilityOff()
        mapper.SetResolveCoincidentTopologyToPolygonOffset()
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        p = actor.GetProperty()
        p.SetColor(*rgb)
        p.SetAmbient(ambient)
        p.SetDiffuse(diffuse)
        p.SetLineWidth(width)
        ren.AddActor(actor)


def polydata(m):
    out, pts, cells = vtk.vtkPolyData(), vtk.vtkPoints(), vtk.vtkCellArray()
    pts.SetData(numpy_to_vtk(np.array(m.vertices), deep=1))
    n = len(m.faces)
    cells.SetData(numpy_to_vtkIdTypeArray(np.arange(0, 3 * n + 1, 3, dtype=np.int64), deep=1),
                  numpy_to_vtkIdTypeArray(np.array(m.faces, np.int64).ravel(), deep=1))
    out.SetPoints(pts)
    out.SetPolys(cells)
    return out


def cord(path, d):
    pts, line = vtk.vtkPoints(), vtk.vtkCellArray()
    line.InsertNextCell(len(path))
    for p in path:
        line.InsertCellPoint(pts.InsertNextPoint(*p))
    poly = vtk.vtkPolyData()
    poly.SetPoints(pts)
    poly.SetLines(line)
    t = vtk.vtkTubeFilter()
    t.SetInputData(poly)
    t.SetRadius(d / 2)
    t.SetNumberOfSides(28)
    t.CappingOn()
    t.Update()
    return t.GetOutput()


def ball(p, d):
    s = vtk.vtkSphereSource()
    s.SetCenter(*p)
    s.SetRadius(d / 2)
    s.SetThetaResolution(40)
    s.SetPhiResolution(40)
    s.Update()
    return s.GetOutput()


# --- Flat drawings from the mesh -------------------------------------------------------------------

def section(mesh, axis, at, u, v):
    """Cut faces of the mesh as polygons in the (u, v) plane."""
    o, n = np.zeros(3), np.zeros(3)
    o[axis], n[axis] = at, 1
    rings = [Polygon(np.column_stack([l @ u, l @ v])).buffer(0) for l in mesh.section(plane_origin=o, plane_normal=n).discrete]
    return reduce(lambda p, q: p.symmetric_difference(q), rings)


def silhouette(mesh, u, v):
    flat = [Polygon(q) for q in np.stack([mesh.triangles @ u, mesh.triangles @ v], -1)]
    return unary_union([q for q in flat if q.area > 1e-6]).buffer(0.005)


# --- Page ------------------------------------------------------------------------------------------

class Page:
    def __init__(self, path):
        self.c = Canvas(str(path), pagesize=(W, H), invariant=1)
        self.c.setTitle("First print: the lip coupon")
        self.c.setSubject("Unpowered print, hand pull and log card")

    def pen(self, color=INK, w=0.8, fill=None, dash=()):
        self.c.setStrokeColor(HexColor(color))
        self.c.setLineWidth(w)
        self.c.setDash(*dash)
        self.c.setLineCap(1)
        self.c.setLineJoin(1)
        if fill:
            self.c.setFillColor(HexColor(fill))

    def text(self, x, y, s, size=8, bold=False, color=INK, align="l"):
        self.c.setFillColor(HexColor(color))
        self.c.setFont(HEAVY if bold else FACE, size)
        {"l": self.c.drawString, "r": self.c.drawRightString, "c": self.c.drawCentredString}[align](x, y, s)

    def para(self, x, top, w, s, size=8, color=INK, lead=1.25, room=None):
        """Wrapped text hanging from `top`. Returns the y below it."""
        p = Paragraph(s, ParagraphStyle("p", fontName=FACE, fontSize=size, leading=size * lead, textColor=HexColor(color)))
        _, h = p.wrap(w, 999)
        if room and h > room + 0.1:
            raise SystemExit(f"text too tall by {h - room:.1f} pt: {s[:50]}")
        p.drawOn(self.c, x, top - h)
        return top - h

    def shape(self, g, put, fill=CUT, color=INK, w=0.7):
        self.pen(color, w, fill)
        for one in getattr(g, "geoms", [g]):
            path = self.c.beginPath()
            for ring in (one.exterior, *one.interiors):
                q = [put(p) for p in ring.coords]
                path.moveTo(*q[0])
                for p in q[1:]:
                    path.lineTo(*p)
                path.close()
            self.c.drawPath(path, stroke=1 if w else 0, fill=1 if fill else 0, fillMode=0)

    def line(self, pts, color=INK, w=0.8, dash=()):
        self.pen(color, w, dash=dash)
        path = self.c.beginPath()
        path.moveTo(*pts[0])
        for p in pts[1:]:
            path.lineTo(*p)
        self.c.drawPath(path)
        self.c.setDash()

    def arrow(self, a, b, color=INK, w=1.2, head=5):
        a, b = np.array(a, float), np.array(b, float)
        d = (b - a) / np.linalg.norm(b - a)
        n = np.array([-d[1], d[0]])
        self.line([a, b - d * head * 0.8], color, w)
        self.pen(color, 0.1, color)
        path = self.c.beginPath()
        path.moveTo(*b)
        path.lineTo(*(b - d * head + n * head * 0.42))
        path.lineTo(*(b - d * head - n * head * 0.42))
        path.close()
        self.c.drawPath(path, stroke=0, fill=1)

    def tick(self, x, y, s=9):
        self.pen(INK, 0.9)
        self.c.rect(x, y, s, s)

    def note(self, at, elbow, s, sub="", color=INK, align="l", size=8):
        """Label with a leader that ends in a dot on the drawing."""
        self.line([at, elbow], "#FFFFFF", 2.2)
        self.line([at, elbow], color, 0.7)
        self.pen(color, 0.5, color)
        self.c.circle(*at, 1.5, stroke=0, fill=1)
        x = elbow[0] + (3 if align == "l" else -3 if align == "r" else 0)
        self.text(x, elbow[1] - 2.6, s, size, True, color, align)
        if sub:
            self.text(x, elbow[1] - 11.6, sub, 7.2, False, SOFT, align)

    def heading(self, x, y, n, s):
        self.pen(INK, 0.1, INK)
        self.c.circle(x + 7, y + 3, 7.2, stroke=0, fill=1)
        self.text(x + 7, y, n, 9, True, "#FFFFFF", "c")
        self.text(x + 19, y - 0.4, s, 11, True)


def side_cap(p, x, y, w, h, color):
    p.pen(color, 0.1, color)
    p.c.roundRect(x, y, w, h, 2, stroke=0, fill=1)


def drawings(p, L, R, top, coupon, r):
    """Shaded view and two cuts, all palm side up with the knuckle on the left."""
    main = np.array([[0, -24.5, 1.70], [0, 21.0, 1.70]])
    elastic = np.array([[0, -21.0, 9.09], [0, 21.0, 8.80]])
    gaps = check_routes(coupon, r, main, elastic)

    v = View((60, 34, 46), (0, 0, -1), (0, -1.2, 5.0), 304, 206, 6.7)
    x, y = L, top - 226
    p.c.drawImage(ImageReader(v.shot([
        (polydata(coupon), PLASTIC, True), (cord(r["pin"], 2.0), STEEL, True), (cord(main, 0.5), MAIN, False),
        (cord(elastic, 1.0), ELASTIC, False), (cord(r["straight"], 0.5), ASSIST, False), (cord(r["tail"], 0.5), ASSIST, False),
        (ball(r["knot"], KNOT), ASSIST, False)])), x, y, v.w, v.h)
    at = lambda q: tuple(v.at(q) + (x, y))
    p.text(L, top - 14, "How the cords run", 11, True)
    p.text(L, top - 25, "Enlarged, palm side up", 7.6, color=SOFT)
    a = at(r["straight"][0] * 0.9 + r["straight"][1] * 0.1)
    p.note(a, (a[0], a[1] + 60), "Assist braid 0.5 mm", "the one you pull", ASSIST)
    a = at([-2.3, -5.2, 0.6])
    p.note(a, (a[0] - 14, a[1] + 52), "Slot and lip", "", INK)
    a = at([0, 20, 1.7])
    p.note(a, (a[0], a[1] + 22), "Main braid 0.5 mm", "", MAIN, "r")
    a = at([0, -20, 9.09])
    p.note(a, (a[0], a[1] - 26), "Elastic 1.0 mm", "back tunnel", ELASTIC)
    a = at(r["pin"][0])
    p.note(a, (a[0], a[1] - 54), "Pin 2 \u00d7 12 mm", "in the 2.2 mm knuckle hole", INK)
    a = at(r["knot"] + [-1.3, 0, -0.6])
    p.note(a, (a[0], a[1] - 70), "Knot", "in side pocket", ASSIST)
    a = at(r["tail"][-1] * 0.8 + r["tail"][1] * 0.2)
    p.note(a, (a[0], a[1] - 40), "Tail", "angled hole", ASSIST, "r")

    x0, k = L + 318, 5.3
    cx, cy, sy = x0 + 124, top - 61, top - 193
    p.text(x0, top - 14, "Cut open, seen from the palm", 9, True)
    along, across, palm = np.eye(3)[1], np.eye(3)[0], -np.eye(3)[2]
    flat = lambda q: (cx + q[0] * k, cy + q[1] * k)
    cut = section(coupon, 2, 2.25, along, across)
    p.shape(cut, flat)
    p.shape(box(-5.4, -1.45, -2.95, -0.7).intersection(cut), flat, STOP, STOP, 0.4)
    on = lambda path: [flat((q[1], q[0])) for q in path]
    p.line(on(main * [1, 0.86, 1]), MAIN, 0.5 * k)
    p.line(on(r["straight"]), ASSIST, 0.5 * k)
    p.line(on(r["tail"]), ASSIST, 0.5 * k)
    p.pen(ASSIST, 0.1, ASSIST)
    p.c.circle(*flat((r["knot"][1], r["knot"][0])), KNOT / 2 * k, stroke=0, fill=1)
    p.note(flat((-4.2, -1.1)), (flat((-4.2, 0))[0], cy - 47), "Watch this 0.5 mm wall", "", STOP, "r")
    a = flat((r["knot"][1], r["knot"][0] - 0.8))
    p.note(a, (a[0], cy - 47), "Knot", "", ASSIST)

    p.text(x0, sy + 64, "Side view", 9, True)
    side = lambda q: (cx + q[0] * k, sy + (q[1] + 5.5) * k)
    edge = lambda path: [side((q[1], -q[2])) for q in path]
    p.shape(section(coupon, 0, float(r["straight"][0][0]), along, palm), side)
    for name in ("straight", "bent"):
        line = edge(r[name])
        p.line(line, ASSIST, 0.5 * k)
        d = np.subtract(line[0], line[1]) / np.linalg.norm(np.subtract(line[0], line[1]))
        p.arrow(np.array(line[0]) - d * 2, np.array(line[0]) + d * 9, ASSIST, 0.5 * k, 10)
    pin = side((r["pin"][0][1], -r["pin"][0][2]))
    p.pen(INK, 0.6, STEEL)
    p.c.circle(*pin, k, fill=1)
    p.text(x0, side((0, 0))[1] + 9, "straight out", 8, True, ASSIST)
    bx, by = edge(r["bent"])[0]
    p.text(bx + 8, by + 2, "bent 60\u00b0 towards the palm", 8, True, ASSIST)
    (jx, jt), (_, jb) = side((9.6, 0)), side((9.6, -11.01))
    for y in (jt + 0.8, jb - 5.8):
        side_cap(p, jx, y, 6.7 * k, 5, STEEL)
    p.text(jx + 3.35 * k, (jt + jb) / 2 + 2, "clamp", 7.6, True, INK, "c")
    return gaps


def steps(p, L, y, conf, pins):
    cols = [(L, 124), (L + 134, 138), (L + 282, 118), (L + 410, 134)]
    for x, _ in cols[1:]:
        p.line([(x - 7, y + 8), (x - 7, y - 164)], RULE, 0.6)

    x, w = cols[0]
    p.heading(x, y, "1", "Print")
    p.text(x, y - 16, "1_lip_coupon.3mf", 8, True)
    rows = (("Printer", "Kobra X, 0.4 mm"), ("Plastic", f"{conf['filament_type']}, {conf['grams']:.0f} g"),
            ("Layers", f"{conf['layer_height']} mm"), ("Walls, infill", f"{conf['wall_loops']}, {conf['sparse_infill_density']}"),
            ("Brim", f"{conf['brim_width']} mm"), ("Supports", "none"),
            ("Nozzle, bed", f"{conf['nozzle_temperature']}, {conf['textured_plate_temp']} \u00b0C *"), ("Time", f"about {round(conf['minutes'], -1):.0f} min"))
    for i, (a, b) in enumerate(rows):
        yy = y - 29 - i * 11.3
        p.text(x, yy, a, 8, color=SOFT)
        p.text(x + 52, yy, b, 8, True)
    p.para(x, y - 114, w, "* Stock preset. The slicer warns that this bed is hot, so follow your spool\u2019s label. "
           "Keep the parts as they lie. Timelapse off.", 7.6, SOFT, room=50)

    x, w = cols[1]
    p.heading(x, y, "2", "Fit the pin")
    yy = p.para(x, y - 8, w, "Deburr a 2 mm pin. Try it in all five holes and tick one box in each row.", room=32)
    k, lab = 3.04, 30
    v = View((-60, 0, -42), (0, 0, 1), (0, 0, 5), w - lab, 42, k)
    p.c.drawImage(ImageReader(v.shot([(polydata(pins), PLASTIC, True)])), x + lab, yy - 45, v.w, v.h)
    base = yy - 45
    for i in range(5):
        cx = x + lab + v.at([2.5, 7 * i - 14, 5])[0]
        p.text(cx, base - 8, f"{1.9 + 0.1 * i:.1f}", 8, True, align="c")
        for j in range(2):
            p.tick(cx - 5, base - 24 - 14 * j, 10)
    for s, d in (("mm", 8), ("grips", 22), ("spins", 36)):
        p.text(x, base - d, s, 8, d > 8, SOFT if d == 8 else INK)
    p.para(x, base - 43, w, "Drawn so that 2 notches grip and 4 spin. The knuckle has the 4-notch size. Finish the holes in plate 2 to match your result.", 7.6, SOFT, room=40)

    x, w = cols[2]
    p.heading(x, y, "3", "Thread and knot")
    yy = p.para(x, y - 8, w, "Stiffen the braid end with a drop of glue. Let it dry.", room=32)
    yy = p.para(x, yy - 4, w, "Go in at the <b>slot</b>, out at the <b>side pocket</b>, then out through the <b>angled hole</b>.", room=32)
    yy = p.para(x, yy - 4, w, "Tie a knot and draw it back into the pocket.", room=22)
    d = KNOT * MM
    p.pen(ASSIST, 0.8)
    p.c.circle(x + 6, yy - 13, d / 2, fill=0)
    p.para(x + 18, yy - 4, w - 18, "True size: the knot must fit in this 3.2 mm ring.", 7.6, SOFT, room=22)
    p.para(x, yy - 32, w, "<b>Blocked?</b> Stop and note where. Never drill the 1.2 mm holes.", room=32)

    x, w = cols[3]
    p.heading(x, y, "4", "Pull by hand")
    yy = p.para(x, y - 8, w, "Clamp the plain end. Zero the scale. Wear eye protection. Keep face and fingers out of the line of pull.", room=42)
    yy = p.para(x, yy - 3, w, "Pull slowly to 2 N, then 5 N. Tally 20 pulls each way. <b>Never go past 5 N.</b>", room=22)
    a, b, c = x + 40, x + 74, x + w
    y0 = yy - 14
    p.text((a + b) / 2, y0 + 2, "2 N, 200 g", 6.8, True, align="c")
    p.text((b + c) / 2, y0 + 2, "5 N, 500 g", 6.8, True, align="c")
    for i, s in enumerate(("straight", "bent 60\u00b0")):
        yb = y0 - 19 * (i + 1)
        p.text(x, yb + 6, s, 8)
        p.pen(INK, 0.8)
        p.c.rect(a, yb, b - a, 19)
        p.c.rect(b, yb, c - b, 19)
        p.text(c - 3, yb + 3, "of 20", 6.8, color=SOFT, align="r")
    p.para(x, y0 - 43, w, "Then check that these slide through:", 8, room=22)
    yy = y0 - 65
    p.tick(x, yy)
    p.text(x + 13, yy + 1.4, "main braid", 8)
    p.tick(x + 66, yy)
    p.text(x + 79, yy + 1.4, "elastic", 8)
    p.para(x, yy - 3, w, "No elastic yet? Leave it blank and hold plate 2.", 7.6, SOFT, room=22)


def verdict(p, L, R, y, h):
    gap, w = 10, (R - L - 10) / 2
    for x, color, word, rule, body, then in (
        (L, GO, "GO", "all of these",
         "One hole grips the pin and one lets it spin. Both directions held 20 pulls at 5 N with no mark and no movement. "
         "Main braid and elastic slide through.", "Print plate 2."),
        (L + w + gap, STOP, "STOP", "any one of these",
         "The thin wall splits, whitens or lifts. The knot moves. The braid fuzzes. A cord does not pass.",
         "Stop pulling. Do not print plate 2. Mark the spot above and take a photo.")):
        p.pen(color, 1.4)
        p.c.roundRect(x, y, w, h, 4)
        p.tick(x + 10, y + h - 21, 12)
        p.text(x + 28, y + h - 20, word, 14, True, color)
        p.text(x + (55 if word == "GO" else 73), y + h - 20, rule, 8.5, color=SOFT)
        p.para(x + 10, y + h - 25, w - 20, f"{body} <b>{then}</b>", 8.5, room=h - 29)


def log(p, L, R, y):
    p.text(L, y, "What happened", 11, True)
    p.text(R, y, "5 N (500 g) is a provisional ceiling, not a load rating. A pass does not raise it.", 8, True, align="r")
    names = ("Spool", "Nozzle / bed used, \u00b0C", "Print time, min", "Knot width, mm", "Highest pull, g")
    gap = 6
    w = (R - L - gap * 4) / 5
    for i, s in enumerate(names):
        x = L + i * (w + gap)
        p.pen(INK, 0.8)
        p.c.rect(x, y - 38, w, 31)
        p.text(x + 4, y - 15.5, s, 7.2, color=SOFT)
    p.text(L, y - 53, "Marks, movement, and where", 7.6, color=SOFT)
    p.line([(L + 104, y - 54), (R, y - 54)], INK, 0.5)
    p.line([(L, y - 73), (R, y - 73)], INK, 0.5)


def footer(p, L, R, y, meshes, cost):
    """True-size bar and outlines on the left, money on the right. `y` is the top rule."""
    p.line([(L, y), (R, y)], INK, 1.2)
    p.text(L, y - 13, "True-size check", 9, True)
    p.para(L, y - 17, 104, "Print this page at 100 %. The bar must measure 50 mm. Then lay the parts on their outlines. This checks shape, not hole fit.",
           7.4, SOFT, room=50)
    x = L + 116
    across = -np.eye(3)[0]
    place = lambda cx, cy: lambda q: (cx + q[0] * MM, cy + q[1] * MM)
    p.shape(silhouette(meshes["lip_coupon"], np.eye(3)[1], across), place(x + 16.4 * MM, y - 26), TINT, INK, 0.7)
    p.text(x + 16.4 * MM + 8, y - 28.5, "lip coupon", 7.4, color=SOFT, align="c")
    p.shape(silhouette(meshes["pin_fit_coupon"], np.eye(3)[1], across), place(x + 53.5 * MM, y - 15), TINT, INK, 0.7)
    p.text(x + 53.5 * MM, y - 17.5, "pin coupon", 7.4, color=SOFT, align="c")
    bx, by = x + 37 * MM, y - 56
    p.line([(bx, by), (bx + 50 * MM, by)], INK, 1)
    for i in range(51):
        t = 7 if i % 10 == 0 else 4.5 if i % 5 == 0 else 2.8
        p.line([(bx + i * MM, by), (bx + i * MM, by + t)], INK, 0.5)
    for i in range(0, 51, 10):
        p.text(bx + i * MM, by + 9, str(i) if i < 50 else "50 mm", 6.8, align="c")
    x = R - 154
    p.text(x, y - 13, f"To buy: ${sum(cost.values()):.2f}", 9, True)
    p.para(x, y - 17, 154, f"One whole pack of 2 mm pins (${cost['H1']:.2f}) and one whole spool of 0.50 mm PE braid (${cost['H5']:.2f}). "
           "Not included: filament, 1.0 mm elastic, scale, clamp and other tools, tax, shipping.", 7.4, SOFT, room=50)


def build(path=OUT):
    meshes, conf = plate()
    p = Page(path)
    L, R = EDGE, W - EDGE
    p.text(L, 739, "First print: the lip coupon", 22, True)
    p.text(L, 724, "A small print and a gentle pull by hand. No motors, no electronics. It decides whether you print plate 2.", 9, color=SOFT)
    p.text(R - 122, 742, "Date", 8, color=SOFT)
    p.line([(R - 100, 741), (R, 741)], INK, 0.6)
    p.line([(L, 715), (R, 715)], INK, 1.2)
    gaps = drawings(p, L, R, 715, meshes["lip_coupon"], routes())
    p.line([(L, 482), (R, 482)], INK, 1.2)
    steps(p, L, 465, conf, meshes["pin_fit_coupon"])
    verdict(p, L, R, 226, 66)
    log(p, L, R, 208)
    footer(p, L, R, 123, meshes, prices())
    p.text(L, 40, "Settings and shapes come from first_print/plates/1_lip_coupon.3mf. Checked in CAD and slicer only. "
           "Not yet printed or pulled as of 2026-12-30.", 7.2, color=SOFT)
    p.c.showPage()
    p.c.save()
    return gaps


if __name__ == "__main__":
    print("gap from cord or pin centre to plastic, mm:", build(sys.argv[1] if len(sys.argv) > 1 else OUT))
