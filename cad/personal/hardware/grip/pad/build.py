"""Parametric CAD of the removable palm backing: a thin PETG saddle and its 2 mm EVA face.

    python build.py [--palm palm_10.stl] [--out DIR]     # about 20 s, needs no cache

Inputs: params.json (sizes), fit.json (contour and outline from fit.py) and the committed palm print,
used only to find the underside of each knuckle base. Everything is in assembled REST mm. The one
exception is stl/palm_core_print.stl, turned to stand on its wrist edge.
"""
import argparse
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh as tm
from scipy.interpolate import RectBivariateSpline
from shapely.geometry import LineString, Point, Polygon

HERE = Path(__file__).resolve().parent
CAD = HERE.parents[2]
P = json.loads((HERE / "params.json").read_text())
FIT = json.loads((HERE / "fit.json").read_text())
SURF = RectBivariateSpline(FIT["grid_x"], FIT["grid_y"], FIT["outer_z"])
FACE_XY, CORE_XY = FIT["face_xy"], FIT["core_xy"]


def palm_mesh(path=None):
    if path:
        return tm.load_mesh(path)
    p = json.loads((CAD / "hardware/assembly/hand_10.json").read_text())["parts"]["palm_10"]
    return tm.load_mesh(CAD / p["stl"]).apply_transform(np.array(p["print_to_hand"]))


def outer(lift=0.0):
    """Exact bicubic interpolation of the fitted grid. Rows run along Y so the normal points to the back."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
    from OCP.GeomAPI import GeomAPI_PointsToBSplineSurface
    from OCP.gp import gp_Pnt
    from OCP.TColgp import TColgp_Array2OfPnt
    gx, gy, z = FIT["grid_x"], FIT["grid_y"], FIT["outer_z"]
    net = TColgp_Array2OfPnt(1, len(gx), 1, len(gy))
    for i, x in enumerate(gx):
        for j, y in enumerate(gy):
            net.SetValue(i + 1, j + 1, gp_Pnt(x, y, z[i][j] + lift))
    make = GeomAPI_PointsToBSplineSurface()
    make.Interpolate(net)
    return cq.Face(BRepBuilderAPI_MakeFace(make.Surface(), 1e-6).Face())


def above(lift, height):
    """Everything from `lift` over the palm contour up to `height` more."""
    return cq.Solid.extrudeLinear(outer(lift), cq.Vector(0, 0, height))


def prism(ring, z0=-40.0, z1=20.0):
    w = cq.Wire.makePolygon([cq.Vector(x, y, z0) for x, y in ring], close=True)
    return cq.Solid.extrudeLinear(w, [], cq.Vector(0, 0, z1 - z0))


def bar(x0, x1, profile):
    """Polygon in (y, z), extruded in x."""
    w = cq.Wire.makePolygon([cq.Vector(x0, y, z) for y, z in profile], close=True)
    return cq.Solid.extrudeLinear(w, [], cq.Vector(x1 - x0, 0, 0))


def ramped(x0, x1, y0, y1, z0, z1, floor):
    """A stub with a 45 degree rear ramp, so it prints without support when the pad stands on its wrist edge."""
    return bar(x0, x1, [(y0 - (z0 - floor), floor), (y0, z0), (y1, z1), (y1, -40), (y0 - (z0 - floor), -40)])


def seat_plane(palm, x0, x1, y0, y1):
    """Heights at the front and rear of a seat, `seat_gap` clear of the base above it."""
    X, Y = np.meshgrid(np.linspace(x0, x1, 7), np.linspace(y0, y1, 7))
    o = np.c_[X.ravel(), Y.ravel(), np.full(X.size, -30.0)]
    hit, ray, _ = palm.ray.intersects_location(o, np.tile([0, 0, 1.0], (len(o), 1)), multiple_hits=False)
    if len(hit) < 0.8 * len(o):
        raise SystemExit(f"no knuckle base above the seat at x {x0}..{x1}, y {y0}..{y1}")
    # Ignore rays that pass up a cable hole or an edge break. Nothing may hang lower than the flat.
    flat = np.abs(hit[:, 2] - np.median(hit[:, 2])) < 1.0
    if flat.sum() < 0.6 * len(o) or (hit[~flat, 2] < hit[flat, 2].min()).any():
        raise SystemExit(f"the base is not flat above the seat at x {x0}..{x1}, y {y0}..{y1}")
    b = np.polyfit(hit[flat, 1], hit[flat, 2], 1)[0]
    c = (hit[flat, 2] - b * hit[flat, 1]).min() - P["seat_gap"]
    return c + b * y0, c + b * y1


def fork():
    """Two tines over the 5.6 mm middle-ring rod. Returns the solid in the hand frame."""
    f = P["fork"]
    a, b = np.array(f["rod_a"]), np.array(f["rod_b"])
    u = (b - a) / np.linalg.norm(b - a)
    c = a + (b - a) * (f["x"] - a[0]) / (b[0] - a[0])
    r = f["rod_d"] / 2
    s, t, k = r + f["gap"], f["tine"], f["catch"]
    e = np.sqrt(r * r - (s - k) ** 2) + 0.15      # catch starts just past the rod's flank
    side = [(s, -f["slot_mm"] + 1.0), (s, e - 0.5 * k), (s - k, e), (s - k, e + 0.7), (s + 0.25, e + 2.4),
            (s + t, e + 2.4), (s + t, -30)]
    ring = [(s - 1.0, -f["slot_mm"])] + side + [(-v, w) for v, w in side[::-1]] + [(1.0 - s, -f["slot_mm"])]
    v = np.cross([0, 0, 1], u)
    w = f["width"]
    plane = cq.Plane(origin=tuple(c - u * w / 2), xDir=tuple(v / np.linalg.norm(v)), normal=tuple(u))
    solid = cq.Workplane(plane).polyline(ring).close().extrude(w).val()
    # low 45 degree web on the wrist side of the fork
    y, top = c[1] - s - t, -2.5
    m = f["web"] / 2
    return solid.fuse(bar(f["x"] - m, f["x"] + m, [(y - 16, top - 16), (y, top), (y + 1, top), (y + 1, -40), (y - 16, -40)])), c


def build(palm, offset=0.0):
    face, core = P["face_mm"], P["core_mm"]
    if not 0 <= offset <= 2.5:
        raise ValueError("palm offset out of range")
    # Grow the bottle-facing side only. The frame seats, cable reliefs and
    # foam thickness remain fixed. A 0 mm offset is the original saddle.
    foam = above(-offset, face).intersect(prism(FACE_XY))
    body = above(face - offset, core + offset).intersect(prism(CORE_XY))
    room = above(face + 0.4, 60).intersect(prism(CORE_XY))
    seats, adds = {}, []
    for n, (x0, x1, y0, y1) in P["seats"].items():
        z0, z1 = seat_plane(palm, x0, x1, y0, y1)
        seats[n] = (z0, z1)
        floor = float(SURF((x0 + x1) / 2, y0)[0, 0]) + face + 1.0
        adds.append(ramped(x0, x1, y0, y1, z0, z1, floor))
    for k in P["keys"].values():
        floor = float(SURF(np.mean(k["x"]), k["y"][0])[0, 0]) + face + 1.0
        adds.append(ramped(*k["x"], *k["y"], k["top_z"], k["top_z"], floor))
    s = P["heel_step"]
    adds += [bar(*x, [(s["y"][0], s["top_z"]), (s["y"][1] - 0.6, s["top_z"]), (s["y"][1], s["top_z"] - 0.8),
                      (s["y"][1], -40), (s["y"][0], -40)]) for x in s["x"]]
    h = P["heel_land"]
    top = h["heel_z"] - h["gap"]
    adds.append(bar(*h["x"], [(h["y"][0], top), (h["y"][1], top), (h["y"][1], -40), (h["y"][0], -40)]))
    claw, center = fork()
    adds.append(claw)
    body = body.cut(cq.Solid.makeBox(120, 11.6 + 20, 60, cq.Vector(-60, -20, top)))
    body = body.fuse(*[a.intersect(room) for a in adds]).clean()
    for r in P["assist_relief"].values():       # thin or open the plate under the low assist lines and their eyelets
        (x0, x1), (y0, y1) = r["x"], r["y"]
        cell = cq.Solid.makeBox(x1 - x0, y1 - y0, 60, cq.Vector(x0, y0, -40))
        body = body.cut(cell.intersect(above(face + r["keep_mm"], 60)) if r["keep_mm"] else cell)
    for x, y in P["tie_holes"]["xy"]:
        drill = cq.Solid.makeCylinder(P["tie_holes"]["d"] / 2, 60, cq.Vector(x, y, -40))
        body, foam = body.cut(drill), foam.cut(drill)
    out = {}
    for n, q in (("palm_core", body), ("palm_face", foam)):
        if len(q.Solids()) != 1 or not q.isValid():
            bits = [(round(v.Volume(), 2), [round(w, 1) for w in v.Center().toTuple()]) for v in q.Solids()]
            raise SystemExit(f"{n}: valid {q.isValid()}, pieces {bits}")
        out[n] = q.Solids()[0]
    return out, {"seats_z": seats, "fork_center": center.tolist()}


def mesh(shape, tol=0.01, ang=0.05):
    v, f = shape.tessellate(tol, ang)
    m = tm.Trimesh([p.toTuple() for p in v], f)
    m.merge_vertices()
    if not m.is_volume or m.body_count != 1:
        raise SystemExit("tessellation is not one closed body")
    return m


def unroll(x, y):
    """Lay the face flat: arc length across the hand from the fork's column, then a mean arc length up it."""
    t = np.linspace(P["fork"]["x"], x, 60)
    u = P["fork"]["x"] + np.trapezoid(np.sqrt(1 + SURF.ev(t, np.full(60, y), dx=1) ** 2), t)
    t = np.linspace(P["rear_y"], y, 60)
    v = P["rear_y"] + np.trapezoid(np.sqrt(1 + SURF.ev(np.full(60, P["fork"]["x"]), t, dy=1) ** 2), t)
    return u, v


def pattern():
    ring = np.array(LineString(FACE_XY + FACE_XY[:1]).segmentize(1.0).coords)
    flat = Polygon([unroll(x, y) for x, y in ring]).simplify(0.05)
    holes = [unroll(x, y) for x, y in P["tie_holes"]["xy"]]
    # Stretch the flat sheet needs to lie down, compared by local edge lengths on a 4 mm net.
    g = Polygon(CORE_XY)
    e = []
    for x in np.arange(-32, 40, 4.0):
        for y in np.arange(4, 88, 4.0):
            for dx, dy in ((4, 0), (0, 4), (4, 4), (4, -4)):
                if g.contains(Point(x, y)) and g.contains(Point(x + dx, y + dy)):
                    a = np.linspace([x, y], [x + dx, y + dy], 9)
                    true = np.linalg.norm(np.diff(np.c_[a, SURF.ev(a[:, 0], a[:, 1])], axis=0), axis=1).sum()
                    e.append(true / np.hypot(*np.subtract(unroll(x + dx, y + dy), unroll(x, y))) - 1)
    return flat, holes, {"max_stretch": round(max(e), 4), "max_squash": round(-min(e), 4)}


def draw(flat, holes, out):
    """One Letter page at 1:1 and a DXF for a cutter, both seen from the palm side (thumb on the right)."""
    import ezdxf
    from reportlab.lib.units import mm
    from reportlab.pdfgen import canvas
    ring = np.array(flat.exterior.coords) * [-1, 1]
    pts = np.array(holes) * [-1, 1]
    doc = ezdxf.new(units=4)
    doc.modelspace().add_lwpolyline(ring[:-1], close=True)
    for q in pts:
        doc.modelspace().add_circle(q, P["tie_holes"]["d"] / 2)
    doc.saveas(out / "palm_face.dxf")
    W, H = 215.9, 279.4
    c = canvas.Canvas(str(out / "palm_face_letter.pdf"), pagesize=(W * mm, H * mm), invariant=1)
    c.setTitle("Palm face, 1:1")
    c.setFont("Helvetica", 11)
    for i, t in enumerate(["Palm face, one piece, 2 mm firm white EVA (38 to 50 Shore C)",
                           "Print at 100 %. Both bars must read 100 mm.",
                           "Seen from the palm: thumb on the right, fingers up. Cut on the line. Punch both 2.4 mm holes."]):
        c.drawString(15 * mm, (H - 18 - 6 * i) * mm, t)
    dx, dy = W / 2, 110
    p = c.beginPath()
    p.moveTo(*((ring[0] + [dx, dy]) * mm))
    for q in ring[1:]:
        p.lineTo(*((q + [dx, dy]) * mm))
    p.close()
    c.setLineWidth(0.25 * mm)
    c.drawPath(p)
    for q in pts:
        c.circle(*((q + [dx, dy]) * mm), P["tie_holes"]["d"] / 2 * mm)
    for a, b in (((20, 60), (120, 60)), ((20, 75), (20, 175))):
        c.line(*[v * mm for v in (*a, *b)])
        c.drawString((a[0] + 3) * mm, (a[1] + 3) * mm, "100 mm")
    c.save()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--palm", help="reinforced palm STL in assembled mm")
    ap.add_argument("--out", type=Path, default=HERE)
    a = ap.parse_args()
    shapes, info = build(palm_mesh(a.palm))
    for d in ("stl", "step", "pattern"):
        (a.out / d).mkdir(parents=True, exist_ok=True)
    report = {**info, "parts": {}}
    asm = cq.Assembly(name="palm_backing")
    for n, s in shapes.items():
        m = mesh(s)
        m.export(a.out / "stl" / f"{n}.stl")
        cq.exporters.export(cq.Workplane(obj=s), str(a.out / "step" / f"{n}.step"))
        back = cq.importers.importStep(str(a.out / "step" / f"{n}.step")).solids().vals()
        if len(back) != 1 or not back[0].isValid() or abs(back[0].Volume() - s.Volume()) > 1:
            raise SystemExit(f"{n}: STEP does not reload")
        report["parts"][n] = {"cm3": round(s.Volume() / 1000, 2), "size_mm": m.extents.round(1).tolist(), "triangles": len(m.faces)}
        asm.add(s, name=n, color=cq.Color("#d8dcd9" if n == "palm_face" else "#64817f"))
    asm.export(str(a.out / "step/palm_backing.step"))
    m = mesh(shapes["palm_core"]).apply_transform(tm.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    m.apply_translation(-np.r_[m.bounds.mean(0)[:2], m.bounds[0, 2]])
    m.export(a.out / "stl/palm_core_print.stl")
    flat, holes, strain = pattern()
    draw(flat, holes, a.out / "pattern")
    report["pattern"] = {"flat_cm2": round(flat.area / 100, 2), "size_mm": np.round(np.subtract(flat.bounds[2:], flat.bounds[:2]), 1).tolist(), **strain}
    report["grams"] = {"palm_core_petg": round(shapes["palm_core"].Volume() * 1.27e-3, 1),
                       "palm_face_eva_at_0.2": round(shapes["palm_face"].Volume() * 0.2e-3, 1)}
    (a.out / "build.json").write_text(json.dumps(report, indent=1) + "\n")
    (a.out / "changes.json").write_text(json.dumps({
        "palm_core": {"bone": 0, "op": "add", "stl": "stl/palm_core.stl"},
        "palm_face": {"bone": 0, "op": "add", "stl": "stl/palm_face.stl", "soft": True}}, indent=1) + "\n")
    print(json.dumps(report))


if __name__ == "__main__":
    main()
