"""Draw preview.png and modules.png from the CAD.   python render.py"""

import sys

import build  # keep before vtk: cadquery runs about six times slower when full vtk is imported first
import rack as r
import vtk
from PIL import Image
from vtk.util.numpy_support import vtk_to_numpy


_seen = {}


def surface(solid):
    """Mesh each different solid once."""
    if id(solid) in _seen:
        return _seen[id(solid)][1]
    v, t = solid.val().tessellate(0.1, 0.35)
    pts, cells = vtk.vtkPoints(), vtk.vtkCellArray()
    for p in v:
        pts.InsertNextPoint(p.x, p.y, p.z)
    for q in t:
        cells.InsertNextCell(3, q)
    poly = vtk.vtkPolyData()
    poly.SetPoints(pts)
    poly.SetPolys(cells)
    nf = vtk.vtkPolyDataNormals()
    nf.SetInputData(poly)
    nf.SetFeatureAngle(30)
    nf.Update()
    _seen[id(solid)] = (solid, nf.GetOutput())
    return nf.GetOutput()


def actor(solid, color, loc=None, shift=(0, 0, 0), alpha=1.0):
    m = vtk.vtkPolyDataMapper()
    m.SetInputData(surface(solid))
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(*color)
    a.GetProperty().SetOpacity(alpha)
    a.GetProperty().SetAmbient(0.25)
    a.GetProperty().SetDiffuse(0.8)
    if loc is not None:
        (x, y, z), (_, _, rz) = loc.toTuple()
        a.RotateZ(rz)
        a.SetPosition(x + shift[0], y + shift[1], z + shift[2])
    else:
        a.SetPosition(*shift)
    return a


def shoot(actors, cam, look, size, scale):
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    for a in actors:
        ren.AddActor(a)
    lk = vtk.vtkLightKit()
    lk.AddLightsToRenderer(ren)
    w = vtk.vtkRenderWindow()
    w.SetOffScreenRendering(1)
    w.SetMultiSamples(8)
    w.SetSize(*size)
    w.AddRenderer(ren)
    c = ren.GetActiveCamera()
    c.ParallelProjectionOn()
    c.SetPosition(*cam)
    c.SetFocalPoint(*look)
    c.SetViewUp(0, 0, 1)
    c.SetParallelScale(scale)
    ren.ResetCameraClippingRange()
    w.Render()
    g = vtk.vtkWindowToImageFilter()
    g.SetInput(w)
    g.ReadFrontBufferOff()
    g.Update()
    im = g.GetOutput()
    x, y, _ = im.GetDimensions()
    return Image.fromarray(vtk_to_numpy(im.GetPointData().GetScalars()).reshape(y, x, 3)[::-1])


def rack_view():
    acts = [actor(r.box(*(q for k in "xyz" for q in r.POWER[k])), (.55, .75, .55), alpha=0.4)]
    for name, _, color, _, solid, loc in build.placed(phi=0):
        if name.startswith("tray_lid") and name.endswith(("_1", "_2")):
            continue
        acts.append(actor(solid, build.COLOR[color], loc, alpha=0.55 if color == "eq" else 1.0))
    for q in r.LANES:
        y1 = r.EQ_Y0 if q["channel"] in r.LONG else r.SEAT_Y
        acts.append(actor(r.ycyl(q["x"], r.LINE_Z, r.shaft(q)[1], y1, 0.7), (.85, .1, .1)))
    for p in r.ports():
        acts.append(actor(r.ycyl(p["x"], p["z"], p["seat_y"], p["front_y"] + 30, 1.0), (.15, .55, .85)))
    shoot(acts, (-330, -560, 560), (0, 5, 20), (1700, 1250), 235).save(r.HERE / "preview.png")


def modules():
    """Left: exploded. Right: cut through the shaft along the line. Large above, small below."""
    tiles = []
    for k in ("large", "small"):
        d, c = r.DRUM[k], build.COLOR
        parts = [(r.cradle(k), "drive", 0), (r.servo(k), "servo", 52), (r.horn(k), "servo", 72), (r.drum(k).rotate((0, 0, 0), (0, 0, 1), r.drum_angle(0)).translate((0, 0, d["face"])), "drum", 88), (r.guard(k), "guard", 112)]
        ex = [actor(s, c[n], shift=(0, 0, z)) for s, n, z in parts]
        half = r.box(-60, 0.01, -60, 60, -1, 120)
        cutaway = [actor(s.intersect(half) if n != "servo" else s, c[n]) for s, n, _ in parts]
        cutaway.append(actor(r.ycyl(d["r"], d["face"] + d["line"], 0, 45, 0.4), (.85, .1, .1)))
        tiles.append(shoot(ex, (150, 210, 200), (0, -5, 86), (800, 1000), 108))
        tiles.append(shoot(cutaway, (240, 60, 90), (0, -5, 33), (800, 1000), 46))
    w = Image.new("RGB", (3200, 1000), "white")
    for i, im in enumerate(tiles):
        w.paste(im, (800 * i, 0))
    w.resize((1920, 600), Image.LANCZOS).save(r.HERE / "modules.png")


if __name__ == "__main__":
    {"rack": rack_view, "modules": modules}[sys.argv[1]]() if len(sys.argv) > 1 else (rack_view(), modules())
