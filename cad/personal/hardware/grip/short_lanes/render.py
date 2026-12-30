"""preview.png: one spread lane closed, open at rest and at 5 mm of take-up in section, and the loose parts.   python render.py"""

import sys
from pathlib import Path

import spread as sp  # cadquery before vtk
import vtk
from PIL import Image, ImageDraw, ImageFont
from vtk.util.numpy_support import vtk_to_numpy

GREY, RED, ORANGE, BLUE, DARK, STEEL = (.86, .88, .91), (.82, .22, .20), (.95, .60, .16), (.22, .48, .80), (.25, .27, .31), (.60, .63, .67)
COLOR = dict(spread_tray=GREY, spread_lid=GREY, line_hood=BLUE, spread_shuttle=RED, spread_cartridge=RED, spread_cover=(.96, .80, .78), spread_puller=ORANGE, preload_ring=(.30, .65, .45))


def actor(solid, color):
    v, t = solid.val().tessellate(0.05, 0.25)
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
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(nf.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    p = a.GetProperty()
    p.SetColor(*color)
    p.SetAmbient(0.3)
    p.SetDiffuse(0.75)
    return a


def shoot(actors, cam, look, up, size, scale):
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    for a in actors:
        ren.AddActor(a)
    vtk.vtkLightKit().AddLightsToRenderer(ren)
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(*size)
    win.AddRenderer(ren)
    c = ren.GetActiveCamera()
    c.ParallelProjectionOn()
    c.SetPosition(*[a + b for a, b in zip(look, cam)])
    c.SetFocalPoint(*look)
    c.SetViewUp(*up)
    c.SetParallelScale(scale)
    ren.ResetCameraClippingRange()
    win.Render()
    f = vtk.vtkWindowToImageFilter()
    f.SetInput(win)
    f.ReadFrontBufferOff()
    f.Update()
    d = f.GetOutput()
    w, h, _ = d.GetDimensions()
    return Image.fromarray(vtk_to_numpy(d.GetPointData().GetScalars()).reshape(h, w, -1)[::-1, :, :3].copy())


def coil(y0, y1, turns=8.5):
    """A drawn spring, for the pictures only."""
    w = sp.cq.Wire.makeHelix((y1 - y0 - 0.7) / turns, y1 - y0 - 0.7, 4.24)
    s = sp.cq.Workplane("XZ", origin=(4.24, 0, 0)).circle(0.33).sweep(sp.cq.Workplane(w), isFrenet=True)
    return s.rotate((0, 0, 0), (1, 0, 0), -90).translate((0, y0 + 0.35, sp.AX))


def scene(cut=False, hide=(), **state):
    u = {k: s for k, s in sp.unit(**state).items() if k not in hide}
    b = u.pop("spring").val().BoundingBox()
    half = sp.box(-60, 0, -100, 200, -20, 60)
    out = []
    for k, s in u.items():
        keep = cut and k in ("spread_tray", "spread_lid", "line_hood", "spread_cartridge", "spread_cover", "spread_puller", "preload_ring", "spread_shuttle")
        s = s.intersect(half) if keep else s
        if s.solids().vals():
            out.append(actor(s, COLOR.get(k, STEEL)))
    out.append(actor(coil(b.ymin, b.ymax), DARK))
    yc = u["spread_cartridge"].val().BoundingBox()
    ys = u["spread_shuttle"].val().BoundingBox()
    knot = u["spread_puller"].val().BoundingBox().ymax - 1.6
    for y0, y1 in ((-75, knot), (ys.ymax - 5, 150)):
        out.append(actor(sp.r.ycyl(0, sp.AX, y0, y1, 0.4), (.10, .35, .85)))
    out.append(actor(sp.cyl(0, 0, -1.3, 1.3, 1.4).translate((0, knot, sp.AX)), (.10, .35, .85)))
    for x in (-1.5, 1.5):  # break loop
        out.append(actor(sp.r.ycyl(x, sp.AX, yc.ymax - 3.5, ys.ymin + 3.5, 0.35), (.10, .60, .25)))
    return out


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else sp.HERE / "preview.png"
    W = 1800
    side = dict(cam=(300, 0, 0), up=(0, 0, 1))
    a = shoot(scene(), (170, -190, 210), (0, 25, 8), (0, 0, 1), (W, 640), 62)
    b = shoot(scene(cut=True), look=(0, 62, 11), size=(W, 420), scale=16, **side)
    c = shoot(scene(cut=True, pull=7, take_up=5), look=(0, 62, 11), size=(W, 420), scale=16, **side)
    parts, x = [], 0.0
    for n in ("spread_cartridge", "spread_cover", "spread_puller", "preload_ring_2p0", "spread_shuttle"):
        s = sp.printed(n)
        w = s.val().BoundingBox().xlen
        parts.append(actor(s.translate((x, 0, 0)), COLOR.get(n, COLOR["preload_ring"])))
        x += w + 8
    d = shoot(parts, (60, -150, 170), (x / 2 - 4, 20, 5), (0, 0, 1), (W, 560), 36)
    font = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 30)
    page, y = Image.new("RGB", (W, 640 + 2 * 420 + 560 + 4 * 46), "white"), 0
    for im, text in ((a, "Closed. Blue: hood over the drum line. Hand to the upper right"), (b, "Cut at rest. Drive left, hand right. Spring held at 6.9 N, puller on its stop"),
                     (c, "Cut at 5 mm of take-up, 9.3 N. The puller tube still clears the rear wall by 2 mm"), (d, "Cartridge, cover, puller, preload ring, hand shuttle, as printed")):
        ImageDraw.Draw(page).text((24, y + 8), text, fill=(30, 30, 30), font=font)
        page.paste(im, (0, y + 46))
        y += im.height + 46
    page.save(out)


if __name__ == "__main__":
    main()
