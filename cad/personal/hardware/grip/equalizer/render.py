"""Pictures for the README, straight from the CAD.   python render.py"""

import tempfile
from pathlib import Path

import numpy as np
import vtkmodules.all as vtk
from PIL import Image, ImageDraw, ImageFont
from vtkmodules.util.numpy_support import vtk_to_numpy

import cadquery as cq
import equalizer as e

INK, FONT = (25, 28, 33), "/System/Library/Fonts/Helvetica.ttc"
TMP = tempfile.TemporaryDirectory()
C = {"base": (186, 194, 204), "lid": (120, 150, 190), "tray": (226, 170, 80), "cap": (226, 170, 80), "input_pulley": (84, 150, 110),
     "output_pulley": (70, 120, 180), "pin_input": (120, 122, 130), "pin_output": (120, 122, 130), "lead": (40, 40, 45),
     "drive": (205, 120, 90), "hand": (240, 200, 170), "line": (200, 30, 45), "bracket": (160, 170, 160)}


def color(n):
    return C.get(n) or C[n.split("_")[-1] if "_l" in n else "line"]


def picture(items, direction, up, focal, scale, size, labels=()):
    ren, win = vtk.vtkRenderer(), vtk.vtkRenderWindow()
    ren.SetBackground(1, 1, 1)
    for i, (shape, rgb) in enumerate(items):
        p = str(Path(TMP.name) / "p.stl")
        shape.exportStl(p, 0.03, 0.15)
        rd, n, m, a = vtk.vtkSTLReader(), vtk.vtkPolyDataNormals(), vtk.vtkPolyDataMapper(), vtk.vtkActor()
        rd.SetFileName(p)
        n.SetInputConnection(rd.GetOutputPort())
        n.SetFeatureAngle(25)
        n.Update()
        m.SetInputData(n.GetOutput())
        a.SetMapper(m)
        a.GetProperty().SetColor(*[x / 255 for x in rgb])
        a.GetProperty().SetAmbient(0.3)
        a.GetProperty().SetDiffuse(0.75)
        ren.AddActor(a)
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(*size)
    win.AddRenderer(ren)
    cam = ren.GetActiveCamera()
    cam.ParallelProjectionOn()
    cam.SetFocalPoint(*focal)
    cam.SetPosition(*np.add(focal, 500 * np.array(direction) / np.linalg.norm(direction)))
    cam.SetViewUp(*up)
    cam.SetParallelScale(scale)
    ren.ResetCameraClippingRange()
    win.Render()
    f = vtk.vtkWindowToImageFilter()
    f.SetInput(win)
    f.ReadFrontBufferOff()
    f.Update()
    im = f.GetOutput()
    w, h, _ = im.GetDimensions()
    img = Image.fromarray(vtk_to_numpy(im.GetPointData().GetScalars()).reshape(h, w, -1)[::-1, :, :3].copy())
    d, font = ImageDraw.Draw(img), ImageFont.truetype(FONT, 25)
    for text, point, (dx, dy) in labels:
        ren.SetWorldPoint(*point, 1)
        ren.WorldToDisplay()
        x, y, _ = ren.GetDisplayPoint()
        y = h - y
        d.line((x, y, x + dx, y + dy), fill=INK, width=2)
        d.ellipse((x - 4, y - 4, x + 4, y + 4), fill=INK)
        w_t = d.textlength(text, font=font)
        d.text((x + dx - (w_t if dx < 0 else 0), y + dy - (30 if dy < 0 else 0)), text, fill=INK, font=font)
    return img


def scene(x, assist, main, lid=False, cap=False, loops=False):
    out = -(main - x) / e.m.R_MAIN * 57.29578
    parts = e.place(x, out, assist, main, loops)
    items = [(s, color(n)) for n, s in parts.items() if (n != "lid" or lid) and (n != "cap" or cap)]
    a, b = e.axles(x)
    r = 0.45                                         # drawn thicker than the real 0.5 mm line
    t = {"assist": assist, "main": main}
    items += [(e.along_y(e.X_INPUT, e.LOW, -14, a, r), C["line"]), (e.along_y(e.X_GROUND, e.HIGH, 0, a, r), C["line"])]
    for k, lx, z in (("assist", e.X_ASSIST, e.LOW), ("main", e.X_MAIN, e.HIGH)):
        y = e.LK_HOME - t[k]
        items += [(e.along_y(lx, z, b, y + 2, r), C["line"]), (e.along_y(lx, z, y + e.LK_L - 2, e.LEN + 12, r), C["line"])]
    return items


def main():
    top = dict(direction=(0, 0, 1), up=(-1, 0, 0), focal=(1, 77, 0), scale=27, size=(2000, 620))
    a, b = e.axles(0)
    one = picture(scene(0, 0, 0), **top, labels=[
        ("drum line in", (e.X_INPUT, -8, e.LOW), (10, -110)), ("fixed line", (e.X_GROUND, 4, e.HIGH), (30, 120)),
        ("input pulley", (4, a, 13), (-40, -210)), ("output pulley", (4, b, 13), (40, -210)), ("assist break link", (e.X_ASSIST, 132, 9), (-60, -130)),
        ("main break link", (e.X_MAIN, 132, 12), (-60, 110))])
    two = picture(scene(16.8, 10, 27), **top, labels=[("fist: assist 10 mm, main 27 mm", (e.X_MAIN, 108, 12), (40, 110))])
    im = Image.new("RGB", (2000, 1240), "white")
    im.paste(one, (0, 0))
    im.paste(two, (0, 620))
    im.save(e.HERE / "preview.png", optimize=True)

    spread = []
    lift = {"base": 0, "tray": 32, "pin_input": 50, "pin_output": 50, "input_pulley": 55, "output_pulley": 55, "cap": 80, "lid": 105}
    for n, s in e.place(0).items():
        spread.append((s.translate(cq.Vector(0, 0, lift.get(n, 32))), color(n)))
    im = picture(spread, (1.0, -0.75, 0.75), (0, 0, 1), (0, 74, 60), 92, (1500, 1300))
    im.save(e.HERE / "exploded.png", optimize=True)

    d, h = e.link_drive(), e.link_hand(1.8)
    lead = cq.Solid.makeCylinder(0.35, 6.2, cq.Vector(-3.1, e.LK_PIN_Y, 0), cq.Vector(1, 0, 0))
    shift = cq.Vector(16, 0, 0)
    loop = cq.Workplane("XY", origin=(16, 0, 0)).center(0, sum(e.PEG_Y) / 2).slot2D(e.PEG_Y[1] - e.PEG_Y[0] + 3, 3, 90).extrude(0.4).cut(
        cq.Workplane("XY", origin=(16, 0, -1)).center(0, sum(e.PEG_Y) / 2).slot2D(e.PEG_Y[1] - e.PEG_Y[0] + 2.3, 2.3, 90).extrude(3)).val()
    items = [(d, C["drive"]), (h, C["hand"]), (lead, C["lead"]), (e.loop_drive().translate(shift), C["drive"]),
             (e.loop_hand().translate(shift), C["hand"]), (loop, C["line"])]
    picture(items, (0.35, -0.5, 1), (0, 1, 0), (8, 8, 0), 13, (1300, 900), labels=[
        ("0.7 mm lead", (0, e.LK_PIN_Y, 0.4), (-150, 170)), ("alternate: tied loop", (17.3, 8, 0.4), (120, 200))]).save(e.HERE / "links.png", optimize=True)

    br = e.bracket()                                 # print frame (out, up, x) to a hanging view
    unit = cq.Compound.makeCompound([s for n, s in e.place(0).items()])
    unit = unit.rotate(cq.Vector(), cq.Vector(1, 0, 0), -90)      # +Y of the unit points down, its mounting face to -y
    bb = br.rotate(cq.Vector(), cq.Vector(1, 0, 0), 90).rotate(cq.Vector(), cq.Vector(0, 0, 1), 90)
    items = [(bb, C["bracket"]), (unit.translate(cq.Vector(0, e.BR_T, e.BR_V0)), C["base"])]
    for lx, lz in ((e.X_ASSIST, e.LOW), (e.X_MAIN, e.HIGH)):
        items.append((cq.Solid.makeCylinder(0.5, 50, cq.Vector(lx, e.BR_T + lz, e.BR_V0 - e.LEN - 50)), C["line"]))
    items.append((cq.Solid.makeCylinder(0.5, 30, cq.Vector(e.X_INPUT, e.BR_T + e.LOW, e.BR_V0)), C["line"]))
    items.append((cq.Solid.makeBox(110, 90, 18, cq.Vector(-55, -90, -18)), (214, 196, 168)))
    picture(items, (1.0, 1.1, 0.45), (0, 0, 1), (0, -20, 55), 125, (1100, 1200)).save(e.HERE / "bench.png", optimize=True)


if __name__ == "__main__":
    main()
