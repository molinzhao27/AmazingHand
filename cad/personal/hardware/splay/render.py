"""Pictures for the README, straight from the CAD.   python render.py"""

import cadquery as cq
import numpy as np
import vtkmodules.all as vtk
from PIL import Image, ImageDraw, ImageFont
from vtkmodules.util.numpy_support import vtk_to_numpy

import module as m

INK, RED = (25, 28, 33), (190, 30, 45)
COLORS = dict(housing=(205, 210, 216), cage=(236, 140, 60), drawbar=(70, 130, 200), wheel=(90, 170, 110), plug=(245, 200, 70),
              spring=(120, 125, 135), sheath=(235, 235, 240), line=(200, 30, 45))


def color(name):
    for k in ("sheath", "line"):
        if k in name:
            return COLORS[k]
    return COLORS.get(name, (150, 155, 165))


def coil(y0, y1):
    """The spring as a real helix, for the pictures only."""
    turns, r, w = 10.76, (m.SPRING["od"] - m.SPRING["wire"]) / 2, m.SPRING["wire"] / 2
    t = np.linspace(0, 1, 900)
    a, dead = 2 * np.pi * turns * t, 1.0 / turns
    y = np.interp(t, [0, dead, 1 - dead, 1], [y0 + w, y0 + 3 * w, y1 - 3 * w, y1 - w])
    pts = vtk.vtkPoints()
    for p in np.c_[r * np.cos(a), y, r * np.sin(a)]:
        pts.InsertNextPoint(*p)
    ln = vtk.vtkPolyLineSource()
    ln.SetPoints(pts)
    tube = vtk.vtkTubeFilter()
    tube.SetInputConnection(ln.GetOutputPort())
    tube.SetRadius(w)
    tube.SetNumberOfSides(10)
    tube.CappingOn()
    tube.Update()
    return tube.GetOutput()


def solid(shape):
    verts, tris = shape.tessellate(0.03, 0.15)
    p, c = vtk.vtkPoints(), vtk.vtkCellArray()
    for v in verts:
        p.InsertNextPoint(v.x, v.y, v.z)
    for f in tris:
        c.InsertNextCell(3, f)
    poly = vtk.vtkPolyData()
    poly.SetPoints(p)
    poly.SetPolys(c)
    clean = vtk.vtkCleanPolyData()
    clean.SetInputData(poly)
    n = vtk.vtkPolyDataNormals()
    n.SetInputConnection(clean.GetOutputPort())
    n.SetFeatureAngle(25)
    n.SplittingOn()
    n.Update()
    return n.GetOutput()


def picture(items, direction, up, focal, scale, size, labels=()):
    """items: (polydata, rgb). labels: (text, 3D point, pixel offset of the text)."""
    ren, win = vtk.vtkRenderer(), vtk.vtkRenderWindow()
    ren.SetBackground(1, 1, 1)
    for poly, rgb in items:
        mp, a = vtk.vtkPolyDataMapper(), vtk.vtkActor()
        mp.SetInputData(poly)
        a.SetMapper(mp)
        a.GetProperty().SetColor(*[v / 255 for v in rgb])
        a.GetProperty().SetAmbient(0.28)
        a.GetProperty().SetDiffuse(0.78)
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
    grab = vtk.vtkWindowToImageFilter()
    grab.SetInput(win)
    grab.ReadFrontBufferOff()
    grab.Update()
    img = grab.GetOutput()
    w, h, _ = img.GetDimensions()
    im = Image.fromarray(vtk_to_numpy(img.GetPointData().GetScalars()).reshape(h, w, -1)[::-1, :, :3].copy())
    draw, font = ImageDraw.Draw(im), ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 24)
    for text, point, (dx, dy) in labels:
        ren.SetWorldPoint(*point, 1)
        ren.WorldToDisplay()
        x, y, _ = ren.GetDisplayPoint()
        y = h - y
        draw.line((x, y, x + dx, y + dy), fill=RED, width=2)
        draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill=RED)
        b = draw.multiline_textbbox((x + dx, y + dy), text, font=font, anchor="mm", align="center")
        draw.rounded_rectangle((b[0] - 7, b[1] - 5, b[2] + 7, b[3] + 5), 6, fill="white", outline=INK)
        draw.multiline_text((x + dx, y + dy), text, font=font, fill=INK, anchor="mm", align="center")
    return im


def scene(c, x, half=False):
    parts = m.assembly(c, x, marks=True) | m.lines(c, x)
    seat = -c - m.TRAY - m.WINDOW
    parts.pop("spring")
    keep = m.box(-60, 0, -200, 100, -60, 60)
    items = []
    for k, s in parts.items():
        if half and k in ("housing", "cage", "drawbar", "wheel", "plug", "finger_sheath", "servo_sheath"):
            s = s.intersect(keep)
        items.append((solid(s), color(k)))
    return items + [(coil(seat, seat + m.S_MIN - x), COLORS["spring"])]


def main():
    mid = -m.CHANNEL / 2 + 3
    c, x = 9.0, 6.5
    seat, rear = -c - m.TRAY - m.WINDOW, -m.CHANNEL
    im = picture(scene(c, x), (1.0, 0.75, 1.5), (0, 0, 1), (0, mid + 4, 0), 47, (1800, 1050), [
        ("plug: pull 2.5 mm to the hand,\nlift, and the finger is free", (0, 11, 15), (-120, -130)),
        ("finger line, wrapped and clamped", (1.75, -c - 5, 4), (170, 330)),
        ("read the pull here, N\n(wheel face against the marks)", (m.RAIL + 1.5, seat + m.S_MIN - x, 3), (-90, 420)),
        ("gap open = the spring is working", (0, seat - m.REAR - x / 2, 3.3), (400, -120)),
        ("servo line", (1.75, seat - m.REAR - x - 9, 4), (-330, 190)),
        ("travel left before the stop", (-9.8, rear + 5, 1), (210, -110))])
    im.save(m.HERE / "preview.png")
    views = [picture(scene(a, b, True), (1, 0, 0), (0, 0, 1), (0, mid, 1), 17.5, (1900, 520), lab) for a, b, lab in (
        (2.0, 0.0, [("REST: gap closed, spring held at 7.1 N by the wheel against the rod", (0, mid, 14), (0, -20)),
                    ("cage 1 to 3 mm off the wall", (0, -1, -3), (-60, 165))]),
        (9.0, 6.5, [("SPREAD: finger on its stop, spring takes the rest of the pull", (0, mid, 14), (0, -20)),
                    ("gap", (0, seat - m.REAR - x / 2, 3), (0, 200)), ("rear wall stops the drawbar here", (0, rear, -2), (250, 185))]))]
    out = Image.new("RGB", (1900, 1040), "white")
    for i, v in enumerate(views):
        out.paste(v, (0, 520 * i))
    out.save(m.HERE / "section.png")


if __name__ == "__main__":
    main()
