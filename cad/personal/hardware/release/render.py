"""Pictures for the README, straight from the CAD.   python render.py [preview | build]"""

import sys
import tempfile
from pathlib import Path

import numpy as np
import vtkmodules.all as vtk
from PIL import Image, ImageDraw, ImageFont
from vtkmodules.util.numpy_support import vtk_to_numpy

import cadquery as cq
import release as r

INK, RED, FONT = (25, 28, 33), (200, 30, 45), "/System/Library/Fonts/Helvetica.ttc"
TMP = tempfile.TemporaryDirectory()
COLORS = {"base": (176, 186, 198), "lid": (120, 150, 190), "hand": (226, 122, 52), "drive": (84, 150, 110), "steel": (150, 152, 158),
          "magnet": (60, 62, 70), "line": (200, 30, 45), "sheath": (235, 232, 220)}


def kind(name):
    if name in ("base", "lid", "magnet"):
        return name
    return name.split("_")[0] if name.endswith(("body", "cap")) else "steel"


def actor(shape, color, alpha=1.0):
    path = Path(TMP.name) / "part.stl"           # OCC's own writer: far quicker than a Python loop over vertices
    shape.exportStl(str(path), 0.03, 0.15)
    rd = vtk.vtkSTLReader()
    rd.SetFileName(str(path))
    n = vtk.vtkPolyDataNormals()
    n.SetInputConnection(rd.GetOutputPort())
    n.SetFeatureAngle(25)
    n.Update()
    m = vtk.vtkPolyDataMapper()
    m.SetInputData(n.GetOutput())
    a = vtk.vtkActor()
    a.SetMapper(m)
    g = a.GetProperty()
    g.SetColor(*[x / 255 for x in color])
    g.SetOpacity(alpha)
    g.SetAmbient(0.28)
    g.SetDiffuse(0.78)
    return a


def picture(items, direction, up, focal, scale, size, labels=()):
    ren, win = vtk.vtkRenderer(), vtk.vtkRenderWindow()
    ren.SetBackground(1, 1, 1)
    for shape, k, *alpha in items:
        ren.AddActor(actor(shape, COLORS[k], *alpha))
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
    draw, font = ImageDraw.Draw(im), ImageFont.truetype(FONT, 22)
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


def line(y0, y1):
    return r.cyl((0, y0, r.AXIS_Z), (0, 1, 0), 0.25, y1 - y0)


def lines(y_hand, y_drive):
    """Both lines, the hand sheath and the tied eyes."""
    a = y_drive - r.DRIVE_PIN0 - r.PIN_SLOT
    b = y_hand + r.HAND_PIN0 + r.PIN_SLOT
    out = [(line(-22, a), "line"), (line(b, r.LEN + 22), "line")]
    out += [(r.place(s, side, y), "line") for side, y, u in (("hand", y_hand, r.HAND_PIN0), ("drive", y_drive, r.DRIVE_PIN0)) for s in r.eye(u)]
    sheath = r.cyl((0, r.LEN - r.SHEATH_DEPTH, r.AXIS_Z), (0, 1, 0), 1.0, 26).cut(r.cyl((0, 0, r.AXIS_Z), (0, 1, 0), 0.5, 200))
    return out + [(sheath, "sheath")]


def halved(items):
    """Keep x < 0 so the view from +x shows the section on the line."""
    keep = r.box(-60, 0, -60, 200, -30, 60)
    out = []
    for s, k in items:
        if k not in ("steel", "magnet", "line"):
            s = s.intersect(keep)
        out.append((s, k))
    return out


def title(im, text):
    ImageDraw.Draw(im).text((24, 14), text, font=ImageFont.truetype(FONT, 28), fill=INK)
    return im


def main():
    e, mid = 1.6, 60.0
    parts = r.assembly(mid, mid, e, marks=True)
    whole = [(s, kind(n)) for n, s in parts.items()] + lines(mid, mid)
    whole += [(t.translate(cq.Vector(0, 0, -1.48)), "magnet") for t in r.lettering()]  # ink in the engraving
    top = title(picture(whole, (0.75, -0.5, 0.75), (0, 0, 1), (0, 58, 9), 42, (1700, 760), [
        ("release tab: push towards the hand", (0, r.tab_y(r.Y_REST - mid), 27), (190, 175)),
        ("servo line, bare", (0, -16, r.AXIS_Z), (60, 130)), ("sheath to the hand", (0, 132, r.AXIS_Z), (-40, 130)),
        ("re-arm hole", (0, mid - r.DRIVE_L + 3.2, 21), (-150, -120))]), "Closed module")

    cut = lambda yh, yd: halved([(s, kind(n)) for n, s in r.assembly(yh, yd, e).items() if "m3" not in n and "nut_" not in n and "m2" not in n] + lines(yh, yd))
    z, view = r.AXIS_Z, ((1, 0, 0), (0, 0, 1), (0, 58, 13), 26, (1700, 560))
    a = title(picture(cut(mid, mid), *view, [
        ("M6 bolt sets\nthe air gap", (0, mid - e - 6, z), (-60, 200)), ("magnet behind\n0.8 mm of plastic", (0, mid + 6, z), (70, 205)),
        ("3 mm dowel\nthrough the eye", (0, mid + r.HAND_PIN0 + 1.7, z), (170, 160)), ("nut", (0, mid - 12, z + 4), (-60, -140)),
        ("sheath stop", (0, r.LEN - 8, z), (60, 140))]), "Joined, section on the line")
    b = title(picture(cut(r.Y_REST, r.Y_IN), *view, [
        ("servo side stops against\nthe enclosure, not the hand", (0, r.END, z - 5), (150, 150)),
        ("finger free to straighten", (0, r.tab_y(0), 28), (-240, -10))]), "After release: servo line pulled to its end, hand line free")
    out = Image.new("RGB", (1700, 760 + 2 * 560), "white")
    for im, y in ((top, 0), (a, 760), (b, 1320)):
        out.paste(im, (0, y))
    out.save(r.HERE / "preview.png")


def exploded():
    e = 1.6

    def lift(side, names, x0):
        s = r.shuttle(side, e)
        rows = []
        for n, dz in names.items():
            for k in [k for k in s if k == n or (n.endswith("*") and k.startswith(n[:-1]))]:
                rows.append((s[k].translate(cq.Vector(x0, 0, dz)), kind(k)))
        return rows
    ex = lift("drive", {"drive_body": 0, "nut": 22, "bolt": 22, "drive_pin": 22, "drive_cap": 40, "drive_m2_0": 52, "drive_m2_2": 52}, -22)
    ex += lift("hand", {"hand_body": 0, "magnet": 22, "hand_pin": 22, "hand_cap": 46, "hand_m2_0": 58, "hand_m2_2": 58}, 22)
    im = picture(ex, (0.35, -1, 0.7), (0, 0, 1), (0, 10, 24), 48, (1300, 1000), [
        ("drive shuttle", (-22, 0, -5), (-150, 120)), ("hand shuttle", (22, 0, -5), (150, 120)),
        ("nut and bolt drop in,\nflats up", (-22, 6, 24), (-250, -10)), ("magnet drops in,\nthen the cap goes on", (28, 6, 22), (190, 0)),
        ("cap locks the bolt\nand holds the dowel", (-30, 4, 47), (-180, -60)), ("dowel, put through the\neye before it goes in", (28, 14, 22), (170, -110))])
    title(im, "What drops into the two shuttles").save(r.HERE / "build.png")


if __name__ == "__main__":
    {"preview": main, "build": exploded}[sys.argv[1]]() if sys.argv[1:] else (main(), exploded())
