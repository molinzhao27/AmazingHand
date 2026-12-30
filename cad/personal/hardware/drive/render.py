"""Pictures for the README, straight from the CAD.   python render.py"""

import numpy as np
import trimesh
import vtkmodules.all as vtk
from PIL import Image, ImageDraw, ImageFont
from vtkmodules.util.numpy_support import vtk_to_numpy

import build_drive as b
import drive as d
import test_drive as t

INK, RED = (25, 28, 33), (200, 30, 45)


def actor(mesh, color, alpha=1.0):
    p, c = vtk.vtkPoints(), vtk.vtkCellArray()
    for v in mesh.vertices:
        p.InsertNextPoint(*v)
    for f in mesh.faces:
        c.InsertNextCell(3, [int(i) for i in f])
    poly = vtk.vtkPolyData()
    poly.SetPoints(p)
    poly.SetPolys(c)
    n = vtk.vtkPolyDataNormals()
    n.SetInputData(poly)
    n.SetFeatureAngle(25)
    n.SplittingOn()
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(n.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(*[v / 255 for v in color])
    a.GetProperty().SetOpacity(alpha)
    a.GetProperty().SetAmbient(0.25)
    a.GetProperty().SetDiffuse(0.8)
    return a


def picture(items, direction, up, focal, scale, size, labels=()):
    """labels: (text, 3D point, pixel offset of the text)."""
    ren, win = vtk.vtkRenderer(), vtk.vtkRenderWindow()
    ren.SetBackground(1, 1, 1)
    for mesh, kind, *alpha in items:
        ren.AddActor(actor(mesh, b.COLORS[kind], *alpha))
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
    draw = ImageDraw.Draw(im)
    font = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 22)
    for text, point, (dx, dy) in labels:
        ren.SetWorldPoint(*point, 1)
        ren.WorldToDisplay()
        x, y, _ = ren.GetDisplayPoint()
        y = h - y
        draw.line((x, y, x + dx, y + dy), fill=RED, width=2)
        draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill=RED)
        box = draw.multiline_textbbox((x + dx, y + dy), text, font=font, anchor="mm", align="center")
        draw.rounded_rectangle((box[0] - 7, box[1] - 5, box[2] + 7, box[3] + 5), 6, fill="white", outline=INK)
        draw.multiline_text((x + dx, y + dy), text, font=font, fill=INK, anchor="mm", align="center")
    return im


def tm(m):
    g = m.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)


def main():
    scene = trimesh.load(d.HERE / "assembly.glb")
    kinds = {"deck_5ch": "deck", "rack_bay": "rack", "cover_A_curls": "cover", "cover_B_splays": "cover", "scs0009": "servo", "servo_horn": "horn",
             "spool": "spool", "clamp_screw": "steel", "jack_screw": "steel", "sheath_stop": "stop", "line": "line"}
    items = []
    for node in scene.graph.nodes_geometry:
        a, g = scene.graph[node]
        m = scene.geometry[g].copy()
        m.apply_transform(a)
        items.append((m, kinds[g]))
    picture(items, (0.35, 1, 0.95), (0, 0, 1), (0, 4, 28), 82, (1700, 900)).save(d.HERE / "preview.png")

    turn, z = d.spool_angle(0), d.ARM_Z
    cad = lambda s, x=0, y=0, up=0, a=0: tm(t.at(t.man(b.mesh_of(s)), x, y, up, a))
    line = b.tube(d.line_path(0), 0.4)
    ex = [(cad(b.solid("test_deck_1ch")), "deck"), (cad(b.solid("test_cover_1ch"), up=48), "cover"), (cad(b.solid("sheath_stop"), up=26), "stop"),
          (tm(t.at(t.servo(), z=-26)), "servo"), (cad(b.solid("spool"), up=z + 24, a=turn), "spool"), (tm(t.at(t.horn(), z=z + 14, turn=turn)), "horn"),
          (cad(d.jack_hardware(), y=16), "steel")]
    left = picture(ex, (1, 0.75, 0.55), (0, 0, 1), (0, 5, 15), 62, (850, 1000), [
        ("cover", (10, 20, 68), (90, -90)), ("spool", (0, 0, z + 31), (-210, -10)), ("reworked horn", (0, 0, z + 14), (-260, 25)),
        ("sheath stop", (6, 35, 43), (110, -70)), ("M3x20 take-up screw", (6, 50, d.JACK_Z), (20, 110)), ("deck", (14, -20, 9), (60, 110)),
        ("SCS0009, from below", (6, 0, -36), (150, 90))])

    phi = 120
    keep = lambda m, h: m.trim_by_plane((0, 0, -1), -h)
    cut = [(tm(keep(t.part("deck1"), d.LINE_Z)), "deck"), (tm(keep(t.part("stop"), d.LINE_Z)), "stop"),
           (tm(keep(t.at(t.part("spool"), z=z, turn=d.spool_angle(phi)), d.LINE_Z)), "spool"),
           (tm(keep(t.at(t.part("clamp"), z=z, turn=d.spool_angle(phi)), d.LINE_Z)), "steel"), (b.tube(d.line_path(phi)[1:], 0.25), "line"),
           (tm(t.rod((6, 16.6, d.LINE_Z), (6, 58, d.LINE_Z), 1.0) - t.rod((6, 10, d.LINE_Z), (6, 60, d.LINE_Z), 0.5)), "cover")]
    x, y = d.on_circle(d.KNOT_R, d.spool_angle(phi) + d.ANCHOR_DEG)
    right = picture(cut, (0, 0, 1), (0, 1, 0), (2, 15, 0), 45, (850, 1000), [
        ("line, 6.00 mm to its centre", (6, 6, d.LINE_Z), (150, 120)), ("eyelet, knot above it", (x, y, d.LINE_Z), (-120, 190)),
        ("0.35 mm keeper gap", (-9.1, -1.5, d.LINE_Z), (-130, -60)), ("sheath end on a 3 mm ledge", (6, 16.5, d.LINE_Z), (-190, -60)),
        ("cable tie here", (6, 43, d.LINE_Z), (170, 0)), ("sheath to the hand", (6, 57, d.LINE_Z), (170, 10))])
    both = Image.new("RGB", (1700, 1050), "white")
    both.paste(left, (0, 50))
    both.paste(right, (850, 50))
    draw = ImageDraw.Draw(both)
    font = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 28)
    draw.text((30, 12), "One channel, exploded", font=font, fill=INK)
    draw.text((880, 12), "Seen from above, cut at the line, half pulled in (120 deg)", font=font, fill=INK)
    both.save(d.HERE / "build.png")


if __name__ == "__main__":
    main()
