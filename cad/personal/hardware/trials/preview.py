"""Draw preview.png from the STLs: the assembled knuckle trial at a desk edge, and the thumb heel.

Run from cad/personal after trials.py:  python -m hardware.trials.preview
"""

import json

import numpy as np
import trimesh as tm
import vtk

from hardware.frames import ASM, Kinematics
from hardware.trials import trials as t
from palm import box, rod
from rig import HERE


def mesh_of(shape):
    vs, fs = shape.tessellate(0.05, 0.2)
    return tm.Trimesh([v.toTuple() for v in vs], fs)


def scene():
    new = json.loads((t.DEST / "manifest.json").read_text())["new_parts"]
    asm = json.loads((ASM / "hand_10.json").read_text())["parts"]
    put = lambda f, m: tm.load(HERE / f).apply_transform(np.array(m))
    h = Kinematics()
    printed, finger, line, desk = (0.17, 0.42, 0.46), (0.86, 0.87, 0.85), (0.85, 0.42, 0.1), (0.80, 0.72, 0.62)
    foot = new["index_knuckle_foot"]
    knuckle = [(put(foot["stl"], foot["print_to_hand"]), printed),
               (put(asm["index_base"]["stl"], asm["index_base"]["print_to_hand"]), (0.95, 0.65, 0.25))]
    frames = h.world(h.rest)
    for i, part in enumerate(("proximal", "middle", "distal"), 1):  # link STLs lie palm side down in link axes
        knuckle.append((h_link(asm[f"index_{part}"], frames[i]), finger))
    low = t.CUT - t.FOOT_T
    knuckle.append((mesh_of(box(-26, low - 6, t.EDGE_Z + 30, 110, 12, 60)), desk))
    for a, b in t.foot_lines(t.knuckle("index")).values():
        d = (b - a) / (b - a)[1]
        knuckle.append((mesh_of(rod(a + d * (low - 28 - a[1]), b, 1.0)), line))
    heel = new["thumb_heel"]
    thumb = [(put(heel["stl"], heel["print_to_hand"]), printed),
             (put(asm["thumb_carrier"]["stl"], asm["thumb_carrier"]["print_to_hand"]), (0.95, 0.65, 0.25))]
    for n, p in t.approaches().items():
        if p[0, 0] < 0:
            d = p[2] - p[1]
            end = p[1] + d * min(1, 28 / d[1])
            thumb += [(mesh_of(rod(p[0] - [0, 14, 0], p[1], 1.0)), line), (mesh_of(rod(p[1], end, 1.0)), line)]
    return knuckle, thumb


def h_link(item, frame):
    """Seat a link print by its centre of volume; the bed face is the palm side."""
    m = tm.load(HERE / item["stl"])
    m.apply_transform(np.r_[np.c_[frame[:3, :3], np.zeros(3)], [[0, 0, 0, 1]]])
    m.apply_translation(np.array(item["center_mm"]) - m.center_mass)
    return m


def main(size=(760, 820)):
    knuckle, thumb = scene()
    views = [((-170, 150, -230), (-28, 100, -8), 72, knuckle), ((-150, 60, -120), (-32, 28, -6), 40, thumb)]
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(size[0] * len(views), size[1])
    for k, (eye, focus, scale, items) in enumerate(views):
        ren = vtk.vtkRenderer()
        ren.SetBackground(1, 1, 1)
        ren.SetViewport(k / len(views), 0, (k + 1) / len(views), 1)
        win.AddRenderer(ren)
        for mesh, color in items:
            data = vtk.vtkPolyData()
            pts, cells = vtk.vtkPoints(), vtk.vtkCellArray()
            for v in mesh.vertices:
                pts.InsertNextPoint(v)
            for f in mesh.faces:
                cells.InsertNextCell(3, f.tolist())
            data.SetPoints(pts)
            data.SetPolys(cells)
            normals = vtk.vtkPolyDataNormals()
            normals.SetInputData(data)
            normals.SetFeatureAngle(35)
            mapper = vtk.vtkPolyDataMapper()
            mapper.SetInputConnection(normals.GetOutputPort())
            actor = vtk.vtkActor()
            actor.SetMapper(mapper)
            actor.GetProperty().SetColor(*color)
            ren.AddActor(actor)
        cam = ren.GetActiveCamera()
        cam.SetPosition(*eye)
        cam.SetFocalPoint(*focus)
        cam.SetViewUp(0, 1, 0)
        cam.ParallelProjectionOn()
        cam.SetParallelScale(scale)
        ren.ResetCameraClippingRange()
    win.Render()
    grab = vtk.vtkWindowToImageFilter()
    grab.SetInput(win)
    png = vtk.vtkPNGWriter()
    png.SetFileName(str(t.DEST / "preview.png"))
    png.SetInputConnection(grab.GetOutputPort())
    png.Write()


if __name__ == "__main__":
    main()
