"""preview.png from the merged hand.   python -m hardware.assist.render [--cache FOLDER]"""

import argparse

import numpy as np
import vtkmodules.all as vtk
from PIL import Image
from vtkmodules.util.numpy_support import numpy_to_vtk, vtk_to_numpy

from .build import HERE, cache_folder, merged, poses
from .geometry import Assist

COLORS = {"frame": (70, 95, 100), "carrier": (120, 145, 142), "link": (222, 224, 218), "steel": (170, 180, 188), "pin": (140, 155, 162)}
NEW = {"assist_sheath_clamp": (240, 180, 60)}


def poly(v, f):
    p, c = vtk.vtkPoints(), vtk.vtkCellArray()
    p.SetData(numpy_to_vtk(np.ascontiguousarray(v, float), deep=True))
    for t in f:
        c.InsertNextCell(3, [int(i) for i in t])
    d = vtk.vtkPolyData()
    d.SetPoints(p)
    d.SetPolys(c)
    n = vtk.vtkPolyDataNormals()
    n.SetInputData(d)
    n.SetFeatureAngle(30)
    n.Update()
    return n.GetOutput()


def tube(points, r):
    p = vtk.vtkPoints()
    for x in points:
        p.InsertNextPoint(*x)
    line = vtk.vtkPolyLineSource()
    line.SetPoints(p)
    t = vtk.vtkTubeFilter()
    t.SetInputConnection(line.GetOutputPort())
    t.SetRadius(r)
    t.SetNumberOfSides(12)
    t.Update()
    return t.GetOutput()


def shot(items, eye, focus, up, height, size):
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    for data, rgb in items:
        m = vtk.vtkPolyDataMapper()
        m.SetInputData(data)
        m.ScalarVisibilityOff()
        a = vtk.vtkActor()
        a.SetMapper(m)
        a.GetProperty().SetColor(*[c / 255 for c in rgb])
        a.GetProperty().SetAmbient(0.25)
        ren.AddActor(a)
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(*size)
    win.AddRenderer(ren)
    cam = ren.GetActiveCamera()
    cam.SetFocalPoint(*focus)
    cam.SetPosition(*(np.asarray(focus, float) + 300 * np.asarray(eye, float) / np.linalg.norm(eye)))
    cam.SetViewUp(*up)
    cam.ParallelProjectionOn()
    cam.SetParallelScale(height / 2)
    ren.ResetCameraClippingRange()
    win.Render()
    g = vtk.vtkWindowToImageFilter()
    g.SetInput(win)
    g.ReadFrontBufferOff()
    g.Update()
    i = g.GetOutput()
    w, h, _ = i.GetDimensions()
    return Image.fromarray(vtk_to_numpy(i.GetPointData().GetScalars()).reshape(h, w, -1)[::-1, :, :3])


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cache")
    a = Assist()
    parts = merged(cache_folder(ap.parse_args().cache))

    def scene(pose, only=lambda n: True):
        T = a.h.transforms(pose)
        out = [(poly(m.vertices @ T[b][:3, :3].T + T[b][:3, 3], m.faces), NEW.get(n, COLORS[g]))
               for n, g, b, m in parts if only(n)]
        return out + [(tube(p, 0.3), (210, 40, 40)) for p in a.routes(pose).values()]

    p = poses(a)
    panels = [
        shot(scene(p["rest"]), (0, -0.35, -1), (3, 60, 0), (0, 1, 0), 150, (900, 1000)),
        shot(scene(p["rest"], lambda n: n.startswith(("palm", "assist"))), (0.15, 1, 0.55), (0, 6, -2), (0, 0, 1), 36, (900, 500)),
        shot(scene(p["grip_target"], lambda n: n.startswith(("index", "palm"))), (-1, -0.2, -0.75), (-27, 92, -6), (0, 0, 1), 46, (900, 500)),
    ]
    sheet = Image.new("RGB", (1800, 1000), "white")
    for i, at in zip(panels, ((0, 0), (900, 0), (900, 500))):
        sheet.paste(i, at)
    sheet.save(HERE / "preview.png")


if __name__ == "__main__":
    main()
