"""preview.png: the changed parts from the back of the hand, and a cut through the index lock.

    cd cad/personal && HAND_OUT=/path/to/out python -m hardware.grip.knuckles.render
"""

import numpy as np
import trimesh as tm
import vtk
from vtk.util import numpy_support as vn

from . import design as ds
from . import hand
from hardware.knuckles.check import about

TEAL, PALE, STEEL, NEW = (0.25, 0.45, 0.46), (0.62, 0.73, 0.71), (0.72, 0.76, 0.79), (0.93, 0.56, 0.2)


def actor(m, color):
    pd, pts, ca = vtk.vtkPolyData(), vtk.vtkPoints(), vtk.vtkCellArray()
    pts.SetData(vn.numpy_to_vtk(np.asarray(m.vertices, float), deep=True))
    cells = np.c_[np.full(len(m.faces), 3), m.faces].astype(np.int64).ravel()
    ca.SetCells(len(m.faces), vn.numpy_to_vtkIdTypeArray(cells, deep=True))
    pd.SetPoints(pts)
    pd.SetPolys(ca)
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(pd)
    normals.SetFeatureAngle(30)
    mapper, a = vtk.vtkPolyDataMapper(), vtk.vtkActor()
    mapper.SetInputConnection(normals.GetOutputPort())
    a.SetMapper(mapper)
    a.GetProperty().SetColor(*color)
    a.GetProperty().SetAmbient(0.25)
    a.GetProperty().SetDiffuse(0.8)
    return a


def view(win, box, items, focus, eye, up, scale):
    r = vtk.vtkRenderer()
    r.SetViewport(*box)
    r.SetBackground(0.97, 0.97, 0.96)
    for m, c in items:
        r.AddActor(actor(m, c))
    cam = r.GetActiveCamera()
    cam.ParallelProjectionOn()
    cam.SetFocalPoint(*focus)
    cam.SetPosition(*(np.asarray(focus) + 200 * np.asarray(eye, float)))
    cam.SetViewUp(*up)
    cam.SetParallelScale(scale)
    r.ResetCameraClippingRange()
    win.AddRenderer(r)


def main():
    parts = hand.modified()
    load = lambda n: tm.load_mesh(hand.HERE / f"stl/{n}.stl")
    ties = [load(f"palm_tie_{k}") for k in ds.TIES]
    bare = hand.manifold(parts["palm_10"][2])
    for t in ties:
        bare = bare - hand.manifold(t)
    items = [(hand.mesh(bare), TEAL), *((t, NEW) for t in ties)]
    items += [(parts[f"{n}_base"][2], PALE) for n in ds.NAMES]
    items += [(parts[f"{n}_{s}"][2], STEEL) for n in ds.NAMES for s in ("pivot_pin", "play_screw", "return_clamp")]
    items += [(load(f"{n}_splay_lock_seated"), NEW) for n in ds.NAMES]
    # Cut along the finger through the index screw. The base sits on its rest stop.
    n = "index"
    F, g, (u, v) = ds.frame(n), ds.geometry(n), ds.lock_uv(n)
    k = ds.km.build(n)
    x = F[:3, 0]
    at = ds.world(n, u, v, g.R)
    swing = about(k["axis"], k["pivot"], -ds.km.STOP_MARGIN)
    half = lambda m, c: (hand.mesh(hand.manifold(m).trim_by_plane(tuple(x * -g.s), float(-g.s * (x @ at)))), c)
    cut = [half(parts["palm_10"][2], TEAL), half(parts[f"{n}_base"][2].copy().apply_transform(swing), PALE),
           half(load(f"{n}_splay_lock_seated"), NEW)]
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(1800, 900)
    view(win, (0, 0, 0.6, 1), items, (4, 62, 0), (0.12, -0.25, 1), (0, 1, 0), 40)
    view(win, (0.6, 0, 1, 1), cut, at, x * g.s, F[:3, 2], 9.5)
    win.Render()
    grab, out = vtk.vtkWindowToImageFilter(), vtk.vtkPNGWriter()
    grab.SetInput(win)
    grab.ReadFrontBufferOff()
    out.SetInputConnection(grab.GetOutputPort())
    out.SetFileName(str(hand.HERE / "preview.png"))
    out.Write()


if __name__ == "__main__":
    main()
