# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["vtk==9.5.2"]
# ///
"""Offscreen render of posed parts, for checking the CAD by eye.

The vtk and cadquery-ocp wheels crash in one process, so render() (called from the CAD side)
tessellates and hands the triangles to this file running as its own uv script.
"""

import json
import subprocess
import sys
import tempfile
from pathlib import Path

COLORS = {"base": (.35, .38, .42), "proximal": (.93, .60, .20), "middle": (.25, .55, .85),
          "distal": (.90, .88, .82), "pin": (.75, .78, .8), "flexor": (.85, .1, .15), "elastic": (.1, .6, .25)}


def _actor(verts, tris, color):
    pts, cells = vtk.vtkPoints(), vtk.vtkCellArray()
    for v in verts:
        pts.InsertNextPoint(*v)
    for t in tris:
        cells.InsertNextCell(3, t)
    poly = vtk.vtkPolyData()
    poly.SetPoints(pts)
    poly.SetPolys(cells)
    n = vtk.vtkPolyDataNormals()
    n.SetInputData(poly)
    n.SetFeatureAngle(25)
    n.SplittingOn()
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(n.GetOutputPort())
    m.ScalarVisibilityOff()
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(*color)
    a.GetProperty().SetSpecular(0.15)
    return a


def render(views, path, size=(1500, 700)):
    """views: list of (viewport, shapes dict, camera direction, up, focal point, parallel scale)."""
    out = []
    for vp, shapes, *cam in views:
        mesh = {}
        for k, s in shapes.items():
            v, t = s.tessellate(0.05, 0.2)
            mesh[k] = ([p.toTuple() for p in v], t)
        out.append((vp, mesh, *cam))
    with tempfile.TemporaryDirectory() as tmp:
        scene = Path(tmp) / "scene.json"
        scene.write_text(json.dumps(out))
        subprocess.run(["uv", "run", "--script", __file__, str(scene), str(path), *map(str, size)],
                       check=True, timeout=120)


def _draw(views, path, size):
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(*size)
    for vp, shapes, direction, up, focal, scale in views:
        ren = vtk.vtkRenderer()
        ren.SetViewport(*vp)
        ren.SetBackground(1, 1, 1)
        for k, s in shapes.items():
            ren.AddActor(_actor(*s, COLORS.get(k.rstrip("0123456789"), (.6, .6, .6))))
        cam = ren.GetActiveCamera()
        cam.ParallelProjectionOn()
        cam.SetFocalPoint(*focal)
        cam.SetPosition(*[f + 300 * d for f, d in zip(focal, direction)])
        cam.SetViewUp(*up)
        cam.SetParallelScale(scale)
        win.AddRenderer(ren)
        ren.ResetCameraClippingRange()
    win.Render()
    grab = vtk.vtkWindowToImageFilter()
    grab.SetInput(win)
    grab.ReadFrontBufferOff()
    out = vtk.vtkPNGWriter()
    out.SetFileName(str(path))
    out.SetInputConnection(grab.GetOutputPort())
    out.Write()


if __name__ == "__main__":
    import vtk

    _draw(json.loads(Path(sys.argv[1]).read_text()), sys.argv[2], (int(sys.argv[3]), int(sys.argv[4])))
