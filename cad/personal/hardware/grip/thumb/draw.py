"""preview.png: python -m hardware.grip.thumb.draw"""

from pathlib import Path

import numpy as np
import vtk
from vtk.util import numpy_support as vn

from hardware.thumb import module as M

from .scene import mesh, shape

INK, PALM, ADDED, CARRIER, STEEL = (0.15, 0.17, 0.18), (0.62, 0.66, 0.68), (0.85, 0.45, 0.2), (0.28, 0.55, 0.62), (0.4, 0.4, 0.42)


def actor(m, color, opacity=1.0, move=None):
    m = m.copy()
    if move is not None:
        m.apply_transform(move)
    data, pts, cells = vtk.vtkPolyData(), vtk.vtkPoints(), vtk.vtkCellArray()
    pts.SetData(vn.numpy_to_vtk(np.asarray(m.vertices), deep=True))
    ids = np.c_[np.full(len(m.faces), 3), m.faces].astype(np.int64).ravel()
    cells.ImportLegacyFormat(vn.numpy_to_vtkIdTypeArray(ids, deep=True))
    data.SetPoints(pts)
    data.SetPolys(cells)
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(data)
    normals.SetFeatureAngle(25)
    normals.SplittingOn()
    mapper, a = vtk.vtkPolyDataMapper(), vtk.vtkActor()
    mapper.SetInputConnection(normals.GetOutputPort())
    mapper.ScalarVisibilityOff()
    a.SetMapper(mapper)
    a.GetProperty().SetColor(*color)
    a.GetProperty().SetOpacity(opacity)
    a.GetProperty().SetSpecular(0.1)
    return a


def main():
    joint = M.frames()[0]
    apart = np.eye(4)
    apart[:3, 3] = 14 * joint[:3, 1] - 6 * joint[:3, 2]
    grip = M.swing(M.Q_MAX)
    views = [("Apart", apart), ("At rest", np.eye(4)), ("36 deg, seated", grip)]
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetSize(1500, 640)
    win.SetMultiSamples(8)
    palm, added, carrier, base, pin = shape("palm_10_with_seat"), shape("thumb_seat_support"), shape("thumb_carrier"), mesh("thumb_base"), mesh("thumb_hinge_pin")
    # Push the overlay out a hair so the union shows in its own colour
    added.vertices += 0.02 * added.vertex_normals
    for i, (title, move) in enumerate(views):
        r = vtk.vtkRenderer()
        r.SetViewport(i / 3, 0, (i + 1) / 3, 1)
        r.SetBackground(1, 1, 1)
        for a in (actor(palm, PALM), actor(added, ADDED), actor(carrier, CARRIER, move=move), actor(pin, STEEL)):
            r.AddActor(a)
        if i:
            r.AddActor(actor(base, (0.9, 0.9, 0.88), move=move))
        text = vtk.vtkTextActor()
        text.SetInput(title)
        text.GetTextProperty().SetColor(*INK)
        text.GetTextProperty().SetFontSize(24)
        text.SetPosition(18, 600)
        r.AddViewProp(text)
        c, cam = joint[:3, 3] + 14 * joint[:3, 1] + np.array([0, 0, -4]), r.GetActiveCamera()
        cam.SetFocalPoint(*c)
        cam.SetPosition(*(c + 200 * (-0.75 * joint[:3, 0] - 0.35 * joint[:3, 1] - 0.75 * joint[:3, 2])))
        cam.SetViewUp(*joint[:3, 1])
        cam.ParallelProjectionOn()
        cam.SetParallelScale(42)
        r.ResetCameraClippingRange()
        win.AddRenderer(r)
    win.Render()
    grab, png = vtk.vtkWindowToImageFilter(), vtk.vtkPNGWriter()
    grab.SetInput(win)
    grab.ReadFrontBufferOff()
    png.SetFileName(str(Path(__file__).resolve().parent / "preview.png"))
    png.SetInputConnection(grab.GetOutputPort())
    png.Write()


if __name__ == "__main__":
    main()
