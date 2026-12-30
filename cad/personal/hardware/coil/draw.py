"""preview.png: both joints with the existing parts, real wire at the coil ends."""

import vtk

import coil as c


def show(asm, eye, focus, scale, box, win):
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    ren.SetViewport(*box)
    win.AddRenderer(ren)
    for n, child in asm.objects.items():
        if child.obj is None:
            continue
        v, f = child.obj.tessellate(0.02, 0.2)
        pts, cells = vtk.vtkPoints(), vtk.vtkCellArray()
        for p in v:
            pts.InsertNextPoint(p.toTuple())
        for t in f:
            cells.InsertNextCell(3, t)
        d = vtk.vtkPolyData()
        d.SetPoints(pts), d.SetPolys(cells)
        norm = vtk.vtkPolyDataNormals()
        norm.SetInputData(d), norm.SetFeatureAngle(35)
        m = vtk.vtkPolyDataMapper()
        m.SetInputConnection(norm.GetOutputPort()), m.ScalarVisibilityOff()
        a = vtk.vtkActor()
        a.SetMapper(m)
        a.GetProperty().SetColor(*child.color.toTuple()[:3])
        a.GetProperty().SetAmbient(0.25)
        ren.AddActor(a)
    cam = ren.GetActiveCamera()
    cam.SetPosition(*eye), cam.SetFocalPoint(*focus), cam.SetViewUp(0, 0, 1)
    cam.ParallelProjectionOn(), cam.SetParallelScale(scale)
    ren.ResetCameraClippingRange()


win = vtk.vtkRenderWindow()
win.SetOffScreenRendering(1), win.SetMultiSamples(8), win.SetSize(1600, 700)
show(c.detail_wrist(), (75, -100, 45), (12, -20, 0), 21, (0, 0, 0.55, 1), win)
show(c.detail_release(), (35, 60, 28), (0, 0, 0), 14, (0.55, 0, 1, 1), win)
win.Render()
grab = vtk.vtkWindowToImageFilter()
grab.SetInput(win), grab.ReadFrontBufferOff()
png = vtk.vtkPNGWriter()
png.SetFileName(str(c.HERE / "preview.png")), png.SetInputConnection(grab.GetOutputPort())
png.Write()
