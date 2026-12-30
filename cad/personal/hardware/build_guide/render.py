"""Orthographic line-and-tone renders with VTK on the CPU, plus the projection used for the callouts."""

import hashlib
from pathlib import Path

import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray

from model import CACHE

# Tone separates printed parts. Line colours repeat on every page.
TONE = {
    "palm": "#a9bbc4", "base": "#d5dfe0", "carrier": "#d5dfe0", "link": "#f6f5f1", "steel": "#59646b",
    "curl": "#e07b1a", "spread": "#00857f", "return": "#8a4fa3", "ghost": "#eceff0",
}


def rgb(c):
    return tuple(int(c[i:i + 2], 16) / 255 for i in (1, 3, 5))


class View:
    """look points into the page and up points up the page. Both are hand-frame vectors."""

    def __init__(self, look, up=(0, 1, 0)):
        self.n = np.asarray(look, float) / np.linalg.norm(look)
        self.r = np.cross(self.n, up)
        self.r /= np.linalg.norm(self.r)
        self.u = np.cross(self.r, self.n)
        self.items = []

    def flat(self, p):
        p = np.asarray(p, float)
        return np.stack([p @ self.r, p @ self.u], -1)

    def add(self, mesh, tone, edges=True, opacity=1.0):
        self.items.append((mesh, TONE.get(tone, tone), edges, opacity))
        return self

    def tube(self, pts, tone, d=0.9):
        self.items.append((np.asarray(pts, float), TONE.get(tone, tone), d, 1.0))
        return self

    def bounds(self, pad=2.0):
        q = np.vstack([self.flat(m if isinstance(m, np.ndarray) else m.vertices) for m, *_ in self.items])
        return np.r_[q.min(0) - pad, q.max(0) + pad]

    def png(self, name, box=None, dpi_mm=14.0, line=0.16):
        """Write out/<name>.png. dpi_mm is pixels per model mm. Returns (path, box in view mm)."""
        box = np.asarray(self.bounds() if box is None else box, float)
        w, h = np.ceil((box[2:] - box[:2]) * dpi_mm).astype(int)
        half, c = np.array([w, h]) / dpi_mm / 2, (box[:2] + box[2:]) / 2
        path = CACHE / f"{name}_{self._key(box, dpi_mm, line)}.png"
        if path.exists():
            return path, np.r_[c - half, c + half]
        ren = vtk.vtkRenderer()
        ren.SetBackground(1, 1, 1)
        ren.RemoveAllLights()
        for d, k in (((0.35, 0.75, 0.9), 0.78), ((-0.8, 0.1, 0.6), 0.30), ((0.4, -0.8, 0.4), 0.14)):
            s = d[0] * self.r + d[1] * self.u - d[2] * self.n
            lamp = vtk.vtkLight()
            lamp.SetLightTypeToSceneLight()
            lamp.SetPositional(False)
            lamp.SetPosition(*(s * 1000))
            lamp.SetFocalPoint(0, 0, 0)
            lamp.SetIntensity(k)
            ren.AddLight(lamp)
        cam = ren.GetActiveCamera()
        focus = c[0] * self.r + c[1] * self.u
        cam.SetFocalPoint(*focus)
        cam.SetPosition(*(focus - 600 * self.n))
        cam.SetViewUp(*self.u)
        cam.ParallelProjectionOn()
        cam.SetParallelScale(h / dpi_mm / 2)
        for item in self.items:
            self._draw(ren, cam, *item, px=max(1.0, line * dpi_mm))
        win = vtk.vtkRenderWindow()
        win.SetOffScreenRendering(1)
        win.SetMultiSamples(8)
        win.SetSize(int(w), int(h))
        win.AddRenderer(ren)
        cam.SetClippingRange(50, 1400)
        win.Render()
        grab = vtk.vtkWindowToImageFilter()
        grab.SetInput(win)
        grab.ReadFrontBufferOff()
        CACHE.mkdir(exist_ok=True)
        out = vtk.vtkPNGWriter()
        out.SetFileName(str(path))
        out.SetInputConnection(grab.GetOutputPort())
        out.Write()
        return path, np.r_[c - half, c + half]

    def _key(self, *args):
        """Same scene, same file. Unchanged pictures are not rendered twice."""
        k = hashlib.md5(Path(__file__).read_bytes())
        for a in (self.n, self.u, *args):
            k.update(np.asarray(a, float).tobytes())
        for shape, *rest in self.items:
            k.update(np.round(shape if isinstance(shape, np.ndarray) else shape.vertices, 5).tobytes())
            k.update(repr(rest).encode())
        return k.hexdigest()[:12]

    def _draw(self, ren, cam, shape, color, edges, opacity, px):
        if isinstance(shape, np.ndarray):
            line = vtk.vtkPolyData()
            pts = vtk.vtkPoints()
            cell = vtk.vtkCellArray()
            cell.InsertNextCell(len(shape))
            for i, p in enumerate(shape):
                pts.InsertNextPoint(p)
                cell.InsertCellPoint(i)
            line.SetPoints(pts)
            line.SetLines(cell)
            tube = vtk.vtkTubeFilter()
            tube.SetInputData(line)
            tube.SetRadius(edges / 2)
            tube.SetNumberOfSides(16)
            tube.CappingOn()
            a = self._actor(ren, tube.GetOutputPort(), color, 1.0)
            a.GetProperty().SetAmbient(0.55)
            a.GetProperty().SetDiffuse(0.5)
            return
        data = vtk.vtkPolyData()
        pts = vtk.vtkPoints()
        pts.SetData(numpy_to_vtk(np.ascontiguousarray(shape.vertices), deep=True))
        f = np.asarray(shape.faces)
        cells = vtk.vtkCellArray()
        cells.SetCells(len(f), numpy_to_vtkIdTypeArray(
            np.c_[np.full(len(f), 3), f].astype(np.int64).ravel(), deep=True))
        data.SetPoints(pts)
        data.SetPolys(cells)
        weld = vtk.vtkCleanPolyData()
        weld.SetInputData(data)
        weld.ToleranceIsAbsoluteOn()
        weld.SetAbsoluteTolerance(1e-3)
        normals = vtk.vtkPolyDataNormals()
        normals.SetInputConnection(weld.GetOutputPort())
        normals.SetFeatureAngle(24)
        normals.ConsistencyOn()
        self._actor(ren, normals.GetOutputPort(), color, opacity)
        if not edges:
            return
        sharp = vtk.vtkFeatureEdges()
        sharp.SetInputConnection(weld.GetOutputPort())
        sharp.SetFeatureAngle(24)
        sharp.BoundaryEdgesOff()
        sharp.NonManifoldEdgesOff()
        sharp.ColoringOff()
        rim = vtk.vtkPolyDataSilhouette()
        rim.SetInputConnection(normals.GetOutputPort())
        rim.SetCamera(cam)
        rim.SetEnableFeatureAngle(0)
        for src, k in ((sharp, 0.8), (rim, 1.5)):
            a = self._actor(ren, src.GetOutputPort(), "#2a343a" if opacity == 1 else "#8b979d", 1.0)
            a.GetProperty().LightingOff()
            a.GetProperty().SetLineWidth(px * k)
            # Lift the ink off the surface it lies on.
            a.AddPosition(*(-0.06 * self.n))

    @staticmethod
    def _actor(ren, port, color, opacity):
        m = vtk.vtkPolyDataMapper()
        m.SetInputConnection(port)
        m.ScalarVisibilityOff()
        a = vtk.vtkActor()
        a.SetMapper(m)
        p = a.GetProperty()
        p.SetColor(*rgb(color))
        p.SetOpacity(opacity)
        p.SetAmbient(0.38)
        p.SetDiffuse(0.72)
        p.SetInterpolationToPhong()
        ren.AddActor(a)
        return a
