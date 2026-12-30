"""preview.png: the hand on the bottle with the pads in place, and a section through every contact. About 10 s."""
import json

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh as tm
from matplotlib.collections import LineCollection

from geometry import AXIS, CENTER, CONTACT, HERE, KIN, POSES, RADIUS, rigid, skin, to_pad


def view(pads, parts, t):
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy
    ren, win = vtk.vtkRenderer(), vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(1100, 1300)
    win.AddRenderer(ren)
    ren.SetBackground(1, 1, 1)

    def add(v, f, color, alpha=1.0):
        d = vtk.vtkPolyData()
        p = vtk.vtkPoints()
        p.SetData(numpy_to_vtk(np.asarray(v, float), deep=True))
        c = vtk.vtkCellArray()
        c.SetCells(len(f), numpy_to_vtkIdTypeArray(np.c_[np.full(len(f), 3), f].astype(np.int64).ravel(), deep=True))
        d.SetPoints(p)
        d.SetPolys(c)
        m = vtk.vtkPolyDataMapper()
        m.SetInputData(d)
        a = vtk.vtkActor()
        a.SetMapper(m)
        a.GetProperty().SetColor(*color)
        a.GetProperty().SetOpacity(alpha)
        ren.AddActor(a)
    for b, m in parts.values():
        add(tm.transform_points(m.vertices, t[b]), m.faces, (.70, .74, .74))
    for b, m in pads.values():
        add(tm.transform_points(m.vertices, t[b]), m.faces, (.93, .45, .12))
    cyl = tm.creation.cylinder(RADIUS, segment=[CENTER - 75 * AXIS, CENTER + 60 * AXIS], sections=96)
    add(cyl.vertices, cyl.faces, (.45, .75, .95), 0.18)
    cam = ren.GetActiveCamera()
    cam.SetFocalPoint(0, 88, -38)
    cam.SetPosition(60, -90, -330)
    cam.SetViewUp(0, 1, -.3)
    cam.ParallelProjectionOn()
    cam.SetParallelScale(100)
    ren.ResetCameraClippingRange()
    win.Render()
    f = vtk.vtkWindowToImageFilter()
    f.SetInput(win)
    f.Update()
    im = f.GetOutput()
    w, h, _ = im.GetDimensions()
    return vtk_to_numpy(im.GetPointData().GetScalars()).reshape(h, w, -1)[::-1]


def main():
    parts = rigid()
    pads = {n: (c["bone"], tm.load_mesh(HERE / c["stl"])) for n, c in json.loads((HERE / "changes.json").read_text()).items()}
    load = json.loads((HERE / "report.json").read_text())["pads"]
    q = POSES["bottle"]
    w, t = KIN.world(q), KIN.transforms(q)
    fig = plt.figure(figsize=(17, 8.2))
    gs = fig.add_gridspec(3, 7, width_ratios=[1, 1, 1, 1, 1, .1, 3.3], left=.02, right=.99, top=.94, bottom=.03, wspace=.12, hspace=.2)
    a = fig.add_subplot(gs[:, 6])
    a.imshow(view(pads, parts, t))
    a.axis("off")
    a.set_title("Bottle pose, glove hidden. Orange: pads", fontsize=11)
    v, tri = skin("bottle")
    cyl = tm.creation.cylinder(RADIUS, segment=[CENTER - 90 * AXIS, CENTER + 90 * AXIS], sections=720)
    order = [n for k in range(3) for n in list(pads)[k:12:3] + list(pads)[12 + k:13 + k]]
    for k, n in enumerate(order):
        b, m = pads[n]
        a = fig.add_subplot(gs[k // 5, k % 5])
        at = load[n]["bottle"]["middle"]["centre_uv"][1]
        for x, frame, col, lw in ((parts[CONTACT[b][0]][1], KIN.neutral, "#3b6d6d", 1), (m, KIN.neutral, "#e0701c", 1.6),
                                  (tm.Trimesh(v, tri, process=False), w, "k", 1), (cyl, w, "#4aa3dd", 1.4)):
            s = tm.intersections.mesh_plane(tm.Trimesh(to_pad(x.vertices, b, frame), x.faces, process=False), [0, 1, 0], [0, at, 0])
            a.add_collection(LineCollection(s[:, :, [0, 2]], colors=col, lw=lw))
        a.set(xlim=(-11, 11), ylim=(-8, 13), aspect="equal", xticks=[], yticks=[])
        a.set_title(f"{n[4:].replace('_', ' ')}: {load[n]['bottle']['bare_travel_mm']:.1f} > {load[n]['bottle']['free_travel_mm']:.1f} mm", fontsize=8.5)
    fig.suptitle("Sections at the contact. Teal: printed link. Orange: foam. Black: glove. Blue: 65 mm bottle. Title: gap behind the glove, before > after.", x=.33, fontsize=11)
    fig.savefig(HERE / "preview.png", dpi=95)


if __name__ == "__main__":
    main()
