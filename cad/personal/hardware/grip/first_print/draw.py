"""preview.png: the assembled trial, and the thinnest walls as the slicer lays them.

    python -m hardware.grip.first_print.draw      # about 30 s on three processes, slices the coupon again
"""

import json
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import matplotlib
import numpy as np
import trimesh as tm

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import vtk
from shapely import LineString
from vtk.util.numpy_support import vtk_to_numpy

from hardware.assist.geometry import Assist
from hardware.frames import Kinematics
from hardware.grip.distal import route
from hardware.grip.kit import assembly as kit
from hardware.passage import check as passage
from hardware.passage import toolpath as tp
from hardware.trials import trials as t
from hardware.trials.preview import mesh_of
from palm import box, rod
from printing import check_slicing as slicer
from rig import apply

from . import build as b
from . import slicing as s

INK, PLASTIC, WALL = "#22333b", "#9fc3c1", "#e4572e"
FOOT, BASE, LINK, STEEL, DESK = (0.17, 0.42, 0.46), (0.95, 0.65, 0.25), (0.86, 0.87, 0.85), (0.35, 0.38, 0.4), (0.80, 0.72, 0.62)
MAIN, ASSIST = (0.85, 0.30, 0.1), (0.25, 0.25, 0.75)


def tube(points, d, color):
    return [(mesh_of(rod(p, q, d)), color) for p, q in zip(points, points[1:]) if np.linalg.norm(np.subtract(q, p)) > 0.05]


def scene(pose):
    parts, h, a = kit.make(True), Kinematics(), Assist()
    T = kit.transforms(h, pose, True)
    info = json.loads((b.HERE / "manifest.json").read_text())["parts"]["index_foot"]
    out = [(tm.load_mesh(b.HERE / info["stl"]).apply_transform(np.array(info["print_to_hand"])), FOOT)]
    for name, (group, bone, m) in parts.items():
        if name.startswith("index_"):
            out.append((m.copy().apply_transform(T[bone]), BASE if name == "index_base" else STEEL if group in ("steel", "pin") else LINK))
    low = t.CUT - t.FOOT_T
    out.append((mesh_of(box(-26, low - 6, t.EDGE_Z + 30, 110, 12, 60)), DESK))
    runs = b.lines(assist=a)
    at = lambda k, y: runs[k][0] + (runs[k][1] - runs[k][0]) * (y - runs[k][0][1]) / (runs[k][1] - runs[k][0])[1]
    line = route.solve("index", pose["index"])[2]
    line = np.vstack([at("flex", low - 25), line[line[:, 1] > 65]])
    out += tube(line, 0.9, MAIN)
    way = a.routes(pose)["index_assist"]
    out += tube(np.vstack([at("assist", low - 25), way[2:]]), 0.9, ASSIST)
    return out


def render(items, eye, focus, scale, size=(760, 900)):
    win, ren = vtk.vtkRenderWindow(), vtk.vtkRenderer()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(*size)
    ren.SetBackground(1, 1, 1)
    win.AddRenderer(ren)
    for mesh, color in items:
        data, pts, cells = vtk.vtkPolyData(), vtk.vtkPoints(), vtk.vtkCellArray()
        for v in mesh.vertices:
            pts.InsertNextPoint(v)
        for f in mesh.faces:
            cells.InsertNextCell(3, f.tolist())
        data.SetPoints(pts)
        data.SetPolys(cells)
        normals, mapper, actor = vtk.vtkPolyDataNormals(), vtk.vtkPolyDataMapper(), vtk.vtkActor()
        normals.SetInputData(data)
        normals.SetFeatureAngle(35)
        mapper.SetInputConnection(normals.GetOutputPort())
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
    grab.Update()
    image = grab.GetOutput()
    return vtk_to_numpy(image.GetPointData().GetScalars()).reshape(size[1], size[0], -1)[::-1]


def layers():
    """Beads of the coupon round the two mouths at a few heights, with the drawn outline."""
    info = json.loads((b.HERE / "manifest.json").read_text())["parts"]["lip_coupon"]
    with tempfile.TemporaryDirectory(prefix="first_draw_") as tmp:
        project = b.HERE / "plates/1_lip_coupon.3mf"
        code = slicer.run_slicer(Path(tmp), [str(project)])
    plate, meshes = tp.Plate(tp.beads(code)[0]), passage.project_meshes(project)
    shift = passage.on_bed(meshes["lip_coupon"], b.HERE / info["stl"])
    M = np.linalg.inv(np.array(info["print_to_hand"]))
    c = apply(M, apply(b.link_frame(Assist()), [[-5.5, 3, -7], [3, 21, 0]])) + shift
    lo, hi = c.min(0), c.max(0)
    near = [n for n in plate.near((lo, hi)) if n[2]]
    drawn = passage.drawn_layers(meshes["lip_coupon"], [(x, y) for x, y, _ in near])
    return lo, hi, near, drawn


def outline(ax, area, **k):
    for g in getattr(area, "geoms", [area]):
        for ring in (g.exterior, *g.interiors) if g.geom_type == "Polygon" else ():
            ax.plot(*ring.xy, **k)


def view(pose):
    return render(scene(kit.POSES[pose]), (-210, 135, -150), (-30, 118, -14), 82, (560, 960))


def main():
    views = {"straight": "Straight", "bottle": "Bottle pose, side lock in"}
    with ProcessPoolExecutor(3) as pool:
        sliced, images = pool.submit(layers), {k: pool.submit(view, k) for k in views}
        (lo, hi, near, drawn), images = sliced.result(), {k: v.result() for k, v in images.items()}
    want = (0.84, 1.16, 1.64, 1.96, 2.44, 3.40)
    fig = plt.figure(figsize=(15, 8.6), facecolor="white")
    grid = fig.add_gridspec(2, 5, width_ratios=(1.5, 1.5, 1, 1, 1), wspace=0.05, hspace=0.12, left=0.0, right=0.99, top=0.9, bottom=0.03)
    for k, (pose, title) in enumerate(views.items()):
        ax = fig.add_subplot(grid[:, k])
        ax.imshow(images[pose])
        ax.set_title(title, color=INK, fontsize=13)
        ax.axis("off")
    for k, z in enumerate(want):
        i = min(range(len(near)), key=lambda j: abs(near[j][1] - z))
        a, top, rows = near[i]
        ax = fig.add_subplot(grid[k // 3, 2 + k % 3])
        for kind, width, _, _, p in rows:
            strip = LineString(p).buffer(width / 2, cap_style="flat")
            for g in getattr(strip, "geoms", [strip]):
                ax.fill(*g.exterior.xy, color=PLASTIC, lw=0)
                outline(ax, g, color="white", lw=0.5)
        shape = drawn[i][2]
        outline(ax, shape, color=INK, lw=0.9)
        thin = shape.difference(shape.buffer(-s.THIN / 2).buffer(s.THIN / 2 + 0.02))
        for g in getattr(thin, "geoms", [thin]):
            if g.area > 0.05:
                ax.fill(*g.exterior.xy, color=WALL, alpha=0.75, lw=0)
        ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal")
        ax.set_title(f"layer at {top:.2f} mm", color=INK, fontsize=10)
        ax.axis("off")
    fig.text(0.01, 0.955, "First index finger: main line orange, assist line blue", fontsize=15, color=INK)
    fig.text(0.60, 0.955, "Knuckle end of the coupon as sliced. Orange: drawn walls under 0.62 mm", fontsize=11, color=INK)
    fig.savefig(b.HERE / "preview.png", dpi=100)


if __name__ == "__main__":
    main()
