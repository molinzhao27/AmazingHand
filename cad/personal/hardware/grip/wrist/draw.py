"""Draws routing.png (plan and side view) and preview.png. Run parts.py first."""

import json

import matplotlib
import numpy as np
import trimesh as tm
import vtk

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import parts as p  # noqa: E402
import route as r  # noqa: E402
from hardware.bench import bench as b  # noqa: E402

INK, ASSIST, MAIN, SIDE = "#222222", "#c05a00", "#1f5fa8", "#7a7a7a"
RGB = {"assist": (0.85, 0.4, 0.05), "flex": (0.15, 0.4, 0.75), "side": (0.6, 0.6, 0.62)}


def color(n):
    return ASSIST if "assist" in n else MAIN if n.endswith("flex") else SIDE


def routing(c):
    s, rows = r.stations(c), r.table(c)
    fig, (ax, side) = plt.subplots(2, 1, figsize=(11, 9.4), height_ratios=(4.2, 1), sharex=True)
    for n, v in rows.items():
        q = r.path(c, n, 2.0)
        for a, k in ((ax, 0), (side, 2)):
            a.plot(q[:, 1], q[:, k], color=color(n), lw=2.2 if a is ax else 1.6, zorder=3 if "assist" in n else 2)
        ax.text(s["rack"] - 14, v["rack_xz"][0], f"{v['order']}  {n}  {v['tube_mm']:.0f} mm", ha="right", va="center", color=color(n), fontsize=9)
    marks = [(s["rack"] - 4, "rack exits"), *((s[k], f"{k} comb") for k in c["combs"]["at"]), (b.REAR - b.UP_T - p.WRIST_T / 2, "wrist comb")]
    for y, label in marks:
        half = max(abs(r.at(c, n, [y])[0][0]) for n in rows if label != "wrist comb" or n in p.wrist_names(c)) + 8
        ax.plot([y, y], [-half, half], color=INK, lw=5, alpha=0.25, solid_capstyle="butt")
        ax.text(y, -half - (28 if label == "wrist comb" else 5), f"{label}\ny = {y:.0f}", ha="center", va="top", fontsize=9)
        side.axvline(y, color=INK, lw=4, alpha=0.18)
    ax.add_patch(plt.Rectangle((b.REAR, -28.5), 20, 57, fc="#dddddd", ec=INK, zorder=1))
    ax.text(-10, 33, "adapter", ha="center", va="bottom", fontsize=9)
    ax.set(ylabel="x (mm), little side is up", ylim=(-202, 180), xlim=(-500, 20))
    side.axhline(r.deck_z(c), color="#a07840", lw=2)
    side.text(-495, r.deck_z(c) - 1.2, "deck top / rack mounting face", va="top", color="#a07840", fontsize=9)
    side.set(ylabel="z (mm)", xlabel="y (mm), hand to the right", ylim=(-15, 11))
    for a in (ax, side):
        a.spines[["top", "right"]].set_visible(False)
    ax.set_title("Fourteen tubes, ten commands: assist (orange), main bend (blue), spread and thumb swing (grey)", fontsize=11)
    fig.tight_layout()
    fig.savefig(p.HERE / "routing.png", dpi=130)


def poly(mesh):
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
    d, pts, cells = vtk.vtkPolyData(), vtk.vtkPoints(), vtk.vtkCellArray()
    pts.SetData(numpy_to_vtk(np.asarray(mesh.vertices, float), deep=True))
    f = np.c_[np.full(len(mesh.faces), 3), mesh.faces].astype(np.int64)
    cells.ImportLegacyFormat(numpy_to_vtkIdTypeArray(f.ravel(), deep=True))
    d.SetPoints(pts), d.SetPolys(cells)
    return d


def from_solid(s):
    v, f = s.tessellate(0.05, 0.2)
    return tm.Trimesh([q.toTuple() for q in v], f)


def tube_mesh(c, name, sides=20):
    q = r.path(c, name, 2.0)
    t = np.gradient(q, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    u = np.cross(t, [0.0, 0.0, 1.0])
    u /= np.linalg.norm(u, axis=1)[:, None]
    w, a = np.cross(t, u), np.linspace(0, 2 * np.pi, sides, endpoint=False)
    v = q[:, None] + r.OD / 2 * (np.cos(a)[None, :, None] * u[:, None] + np.sin(a)[None, :, None] * w[:, None])
    i, j = np.meshgrid(np.arange(len(q) - 1) * sides, np.arange(sides), indexing="ij")
    k = (j + 1) % sides
    f = np.stack([i + j, i + k, i + sides + k, i + j, i + sides + k, i + sides + j], -1).reshape(-1, 3)
    return tm.Trimesh(v.reshape(-1, 3), f, process=False)


def preview(c, size=(1000, 800)):
    made, holes = p.build(c)
    dk = p.deck(c, holes)
    board = b.box(dk["x0"], dk["x1"], dk["y0"], dk["y1"], dk["top"] - p.BOARD_T, dk["top"])
    bench = json.loads((b.HERE / "manifest.json").read_text())["parts"]
    old = [(tm.load(b.HERE / bench[n]["stl"]).apply_transform(np.array(t)), (0.78, 0.8, 0.82)) for n in ("sheath_adapter", "sheath_cap", "stand_base") for t in bench[n]["T_hand_from_stl"]]
    new = [(from_solid(s), (0.35, 0.68, 0.55)) for s in made.values()]
    tubes = [(tube_mesh(c, n), RGB[r.kind(n)]) for n in c["lines"]]
    skin = [(tm.load(b.HERE.parents[1] / "models/rest.stl"), (0.95, 0.88, 0.8))]
    views = [((-420, -900, 620), (20, -140, -45), 245, [*old, *new, *tubes, *skin, (from_solid(board), (0.86, 0.76, 0.6))]),
             ((-120, -240, 150), (0, -40, -4), 46, [*old, *new, *tubes])]
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1), win.SetMultiSamples(8), win.SetSize(size[0] * 2, size[1])
    for k, (eye, focus, scale, shown) in enumerate(views):
        ren = vtk.vtkRenderer()
        ren.SetBackground(1, 1, 1), ren.SetViewport(k / 2, 0, (k + 1) / 2, 1)
        win.AddRenderer(ren)
        for mesh, rgb in shown:
            nrm = vtk.vtkPolyDataNormals()
            nrm.SetInputData(poly(mesh)), nrm.SetFeatureAngle(35)
            m = vtk.vtkPolyDataMapper()
            m.SetInputConnection(nrm.GetOutputPort())
            a = vtk.vtkActor()
            a.SetMapper(m), a.GetProperty().SetColor(*rgb)
            ren.AddActor(a)
        cam = ren.GetActiveCamera()
        cam.SetPosition(*eye), cam.SetFocalPoint(*focus), cam.SetViewUp(0, 0, 1)
        cam.ParallelProjectionOn(), cam.SetParallelScale(scale)
        ren.ResetCameraClippingRange()
    win.Render()
    grab, png = vtk.vtkWindowToImageFilter(), vtk.vtkPNGWriter()
    grab.SetInput(win)
    png.SetFileName(str(p.HERE / "preview.png")), png.SetInputConnection(grab.GetOutputPort()), png.Write()


if __name__ == "__main__":
    routing(r.load())
    preview(r.load())
