"""Draws interface.svg (dimensions) and preview.png (render). Run bench.py first."""

import json

import matplotlib
import numpy as np
import vtk

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle  # noqa: E402

import bench as b  # noqa: E402

plt.rcParams.update({"svg.fonttype": "none", "svg.hashsalt": "bench", "font.family": "sans-serif", "font.size": 8})
INK, DIM, SEAT, STAND = "#222222", "#666666", "#c05a00", "#1f5fa8"


def dim(ax, p, q, text, at=(0, 0)):
    ax.annotate("", p, q, arrowprops={"arrowstyle": "<->", "color": DIM, "lw": 0.7, "shrinkA": 0, "shrinkB": 0})
    m = np.add(p, q) / 2 + at
    ax.text(*m, text, ha="center", va="center", color=DIM, bbox={"fc": "white", "ec": "none", "pad": 0.8})


def lead(ax, point, label, text, color):
    ax.annotate(text, point, label, color=color, ha="center", va="center", arrowprops={"arrowstyle": "-", "color": color, "lw": 0.7})


def interface():
    fig, (ax, cut) = plt.subplots(1, 2, figsize=(11, 5.6), width_ratios=(1.5, 1))
    # Rear view: looking along +Y, so +X is to the right.
    hx, hz, r = b.HEEL_X / 2, b.HEEL_Z / 2, b.HEEL_R
    ax.add_patch(FancyBboxPatch((r - hx, r - hz), b.HEEL_X - 2 * r, b.HEEL_Z - 2 * r, boxstyle=f"round,pad={r}", fc="#f2f2f2", ec=INK))
    ax.add_patch(Rectangle((-24, -b.CLAMP_Z), 48, 2 * b.CLAMP_Z, fc="none", ec=INK, ls="--", lw=0.8))
    w, h = b.WINDOW
    ax.add_patch(Rectangle((-w / 2, -h / 2), w, h, fc="white", ec=INK))
    ax.text(0, 0, f"window\n{w} x {h}", ha="center", va="center")
    for x, z in b.four(*b.PALM_BOLT):
        ax.add_patch(Circle((x, z), b.TOOL_D / 2, fc="white", ec=INK, ls=":"))
        ax.add_patch(Circle((x, z), b.CLEAR / 2, fc="white", ec=INK))
    for x, z in b.four(b.STAND_BOLT, b.STAND_BOLT):
        ax.add_patch(Circle((x, z), b.PILOT / 2, fc="white", ec=STAND))
    for x, z in b.ports():
        ax.add_patch(Circle((x, z), b.SEAT_D / 2, fc="white", ec=SEAT))
        ax.add_patch(Circle((x, z), b.STOP_D / 2, fc=SEAT, ec="none"))
    for x in (-24, 24):
        for i, z in enumerate(b.PORT_Z):
            ax.text(x + np.sign(x) * 2.4, z, f"{'T' if x < 0 else 'L'}{i + 1}", color=SEAT, ha="center", va="center", fontsize=6.5)
    dim(ax, (-hx, 26), (hx, 26), f"{b.HEEL_X:g} heel, corners R{r:g}")
    dim(ax, (-24, 22), (24, 22), "48 ports")
    dim(ax, (-18, -21), (18, -21), "36 palm screws")
    dim(ax, (-10, -25), (10, -25), "20 stand screws")
    dim(ax, (-34, -hz), (-34, hz), f"{b.HEEL_Z:g}")
    dim(ax, (34, -8), (34, 8), "16")
    dim(ax, (39, -10), (39, 10), "20")
    dim(ax, (-39, -b.CLAMP_Z), (-39, b.CLAMP_Z), f"{2 * b.CLAMP_Z:g}")
    lead(ax, (18, -11.2), (31, -30), f"4 x M3x10 button head\n{b.CLEAR} hole, {b.TOOL_D} tool bore", INK)
    lead(ax, (-10, -11.3), (-26, -30), f"4 x {b.PILOT} pilot, {b.STAND_PILOT} deep\nfrom the rear face", STAND)
    lead(ax, (-24, 8.3), (-31, 31.5), f"10 x {b.SEAT_D} seat, {b.STOP_D} line hole, pitch 3.6", SEAT)
    ax.set(xlim=(-45, 45), ylim=(-35, 35), title="From behind the wrist (+X little side, +Z back of the hand)")
    # Section through one row of ports, hand to the right.
    row = np.array(b.PORT_Z)
    cut.add_patch(Rectangle((b.REAR, -b.CLAMP_Z), -b.REAR, 2 * b.CLAMP_Z, fc="none", ec="none"))
    cut.fill([b.REAR, -8, -3.5, 0, 0, -3.5, -8, b.REAR], [-16.6, -16.6, -12.1, -12.1, 12.1, 12.1, 16.6, 16.6], fc="#e4e4e4", ec=INK)
    cut.add_patch(Rectangle((0, -12.1), 11.4, 24.2, fc="#f7f1e6", ec=INK))
    for z in row:
        cut.add_patch(Rectangle((b.REAR, z - b.SEAT_D / 2), b.STOP_Y - b.REAR, b.SEAT_D, fc="white", ec=INK, lw=0.6))
        cut.add_patch(Rectangle((b.STOP_Y, z - b.STOP_D / 2), -b.STOP_Y, b.STOP_D, fc="white", ec=INK, lw=0.6))
        cut.add_patch(Rectangle((0, z - b.PORT_D / 2), 11.4, b.PORT_D, fc="white", ec=INK, lw=0.6))
        for s in (-1, 1):
            cut.add_patch(Rectangle((-26, z + s * 0.75 - 0.25), 26 + b.STOP_Y, 0.5, fc=SEAT, ec="none"))
        cut.plot([-28, 13], [z, z], color=STAND, lw=1.2)
    cut.plot([b.SHELF] * 2, [-19, 19], color=DIM, ls="--", lw=0.8)
    cut.text(-14, 18, "cap clamps\nsheath here", ha="center", color=DIM)
    dim(cut, (b.STOP_Y, -20), (0, -20), "")
    cut.text(-1.2, -22, "2.5 stop", ha="center", color=DIM)
    dim(cut, (b.REAR, -26), (0, -26), "20")
    dim(cut, (0, -26), (11.4, -26), "11.4")
    cut.text(5.7, 14, "palm heel", ha="center")
    cut.text(-27, 11, "sheath\n2 OD, 1 ID", color=SEAT, ha="center")
    cut.text(15, 0, "0.5 line", color=STAND, va="center")
    cut.set(xlim=(-32, 23), ylim=(-31, 24), title="Section at x = 24 (+Y to the right)")
    for a in (ax, cut):
        a.set_aspect("equal")
        a.axis("off")
    fig.tight_layout()
    fig.savefig(b.HERE / "interface.svg", metadata={"Date": None})
    return fig


def render(path, size=(800, 760)):
    colors = {"sheath_adapter": (0.25, 0.5, 0.8), "sheath_cap": (0.95, 0.6, 0.2), "stand_upright": (0.75, 0.78, 0.8), "stand_base": (0.6, 0.64, 0.68)}
    parts = json.loads((b.HERE / "manifest.json").read_text())["parts"]
    items = [(b.HERE / p["stl"], colors[n], np.array(t)) for n, p in parts.items() for t in p["T_hand_from_stl"]]
    items.append((b.HERE.parents[1] / "models/rest.stl", (0.95, 0.85, 0.75), np.eye(4)))
    views = [((260, 250, 120), (0, 45, -58), 128, items), ((-90, -110, 60), (0, -10, 0), 34, items[:3])]
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(size[0] * len(views), size[1])
    for k, (eye, focus, scale, shown) in enumerate(views):
        ren = vtk.vtkRenderer()
        ren.SetBackground(1, 1, 1)
        ren.SetViewport(k / len(views), 0, (k + 1) / len(views), 1)
        win.AddRenderer(ren)
        for file, color, t in shown:
            reader = vtk.vtkSTLReader()
            reader.SetFileName(str(file))
            normals = vtk.vtkPolyDataNormals()
            normals.SetInputConnection(reader.GetOutputPort())
            mapper = vtk.vtkPolyDataMapper()
            mapper.SetInputConnection(normals.GetOutputPort())
            actor = vtk.vtkActor()
            actor.SetMapper(mapper)
            actor.GetProperty().SetColor(*color)
            m = vtk.vtkMatrix4x4()
            m.DeepCopy(t.ravel())
            actor.SetUserMatrix(m)
            ren.AddActor(actor)
        cam = ren.GetActiveCamera()
        cam.SetPosition(*eye)
        cam.SetFocalPoint(*focus)
        cam.SetViewUp(0, 0, 1)
        cam.ParallelProjectionOn()
        cam.SetParallelScale(scale)
        ren.ResetCameraClippingRange()
    win.Render()
    grab = vtk.vtkWindowToImageFilter()
    grab.SetInput(win)
    png = vtk.vtkPNGWriter()
    png.SetFileName(str(path))
    png.SetInputConnection(grab.GetOutputPort())
    png.Write()


if __name__ == "__main__":
    interface()
    render(b.HERE / "preview.png")
