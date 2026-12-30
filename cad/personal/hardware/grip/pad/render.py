"""preview.png: palm view with the lines, two sections in the bottle grip, and the core seen from the back."""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh as tm
from matplotlib.collections import LineCollection
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from build import FIT
from check import all_routes
from scene import GRIP, HERE, KIN, bodies, bottle, skin_for

T, parts, skin = KIN.transforms(GRIP), bodies(), skin_for("grip")
core, face = (tm.load_mesh(HERE / "stl" / f"palm_{k}.stl") for k in ("core", "face"))
posed = [(b, m.copy().apply_transform(T[b])) for b, m in parts.values()]
lines = all_routes("grip", GRIP)
fig = plt.figure(figsize=(16, 9.5))


def section(ax, x):
    for m, c, w in [(skin, "k", 1.4)] + [(m, "#2c6d6d" if b == 0 else "#d9822b", 1) for b, m in posed]:
        if m.bounds[0, 0] < x < m.bounds[1, 0]:
            s = tm.intersections.mesh_plane(m, [1, 0, 0], [x, 0, 0])
            if len(s):
                ax.add_collection(LineCollection(s[:, :, 1:], colors=c, lw=w))
    for m, c in ((core, "#64817f"), (face, "#f0c987")):
        s = m.section(plane_origin=[x, 0, 0], plane_normal=[1, 0, 0])
        for q in s.discrete if s is not None else []:
            ax.fill(q[:, 1], q[:, 2], fc=c, ec="k", lw=.5)
    yy, zz = np.meshgrid(np.arange(-5, 130, .5), np.arange(-55, 25, .5))
    ax.contour(yy, zz, bottle(np.c_[np.full(yy.size, x), yy.ravel(), zz.ravel()]).reshape(yy.shape), [0], colors="#2f6fd0", linewidths=1.4)
    for k, v in lines.items():
        for p, r in zip(v[:-1], v[1:]):
            if (p[0] - x) * (r[0] - x) < 0:
                q = p + (r - p) * (x - p[0]) / (r[0] - p[0])
                ax.plot(q[1], q[2], ".", c="#8a2be2" if "assist" in k else "#c0143c")
    ax.set(xlim=(-3, 125), ylim=(-40, 22), aspect="equal", title=f"Section x = {x} mm in the bottle grip", xlabel="Y, mm to the fingers", ylabel="Z, mm")


section(fig.add_subplot(2, 2, 1), 20.0)
section(fig.add_subplot(2, 2, 3), 34.0)
ax = fig.add_subplot(2, 4, (3, 7))
for k, c in (("face_xy", "#f6deb5"), ("core_xy", "#b9cbc9")):
    q = np.array(FIT[k])
    ax.fill(-q[:, 0], q[:, 1], fc=c, ec="k", lw=.9)
for k, v in lines.items():
    ax.plot(-v[:, 0], v[:, 1], c="#8a2be2" if "assist" in k else "#c0143c", lw=1)
ax.plot(-32, 81, "b*", ms=11)
ax.set(xlim=(-48, 48), ylim=(-2, 105), aspect="equal", title="Palm view\nred: ten lines, purple: four assists,\nstar: bottle target")
ax = fig.add_subplot(2, 4, (4, 8), projection="3d")
n = core.face_normals @ np.array([.35, -.45, .82])
ax.add_collection3d(Poly3DCollection(core.triangles, facecolors=plt.cm.bone(.35 + .5 * np.clip(n, 0, 1)), edgecolors="none"))
ax.set(xlim=(-40, 45), ylim=(0, 90), zlim=(-22, 12), title="PETG core from the back", box_aspect=(85, 90, 34))
ax.view_init(42, -62)
ax.set_axis_off()
fig.tight_layout()
fig.savefig(HERE / "preview.png", dpi=80)
