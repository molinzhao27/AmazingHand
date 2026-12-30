"""Layer stress of the palm corner and the carrier under the seat loads. Linear screen in MPa.

Uses the solver of hardware/stiffness with its assumed PETG: 1.8 GPa in plane, 0.8 of that across
layers, 1.7 mm walls, 25 % core. Loads are the contact forces of loads.py, put on the nearest nodes.
The palm is cut at x = -10 and y = 32, so the long rails do not help here.

    python -m hardware.grip.thumb.strength palm|carrier|present
"""

import os
import sys

for v in ("OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "OMP_NUM_THREADS"):
    os.environ.setdefault(v, "1")

import json  # noqa: E402

import numpy as np  # noqa: E402
import trimesh as tm  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

from check_assembly import solid  # noqa: E402
from hardware.thumb import module as M  # noqa: E402
from mechanism import dimensions  # noqa: E402
from rig import HERE, transform, rx  # noqa: E402

from . import loads as L  # noqa: E402
from .scene import hand, mesh, shape  # noqa: E402

sys.path.insert(0, str(HERE / "hardware/stiffness"))
import fe  # noqa: E402

E, ACROSS, WALL, CORE, CUBE = 1800.0, 0.8, 2.5, 0.25, 2
NEAR = 1.4  # mm around loaded and held nodes left out of the quoted peak


def chosen():
    """The two normal cases and the two hardest ones at 0.85 N m."""
    keep = ("0.85 Nm, bottle on proximal link", "0.85 Nm, bottle on proximal link, no flexor pull",
            f"0.85 Nm, friction {L.MU} up", "0.85 Nm plus")
    return [c for c in L.cases() if c[0] in keep[:3] or c[0].startswith(keep[3])]


def line_forces(flexor, side):
    """Force of each line on every guide point it bends over, joint frame. Fixed ones first."""
    h, data, poses = hand()
    back = np.linalg.inv(M.frames()[0])
    fixed, moving = [], []
    for k, pull in (("flex", flexor), ("side", side)):
        p = tm.transform_points(L.routes(h, data, poses["body"])[f"thumb_{k}"], back)
        for i in range(2, 4):
            fixed.append((p[i], pull * sum((p[j] - p[i]) / np.linalg.norm(p[j] - p[i]) for j in (i - 1, i + 1))))
        if k == "flex":
            for i in (4, 5):
                moving.append((p[i], pull * sum((p[j] - p[i]) / np.linalg.norm(p[j] - p[i]) for j in (i - 1, i + 1))))
        else:
            moving.append((p[4], pull * (p[3] - p[4]) / np.linalg.norm(p[3] - p[4])))
    return fixed, moving


def contact_forces(case):
    """Points and forces on the palm and on the carrier, joint frame at 36 deg."""
    name, load, _, flexor = case
    _, f, s = L.solve(load)
    fixed, moving = line_forces(flexor, L.SIDE_LINE if "opposition" in name else 0.0)
    for k, push in f.items():
        p, n = s[k][:2]
        on = push > 1e-6
        force = push[on, None] * n[on]
        if not on.any():
            continue
        moving += list(zip(p[on], force))
        if k != "bore":
            shift = np.array([M.SIDE_GAP, 0, 0]) * (1 if k == "ear_inboard" else -1) if k.startswith("ear") else 0
            fixed += list(zip(p[on] + shift, -force))
            continue
        # Dowel as a stiff beam on two ears, spread over the loaded side of each hole
        q, m = -force.sum(0), -np.cross(p[on], force).sum(0)
        half = (M.HALF + M.TONGUE + M.SIDE_GAP) / 2
        for e in (1, -1):
            r = q / 2 + e * np.array([0, m[2], -m[1]]) / (2 * half)
            d = r / np.linalg.norm(r)
            a = np.radians(np.arange(-60, 61, 10))
            w = np.cos(a) / np.cos(a).sum()
            for x in np.linspace(M.TONGUE + M.SIDE_GAP + 0.3, M.HALF - 0.3, 5):
                for ai, wi in zip(a, w):
                    v = np.array([0, d[1] * np.cos(ai) - d[2] * np.sin(ai), d[1] * np.sin(ai) + d[2] * np.cos(ai)])
                    fixed.append((np.array([e * x, 0, 0]) + M.PIN_D / 2 * v, r * wi / 5))
    return fixed, moving


def present_forces(moment=850.0):
    """Opening moment alone on the present fork: old stop faces and dowel."""
    from .seat import on_face

    pts = [on_face(e * x, r, -0.2) for e in (1, -1) for x in np.linspace(2.9, 5.1, 6) for r in np.linspace(6.8, 9.4, 6)]
    n, arm = on_face(0, 0, 1.0), 8.1
    push = moment / arm
    out = [(p, -push / len(pts) * n) for p in pts]
    pin = [np.array([e * x, 0, 0]) + 1.5 * n for e in (1, -1) for x in np.linspace(3, 5.1, 5)]
    return out + [(p, push / len(pin) * n) for p in pin]


def job(kind):
    joint, _, d = M.frames()
    if kind == "carrier":
        # Print frame of the carrier: socket mouth on the bed, layers across y
        to = np.linalg.inv(d.frame @ transform(rx(180)))
        part = shape("thumb_carrier").apply_transform(to)
        base = part.bounds[0, 1]
        part.apply_translation([0, -base, 0])
        place = transform(t=(0, -base, 0)) @ to @ np.linalg.inv(M.swing(M.Q_MAX)) @ joint
        held = lambda p: p[:, 1] < 4.0
        height = 4.0
    else:
        whole = solid(shape("palm_10_with_seat") if kind == "palm" else mesh("palm_10"))
        cut = whole.trim_by_plane((-1, 0, 0), 10.0).trim_by_plane((0, -1, 0), -32.0).to_mesh()
        part = tm.Trimesh(np.asarray(cut.vert_properties)[:, :3], cut.tri_verts)
        place, height = joint, 0.0
        held = lambda p: p[:, 1] < 1e-6
    if kind == "present":
        table = {"0.85 Nm about the dowel only": present_forces()}
    else:
        table = {c[0]: contact_forces(c)[0 if kind == "palm" else 1] for c in chosen()}
    if kind == "palm":
        table["0.85 Nm about the dowel only"] = pure_opening()
    grid, lo = fe.fine_grid(part)
    model = fe.Model(fe.coarsen(fe.scale_field(grid, WALL, CORE), CUBE), lo, CUBE * fe.FINE, fe.elasticity(E, ACROSS), held)
    tree = cKDTree(model.nodes)
    F = np.zeros((3 * len(model.nodes), len(table)))
    peak_ok = np.ones((len(model.centers), len(table)), bool)
    for c, items in enumerate(table.values()):
        p = tm.transform_points([i[0] for i in items], place)
        f = np.array([i[1] for i in items]) @ place[:3, :3].T
        far, ids = tree.query(p, k=4)
        if np.median(far[:, 0]) > 1.0:
            raise ValueError((kind, "loads miss the part", far.max()))
        for j in range(4):
            for a in range(3):
                np.add.at(F[:, c], 3 * ids[:, j] + a, f[:, a] / 4)
        big = np.linalg.norm(f, axis=1) > 0.02
        peak_ok[:, c] = (cKDTree(p[big]).query(model.centers)[0] > NEAR) & (model.centers[:, 1] > height + NEAR)
    u = model.solve(F)
    s = model.stress(u)
    out = {"cells": len(model.cells), "residual": float(model.residual)}
    for c, name in enumerate(table):
        t = s[:, :, c]
        ok = peak_ok[:, c]
        full = np.zeros((len(t), 3, 3))
        for k, (a, b) in enumerate(((0, 0), (1, 1), (2, 2), (1, 2), (0, 2), (0, 1))):
            full[:, a, b] = full[:, b, a] = t[:, k]
        top = np.linalg.eigvalsh(full)[:, 2]
        shear = np.hypot(t[:, 3], t[:, 5])
        i = np.flatnonzero(ok)[np.argmax(t[ok, 1])]
        # Position in the part's own joint frame. The carrier's turns with it
        back = np.linalg.inv(place)
        if kind == "carrier":
            back = np.linalg.inv(np.linalg.inv(joint) @ M.swing(M.Q_MAX) @ joint) @ back
        out[name] = {"across_layers_MPa": round(float(t[ok, 1].max()), 2), "across_layers_near_loads_MPa": round(float(t[:, 1].max()), 2),
                     "layer_shear_MPa": round(float(shear[ok].max()), 2), "largest_tension_MPa": round(float(top[ok].max()), 2),
                     "peak_at_mm": tm.transform_points(model.centers[i : i + 1], back)[0].round(1).tolist(),
                     "largest_movement_mm": round(float(np.linalg.norm(u[:, c].reshape(-1, 3), axis=1).max()), 3)}
    return out


def pure_opening(moment=850.0):
    """Opening moment alone, for comparison with the present fork."""
    s = L.surfaces()
    p = np.vstack([s[k][0] for k in L.FLANKS])
    n = np.vstack([s[k][1] for k in L.FLANKS])
    arm = -np.cross(p, n)[:, 0]
    size = moment / arm.sum()
    # Dowel answers the sum of the flank push
    q = size * n.sum(0)
    q[0] = 0
    pin = [np.array([e * x, 0, 0]) + 1.5 * q / np.linalg.norm(q) for e in (1, -1) for x in np.linspace(3, 5.1, 5)]
    return list(zip(p, -size * n)) + [(a, q / len(pin)) for a in pin]


if __name__ == "__main__":
    print(json.dumps(job(sys.argv[1]), indent=1))
