"""Fit the palm contour and the pad outline to the cached hand. Writes fit.json, which build.py turns into CAD.

    HAND_CACHE=/path/to/cad/personal/out python fit.py      # about 45 s on two cores
"""
import json
from concurrent.futures import ThreadPoolExecutor

import contourpy
import numpy as np
import trimesh as tm
from scipy.interpolate import RectBivariateSpline
from scipy.ndimage import distance_transform_edt, gaussian_filter
from scipy.spatial import cKDTree
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

from scene import B_SKINS, HERE, P, bodies, motion, sd, skin_for, sweep

STEP = 1.0
XS, YS = np.arange(-44, 47, STEP), np.arange(0, 95, STEP)


def underside(m):
    """Palm-side height of a skin over the XY grid, nan outside it."""
    X, Y = np.meshgrid(XS, YS, indexing="ij")
    o = np.c_[X.ravel() + 1e-4, Y.ravel() + 1e-4, np.full(X.size, -80.0)]
    near = m.vertices[m.faces]
    keep = (near[:, :, 2].max(1) < 3) & (near[:, :, 2].min(1) > -27) & (near[:, :, 1].min(1) < 100)
    q = tm.Trimesh(m.vertices, m.faces[keep], process=False)
    hit, ray, _ = q.ray.intersects_location(o, np.tile([0, 0, 1.0], (len(o), 1)), multiple_hits=True)
    z = np.full(X.size, np.inf)
    np.minimum.at(z, ray, hit[:, 2])
    z[np.isinf(z)] = np.nan
    return z.reshape(X.shape)


def contour(field):
    pts, offs = contourpy.contour_generator(XS, YS, field.T, fill_type="OuterOffset").filled(0, np.inf)
    return unary_union([Polygon(p[o[0]:o[1]], [p[a:b] for a, b in zip(o[1:-1], o[2:])]).buffer(0)
                        for p, o in zip(pts, offs)])


def main():
    with ThreadPoolExecutor(2) as e:
        skins = dict(zip(B_SKINS, e.map(lambda n: underside(skin_for(n)), B_SKINS)))
    known = ~np.any([np.isnan(z) for z in skins.values()], axis=0)
    # Innermost of the working shapes, so a thin glove lies on the pad and never bridges proud of the fitted hand.
    z = np.max([np.nan_to_num(q, nan=-99) for q in skins.values()], axis=0) + P["glove_mm"]
    idx = distance_transform_edt(~known, return_distances=False, return_indices=True)
    z = gaussian_filter(np.where(known, z, z[tuple(idx)]), 2.0, mode="nearest")
    spline = RectBivariateSpline(XS, YS, z, s=len(XS) * len(YS) * 0.03 ** 2)
    gx, gy = np.arange(-44, 45, 4.0), np.arange(0, 93, 4.0)
    grid = spline(gx, gy)
    surf = RectBivariateSpline(gx, gy, grid)
    zo = surf(XS, YS)
    slope = np.hypot(surf(XS, YS, dx=1), surf(XS, YS, dy=1))

    parts = bodies()
    move, line = (cKDTree(c) for c in sweep(parts, motion(8)))
    X, Y = np.meshgrid(XS, YS, indexing="ij")
    face, core = P["face_mm"], P["face_mm"] + P["core_mm"]
    room = P["room"]
    f = np.full(X.shape, 9.0)
    top = np.full(X.shape, core)        # build.py thins the core under the low assist lines
    for r in P["assist_relief"].values():
        cell = (X > r["x"][0]) & (X < r["x"][1]) & (Y > r["y"][0]) & (Y < r["y"][1])
        top[cell] = np.minimum(top[cell], face + r["keep_mm"])
    for h in sorted({*np.linspace(0, core, 7), face}):
        q = np.c_[X.ravel(), Y.ravel(), (zo + np.minimum(h, top)).ravel()]
        for tree, r in ((move, room["moving"]), (line, room["line"])):
            d = tree.query(q, distance_upper_bound=9, workers=2)[0].reshape(X.shape) - r
            f = np.minimum(f, d)
        # the core is relieved over the heel, only the face must stay clear of the frame
        if h <= face:
            f = np.minimum(f, sd(q, parts["palm_10"][1]).reshape(X.shape) - room["fixed"])
    f = np.minimum(np.minimum(f, (0.55 - slope) * 4), np.where(known, 9, -1))
    free = contour(np.clip(f, -3, 3)).intersection(box(-60, P["rear_y"], 60, P["front_y"]))
    for b in P["leave_free_xy"].values():
        free = free.difference(box(*b))
    # close small notches, stay inside the free region, then round corners so scissors can follow
    g = free.buffer(4).buffer(-4).intersection(free).buffer(-4).buffer(3.9)
    g = max(getattr(g, "geoms", [g]), key=lambda q: q.area)
    g = Polygon(g.exterior).simplify(0.12).intersection(box(-60, P["rear_y"], 60, P["front_y"]))
    lid = sd(np.c_[X.ravel(), Y.ravel(), (zo + top).ravel()], parts["palm_10"][1]).reshape(X.shape) - room["fixed"]
    under = contour(np.where(YS > 13, np.clip(lid, -3, 3), 3))      # the heel gets its own relief in build.py
    c = g.buffer(-P["core_inset_mm"]).intersection(under).buffer(-3).buffer(3)
    c = max(getattr(c, "geoms", [c]), key=lambda q: q.area).simplify(0.08)
    # one straight wrist edge, the foot it prints on
    c = c.intersection(box(-60, P["rear_y"] + P["core_inset_mm"] + 0.4, 60, 100))
    err = np.abs(zo - z)[f > 0]
    out = {"units": "assembled rest mm", "grid_x": gx.tolist(), "grid_y": gy.tolist(), "outer_z": grid.round(4).tolist(),
           "surface_error_mm": {"rms": round(float(np.sqrt((err ** 2).mean())), 3), "max": round(float(err.max()), 3)},
           "face_xy": np.array(g.exterior.coords)[:-1].round(3).tolist(),
           "core_xy": np.array(c.exterior.coords)[:-1].round(3).tolist()}
    (HERE / "fit.json").write_text(json.dumps(out) + "\n")
    print({"face_cm2": g.area / 100, "core_cm2": c.area / 100, "bounds": np.round(g.bounds, 1).tolist(),
           **out["surface_error_mm"]})


if __name__ == "__main__":
    main()
