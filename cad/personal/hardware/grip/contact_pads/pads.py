"""Shape the pads and write pads.json, changes.json and stl/. About 10 s.

    /Users/molin/AmazingHand/.venv/bin/python pads.py && python templates.py && python check.py

A pad is a flat foam cut-out taped to one face of one link. Its underside follows the face (and the edge bevel,
which soft foam drapes over). Its top is one gently crowned surface, as high as the approved outline allows.
"""
import json
from concurrent.futures import ProcessPoolExecutor

import manifold3d as m3
import numpy as np
import trimesh as tm
from scipy.interpolate import RegularGridInterpolator
from scipy.ndimage import maximum_filter
from scipy.optimize import linprog
from shapely import contains_xy, distance, points
from shapely.geometry import Point, Polygon, box

from geometry import CONTACT, FILM, HERE, KIN, POSES, TAPE, bottle_height, first_hit, plain, rigid, skin, to_pad

STEP = 0.5
SLACK = 0.15      # between pad and film, so the glove slides on and wrinkles have somewhere to go
EDGE = 0.9        # radius of the rubbed-down top edge
SHAPED_IN = ("rest", "straight", "spread", "curl", "clear", "bottle")   # the closed poses are judged on hard clearance
# bone: across (u), along from the hinge (v), knot-pocket window (half width, end) or None
PLAN = {
    1: ((-3.9, 5.2), (24.0, 36.0), None), 2: ((-3.9, 5.2), (9.0, 19.6), None), 3: ((-4.8, 4.8), (6.2, 17.0), (2.5, 11.1)),
    4: ((-4.4, 5.2), (25.5, 37.0), None), 5: ((-4.2, 5.4), (10.5, 21.6), None), 6: ((-5.1, 5.1), (6.2, 17.5), (2.5, 11.1)),
    7: ((-4.2, 4.8), (29.5, 38.6), None), 8: ((-3.9, 5.2), (9.0, 19.8), None), 9: ((-4.8, 4.8), (6.2, 16.6), (2.5, 11.1)),
    10: ((-3.2, 3.6), (20.0, 29.8), None), 11: ((-3.4, 3.9), (6.8, 14.4), None), 12: ((-4.2, 4.2), (6.2, 15.0), (2.3, 11.1)),
    14: ((-2.6, 4.4), (26.6, 35.4), None), 15: ((-2.6, 4.4), (8.0, 19.0), None)}
SHEETS = (1.0, 2.0, 3.0, 5.0)  # one 1, 2 or 3 mm sheet, or 3 + 2 mm glued


def outline(b):
    (u0, u1), (v0, v1), window = PLAN[b]
    g = box(u0, v0, u1, v1).buffer(-1.8).buffer(1.8, quad_segs=8)
    if b == 14:  # stay on the round cheek of the fork, so the tip link never swings under the pad
        y = KIN.specs["thumb"].lengths[0]
        g = g.intersection(box(-9, 0, 9, y).union(Point(0, y).buffer(4.9, quad_segs=24)))
    if window:
        g = g.difference(box(-window[0], v0 - 1, window[0], window[1])).buffer(-0.5).buffer(0.5).buffer(0.5).buffer(-0.5)
    return g if isinstance(g, Polygon) else max(g.geoms, key=lambda q: q.area)


def nodes(b):
    (u0, u1), (v0, v1), _ = PLAN[b]
    return np.arange(u0 - STEP, u1 + 1.01 * STEP, STEP / 2), np.arange(v0 - STEP, v1 + 1.01 * STEP, STEP)


def rooms(pose):
    v, tri = skin(pose)
    w = KIN.world(POSES[pose])
    return pose, {b: first_hit(to_pad(v, b, w), tri, np.stack(np.meshgrid(*nodes(b), indexing="ij"), -1).reshape(-1, 2), 2.0)
                  for b in PLAN}


def fill(z, shape):
    """Extend the face past its last ray hit so the underside stays smooth at the outline."""
    z = z.reshape(shape).copy()
    for j in range(shape[1]):
        ok = np.isfinite(z[:, j])
        if ok.any():
            z[:, j] = np.interp(np.arange(shape[0]), np.flatnonzero(ok), z[ok, j])
    return z


def basis(p, mid):
    u, v = (p - mid).T / 5
    return np.c_[np.ones(len(u)), u, v, -u * u, -v * v]


def design(b, parts, room):
    us, vs = nodes(b)
    grid = np.stack(np.meshgrid(us, vs, indexing="ij"), -1).reshape(-1, 2)
    g = outline(b)
    link = parts[CONTACT[b][0]][1]
    top = fill(first_hit(to_pad(link.vertices, b, KIN.neutral), link.faces, grid, 0.0, low=False), (len(us), len(vs)))
    # Bridge the knot pocket with the level of its rims; the window is cut out of the pad anyway.
    if PLAN[b][2]:
        half = PLAN[b][2][0]
        k = np.abs(us) < half
        rim = top[~k & (np.abs(us) < half + 0.6)].max(0)
        top[k] = np.maximum(top[k], rim)
    # Take the highest neighbour, so the straight facets of the underside cannot cut across a bevel.
    base = maximum_filter(top, size=3, mode="nearest") + TAPE
    inside = contains_xy(g.buffer(0.05), *grid.T)
    lim = np.nanmin([room[p][b] for p in SHAPED_IN], 0) - FILM - SLACK
    h, _ = bottle_height(b, grid)
    gap = h - room["bottle"][b]
    use = inside & np.isfinite(lim)
    mid = np.array(g.envelope.centroid.coords[0])
    a = basis(grid, mid)
    weight = np.exp(-np.clip(np.nan_to_num(gap[use], nan=9), 0, 9) / 0.6) + 0.03
    fit = linprog(-(weight @ a[use]), A_ub=a[use], b_ub=lim[use], bounds=[(0, 14), (-3, 3), (-2, 2), (0, 3), (0, 2.5)])
    if not fit.success:
        raise SystemExit(f"bone {b}: {fit.message}")
    crown = (a @ fit.x).reshape(base.shape)
    d = distance(g.exterior, points(grid)).reshape(base.shape)
    drop = EDGE - np.sqrt(np.maximum(EDGE**2 - np.clip(EDGE - d, 0, EDGE) ** 2, 0))
    lid = np.maximum(crown - np.where(inside.reshape(base.shape), drop, EDGE), base + 0.3)
    return {"g": g, "us": us, "vs": vs, "base": base, "lid": lid, "crown": fit.x, "mid": mid, "inside": inside.reshape(base.shape)}


def solid(p):
    """Height field between underside and top, trimmed by the outline. Closed by construction."""
    us, vs = p["us"], p["vs"]
    n, k = len(us), len(vs)
    uv = np.stack(np.meshgrid(us, vs, indexing="ij"), -1).reshape(-1, 2)
    v = np.r_[np.c_[uv, p["base"].ravel()], np.c_[uv, p["lid"].ravel()]]
    q = np.arange(n * k).reshape(n, k)
    a, b, c, d = q[:-1, :-1].ravel(), q[1:, :-1].ravel(), q[1:, 1:].ravel(), q[:-1, 1:].ravel()
    up = np.r_[np.c_[a, b, c], np.c_[a, c, d]]
    rim = np.r_[q[:, 0], q[-1, 1:], q[-2::-1, -1], q[0, -2:0:-1]]
    nxt = np.roll(rim, -1)
    m = n * k
    f = np.r_[up[:, ::-1], up + m, np.c_[rim, nxt, nxt + m], np.c_[rim, nxt + m, rim + m]]
    man = lambda x: m3.Manifold(m3.Mesh(np.asarray(x.vertices, np.float32), np.asarray(x.faces, np.uint32)))
    prism = tm.creation.extrude_polygon(p["g"], 40).apply_translation([0, 0, -10])
    out = (man(tm.Trimesh(v, f, process=False)) ^ man(prism)).to_mesh()
    return tm.Trimesh(out.vert_properties[:, :3], out.tri_verts)


def flat(p, uv):
    """Across-distance on the flat sheet: the length along the underside from u = 0."""
    j = int(np.argmin(abs(p["vs"] - p["mid"][1])))
    s = np.r_[0, np.cumsum(np.hypot(np.diff(p["us"]), np.diff(p["base"][:, j])))]
    return np.c_[np.interp(uv[:, 0], p["us"], s - np.interp(0, p["us"], s)), uv[:, 1]]


def main():
    from geometry import from_pad
    parts = rigid()
    with ProcessPoolExecutor(6) as pool:
        room = dict(pool.map(rooms, SHAPED_IN))
    pads, changes = {}, {}
    (HERE / "stl").mkdir(exist_ok=True)
    for b in PLAN:
        name = "pad_" + CONTACT[b][0]
        p = design(b, parts, room)
        mesh = solid(p)
        mesh.vertices = from_pad(mesh.vertices, b, KIN.neutral)
        mesh.export(HERE / "stl" / f"{name}.stl")
        thick = p["lid"] - p["base"]
        rgi = RegularGridInterpolator((p["us"], p["vs"]), thick, bounds_error=False, fill_value=None)
        crownless = RegularGridInterpolator((p["us"], p["vs"]), (basis(np.stack(np.meshgrid(p["us"], p["vs"], indexing="ij"), -1).reshape(-1, 2),
                                            p["mid"]) @ p["crown"]).reshape(thick.shape) - p["base"], bounds_error=False, fill_value=None)
        (u0, u1), (v0, v1), window = PLAN[b]
        # gauge stations stay on foam: past the window for the U pads
        va = (window[1] + v1) / 2 if window else (v0 + v1) / 2
        ua = (window[0] + u1) / 2 if window else (u0 + u1) / 2
        uu, vv = np.linspace(u0, u1, 25), np.linspace(v0, v1, 25)
        peak = float(thick[p["inside"]].max())
        ring = np.array(p["g"].exterior.segmentize(0.5).coords)
        pads[name] = {
            "bone": b, "from_hinge_mm": [v0, v1], "across_mm": [u0, u1], "window": window,
            "stock_mm": next(s for s in SHEETS if s >= peak - 0.25), "thickest_mm": peak,
            "outline_uv": ring, "outline_flat": flat(p, ring),
            "crown": {"mid_uv": p["mid"], "coefficients_1_u_v_-uu_-vv_per_5mm": p["crown"]},
            "across_gauge": {"at_v": va, "s": flat(p, np.c_[uu, np.full(25, va)])[:, 0], "t": rgi(np.c_[uu, np.full(25, va)]),
                             "crown_t": crownless(np.c_[uu, np.full(25, va)])},
            "along_gauge": {"at_u": ua, "s": vv, "t": rgi(np.c_[np.full(25, ua), vv]), "crown_t": crownless(np.c_[np.full(25, ua), vv])},
            "volume_mm3": mesh.volume, "area_mm2": p["g"].area}
        changes[name] = {"op": "add", "bone": b, "stl": f"stl/{name}.stl", "soft": True}
        print(f"{name:20} thick {thick[p['inside']].min():.2f}..{peak:.2f}  stock {pads[name]['stock_mm']}  "
              f"area {p['g'].area:.0f}  watertight {mesh.is_watertight}  bodies {mesh.body_count}  crown {np.round(p['crown'], 2)}")
    (HERE / "pads.json").write_text(json.dumps(plain({"units": "mm", "film": FILM, "tape": TAPE, "slack": SLACK, "pads": pads})) + "\n")
    (HERE / "changes.json").write_text(json.dumps(changes, indent=2) + "\n")


if __name__ == "__main__":
    main()
