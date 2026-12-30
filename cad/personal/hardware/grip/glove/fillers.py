"""Four small soft pieces cut from the liner's white foam. They stop loose folds and cover the proud thumb hardware.

    python fillers.py [--cache DIR]      # a few seconds. Writes stl/, fillers.json and changes.json

wrap_index, wrap_thumb   2 mm sheet around one straight shaft, open over the clamp screw, clear of both joints
patch_nuts               2 mm sheet with two holes, a little thicker than the thumb nuts are proud
patch_heads              2 mm sheet with two holes around the thumb bolt heads
STLs sit on the assembled hand in the rest pose (mm). They are for checking and drawing, not for printing.
"""
import twocores  # noqa: F401  isort: skip
import json

import numpy as np
import trimesh as tm
from scipy.spatial import ConvexHull
from shapely.geometry import LineString, Point, Polygon, box

from geometry import HERE, KIN, LINKS, check_cache, cut, link, part, plain

FOAM = 0.10  # g/cm3, assumed, as in the liner
# digit: (from the hinge, to), mm along the bone, both ends clear of the joints
WRAPS = {"index": (16.0, 35.0), "thumb": (10.0, 22.5)}
WRAP_T, GAP = 2.0, 3.4
NUT_T, HEAD_T, HOLE_SLACK = 2.0, 2.0, 0.6


def ring(points, grow):
    h = ConvexHull(points)
    return Polygon(points[h.vertices]).buffer(grow, quad_segs=16).exterior


def ray(ring_, a):
    """Where a ray from the bone axis at angle a (0 = back, 90 = +X) leaves the ring."""
    d = np.array([np.sin(a), np.cos(a)])
    p = LineString([(0, 0), 60 * d]).intersection(ring_)
    return np.array([p.x, p.y])


def wrap(n):
    b = LINKS[n][0]
    y0, y1 = WRAPS[n]
    m = link(b)
    screw = part(f"{n}_link_clamp0").copy().apply_transform(KIN.neutral_inv[b]).vertices
    tip = screw[np.argmax(np.abs(screw[:, 0]))]
    z, side = screw[:, 2].mean(), np.sign(tip[0])
    # The hex key comes in sideways at the screw's own height. Leave out every ray that would close on it.
    probe = np.radians(np.arange(0, 360, 0.5))
    shut = np.zeros(len(probe), bool)
    for y in (y0, y1):
        for grow in (0.05, 0.05 + WRAP_T):
            q = np.array([ray(ring(cut(m, y), grow), t) for t in probe])
            shut |= (side * q[:, 0] > 0) & (np.abs(q[:, 1] - z) < GAP / 2)
    k = np.flatnonzero(shut)
    start, stop = probe[k.max()], probe[k.min()] + 2 * np.pi
    ys = np.linspace(y0, y1, 9)
    rows, flat = [], []
    for y in ys:
        s = cut(m, y)
        inner, outer = ring(s, 0.05), ring(s, 0.05 + WRAP_T)
        a = np.linspace(start, stop, 97)
        i, o = (np.array([ray(q, t) for t in a]) for q in (inner, outer))
        c = (i + o) / 2
        flat.append(np.linalg.norm(np.diff(c, axis=0), axis=1).sum())
        rows.append(np.r_[o, i[::-1]])
    k = len(rows[0])
    v = np.concatenate([np.c_[r[:, 0], np.full(k, y), r[:, 1]] for r, y in zip(rows, ys)])
    f = []
    for j in range(len(ys) - 1):
        for p in range(k):
            q = (p + 1) % k
            f += [[j * k + p, j * k + q, (j + 1) * k + q], [j * k + p, (j + 1) * k + q, (j + 1) * k + p]]
    h = k // 2  # end caps join the outer point p to its inner partner
    for base, flip in ((0, False), ((len(ys) - 1) * k, True)):
        for p in range(h - 1):
            a, b_, c, d = base + p, base + p + 1, base + k - 2 - p, base + k - 1 - p
            for t in ([a, c, b_], [a, d, c]):
                f.append(t[::-1] if flip else t)
    out = tm.Trimesh(v, f, process=True)
    if out.volume < 0:
        out.invert()
    out.apply_transform(KIN.neutral[b])
    drawn = [[-flat[0] / 2, 0], [flat[0] / 2, 0], [flat[-1] / 2, y1 - y0], [-flat[-1] / 2, y1 - y0]]
    return out, {"bone": b, "sheet_mm": WRAP_T, "outline": drawn, "holes": [], "from_hinge_mm": [y0, y1],
                 "note": f"Wrap round the {n} shaft {y0:.0f} mm past the knuckle hinge. Seam over the clamp screw, about {GAP} mm open."}


def face_under(mesh, center, direction):
    """Plane of the flat face just below a nut or head."""
    n, c, a = mesh.face_normals, mesh.triangles_center, mesh.area_faces
    k = (n @ direction > 0.95) & (np.linalg.norm(c - center, axis=1) < 9)
    level = c @ direction
    top = level[k].max()
    k &= level > top - 2.5
    normal = (n[k] * a[k, None]).sum(0)
    normal /= np.linalg.norm(normal)
    return normal, (c[k] @ normal).max()


def patch(names, sign, thickness, outline):
    """Flat piece on the thumb carrier, with a hole for each part in names."""
    Z = KIN.neutral_inv[13]
    carrier = part("thumb_carrier").copy().apply_transform(Z)
    ms = [part(n).copy().apply_transform(Z) for n in names]
    ends = [m.vertices[m.vertices[:, 2] * sign > (m.vertices[:, 2] * sign).max() - 1.2] for m in ms]
    center = np.concatenate(ends).mean(0)
    normal, level = face_under(carrier, center, np.array([0, 0, sign], float))
    x = np.array([1.0, 0, 0]) - normal[0] * normal
    x /= np.linalg.norm(x)
    y = np.cross(normal, x)
    if y[1] < 0:
        x, y = -x, -y
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2] = x, y, normal
    T[:3, 3] = center - (center @ normal - level) * normal
    inv = np.linalg.inv(T)
    x0, x1, y0, y1 = outline
    g = box(x0 + 2, y0 + 2, x1 - 2, y1 - 2).buffer(2)
    holes, proud = [], 0.0
    for m in ms:
        p = tm.transform_points(m.vertices, inv)
        p = p[p[:, 2] > 0.02]
        proud = max(proud, p[:, 2].max())
        c = (p[:, :2].min(0) + p[:, :2].max(0)) / 2
        holes.append((*c, np.linalg.norm(p[:, :2] - c, axis=1).max() + HOLE_SLACK / 2))
    for hx, hy, r in holes:
        g = g.difference(Point(hx, hy).buffer(r))
    out = tm.creation.extrude_polygon(g, thickness - 0.05).apply_translation([0, 0, 0.05])
    out.apply_transform(KIN.neutral[13] @ T)
    drawn = np.array(box(x0 + 2, y0 + 2, x1 - 2, y1 - 2).buffer(2).exterior.coords)[:-1]
    return out, {"bone": 13, "sheet_mm": thickness, "outline": drawn, "holes": holes, "proud_mm": proud}


def build():
    out = {"wrap_index": wrap("index"), "wrap_thumb": wrap("thumb")}
    out["patch_nuts"] = patch(("thumb_nut0", "thumb_nut1"), 1, NUT_T, (-8.0, 8.0, -4.2, 4.0))
    out["patch_nuts"][1]["note"] = "Back of the thumb base. A nut sits in each hole. Clear of the thumb knuckle."
    out["patch_heads"] = patch(("thumb_bolt0", "thumb_bolt1"), -1, HEAD_T, (-7.6, 7.6, -3.9, 3.9))
    out["patch_heads"][1]["note"] = "Palm side of the thumb base. A bolt head sits in each hole."
    return out


def main():
    check_cache()
    (HERE / "stl").mkdir(exist_ok=True)
    info, changes = {}, {}
    for n, (m, row) in build().items():
        if not m.is_watertight or not m.is_volume:
            raise SystemExit(f"{n} is not a closed solid")
        m.export(HERE / "stl" / f"{n}.stl")
        info[n] = {**row, "grams": m.volume / 1000 * FOAM}
        changes[n] = {"bone": row["bone"], "op": "add", "stl": f"stl/{n}.stl", "soft": True}
        print(n, "cm3", round(m.volume / 1000, 2), "proud", round(row.get("proud_mm", 0), 2), m.bounds.round(1).tolist())
    (HERE / "fillers.json").write_text(json.dumps(plain(info), indent=1) + "\n")
    (HERE / "changes.json").write_text(json.dumps(changes, indent=1) + "\n")


if __name__ == "__main__":
    main()
