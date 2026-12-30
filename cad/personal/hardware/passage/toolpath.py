"""Turn sliced extrusions back into plastic and find the thickest round line that fits through a passage. Millimetres.

No printer, no files: check.py feeds this G-code text from a temporary slice.
"""

import re

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
from shapely import LineString, contains_xy, maximum_inscribed_circle
from shapely.ops import unary_union

CELL = 0.04  # 4 cells per 0.16 layer, 5 in the 0.2 first layer
TEMPORARY = ("Brim", "Skirt", "Custom")  # brim is peeled off
WORD = re.compile(r"([XYZE])(-?\d*\.?\d+)")


def beads(txt):
    """[(kind, width, bottom, top, points)] for every continuous extrusion. Widths are the slicer's own ;WIDTH: values."""
    if not re.search(r"^M83", txt, re.M) or re.search(r"^G[23] ", txt, re.M):
        raise RuntimeError("expected relative extrusion without arcs")
    kind, width, height, top, x, y, z = "Custom", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    out, run, volume = [], None, []
    for line in txt.splitlines():
        if line.startswith(";"):
            if line.startswith(";TYPE:"):
                kind, run = line[6:], None
            elif line.startswith(";WIDTH:"):
                width, run = float(line[7:]), None
            elif line.startswith(";HEIGHT:"):
                height, run = float(line[8:]), None
            elif line.startswith(";Z:"):
                top, run = float(line[3:]), None
        elif line[:3] in ("G0 ", "G1 "):
            w = {k: float(v) for k, v in WORD.findall(line.split(";")[0])}
            old, x, y, z = (x, y), w.get("X", x), w.get("Y", y), w.get("Z", z)
            if w.get("E", 0) > 0 and ("X" in w or "Y" in w):
                if kind in TEMPORARY:
                    continue
                if abs(z - top) > 1e-3:
                    raise RuntimeError(f"extrusion at {z}, layer says {top}")
                if run is None:
                    run = [old]
                    out.append((kind, width, round(top - height, 4), top, run))
                run.append((x, y))
                d = np.hypot(x - old[0], y - old[1])
                if d > 1 and "Bridge" not in kind:
                    round_ended = height * (width - height * (1 - np.pi / 4))
                    volume.append(w["E"] * np.pi * 1.75**2 / 4 / d / round_ended)
            elif "X" in w or "Y" in w:
                run = None
    return out, np.array(volume)


def polylines(points, step=0.05):
    p = np.asarray(points, float)
    keep = np.r_[True, np.linalg.norm(np.diff(p, axis=0), axis=1) > 1e-6]
    p = p[keep]
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    at = np.linspace(0, s[-1], max(2, int(np.ceil(s[-1] / step)) + 1))
    return np.column_stack([np.interp(at, s, p[:, i]) for i in range(3)]), at


class Space:
    """Voxels round one passage, in print coordinates."""

    def __init__(self, path, radius, cell=CELL, pad=0.48):
        self.path, self.s = polylines(path)
        self.radius, self.cell = radius, cell
        lo, hi = self.path.min(0) - radius - pad, self.path.max(0) + radius + pad
        lo[2] = np.floor(lo[2] / cell) * cell  # cell faces on layer faces
        self.axes = [np.arange(a + cell / 2, b, cell) for a, b in zip(lo, hi)]
        self.shape = tuple(map(len, self.axes))
        self.box = lo, hi
        xy = np.meshgrid(*self.axes[:2], indexing="ij")
        self.xy = np.column_stack([a.ravel() for a in xy])
        # the middle of the line may go anywhere in the drawn bore, never outside it
        self.nearest = np.full(self.shape, -1, np.int32)
        tree = cKDTree(self.path)
        for k, h in enumerate(self.axes[2]):
            if not (self.path[:, 2].min() - radius <= h <= self.path[:, 2].max() + radius):
                continue
            d, i = tree.query(np.c_[self.xy, np.full(len(self.xy), h)], distance_upper_bound=radius)
            self.nearest[:, :, k] = np.where(np.isfinite(d), i, -1).reshape(self.shape[:2])

    def fill(self, slabs):
        """slabs: [(bottom, top, shapely area)] -> solid voxels."""
        solid = np.zeros(self.shape, bool)
        for a, b, area in slabs:
            k = (self.axes[2] > a) & (self.axes[2] < b)
            if k.any() and not area.is_empty:
                solid[:, :, k] |= contains_xy(area, *self.xy.T).reshape(self.shape[:2])[:, :, None]
        return solid

    def worse(self, solid, side, sag):
        """Every wall `side` thicker, every ceiling hanging `sag` lower."""
        n = int(round(side / self.cell))
        r = np.arange(-n, n + 1)
        disc = (r[:, None] ** 2 + r[None] ** 2 <= n * n)[:, :, None]
        solid = ndimage.binary_dilation(solid, disc)
        low = solid.copy()
        for _ in range(int(round(sag / self.cell))):
            low[:, :, :-1] |= low[:, :, 1:]
        return low

    def passes(self, solid):
        """(widest line that can be pushed end to end, how far along the drawn path its tightest place is).

        A ball follows every way through the drawn bore, so the line may lie off centre. 0 means blocked.
        """
        room = ndimage.distance_transform_edt(~np.pad(solid, 1, mode="edge"))[1:-1, 1:-1, 1:-1] * self.cell - self.cell / 2
        used = np.nonzero(self.nearest >= 0)
        crop = tuple(slice(i.min(), i.max() + 1) for i in used)
        nearest = self.nearest[crop]
        room = np.where(nearest >= 0, room[crop], 0)
        end = max(3, int(0.25 / (self.s[1] - self.s[0])))
        first = (nearest >= 0) & (nearest < end)
        last = nearest >= len(self.s) - end
        lo, hi = 0.0, min(room[first].max(), room[last].max())
        joined = np.ones((3, 3, 3), bool)
        if hi <= 0:
            return 0.0, 0.0
        for _ in range(9):
            mid = (lo + hi) / 2
            label, _n = ndimage.label(room > mid, joined)
            both = np.intersect1d(label[first], label[last])
            lo, hi = (mid, hi) if (both > 0).any() else (lo, mid)
        best = np.zeros(len(self.s))
        ok = nearest >= 0
        np.maximum.at(best, nearest[ok], room[ok])
        return 2 * lo, float(self.s[np.argmin(best)])


class Plate:
    """All beads of one plate, by layer."""

    def __init__(self, runs):
        self.layers = {}
        for run in runs:
            p = np.array(run[4])
            self.layers.setdefault((run[2], run[3]), []).append((p.min(0) - 0.5, p.max(0) + 0.5, run))

    def near(self, box, reach=3.0):
        """The layers and beads round a passage, small enough to hand to a worker. `reach` covers what lost() looks at."""
        lo, hi = box
        return [(a, b, [r for p, q, r in rows if (q > lo[:2] - reach).all() and (p < hi[:2] + reach).all()])
                for (a, b), rows in sorted(self.layers.items()) if b > lo[2] - 0.2 and a < hi[2] + 0.2]


def plastic(near):
    return [(a, b, unary_union([LineString(r[4]).buffer(r[1] / 2) for r in rows])) for a, b, rows in near]


def over_air(near, slabs, space, held):
    """Longest bead piece over the passage with less than `held` of its width on the layer below.

    (length, kind, z, share of that piece resting on plastic)
    """
    under = {round(b, 3): area for _, b, area in slabs}
    zone = LineString(space.path[:, :2]).buffer(space.radius)
    worst, top = (0.0, "", 0.0, 1.0), space.path[:, 2].max() + space.radius + 0.17
    for a, b, rows in near:
        below = under.get(round(a, 3))
        if below is None or b > top:
            continue
        for kind, width, _, _, p in rows:
            line = LineString(p).intersection(zone)
            free = line.difference(below.buffer(width * (0.5 - held)))
            for g in getattr(free, "geoms", [free]):
                if g.length > worst[0]:
                    strip = g.buffer(width / 2, cap_style="flat")
                    worst = (float(g.length), kind, b, float(strip.intersection(below).area / strip.area))
    return worst


def lost(slabs, drawn, space, reach=2.0, skin=0.9):
    """Biggest patch near the passage that the drawing has and no bead covers: (thickness, area, z).

    Only within `skin` of the drawn surface. Deeper gaps belong to the 40% infill.
    """
    zone = LineString(space.path[:, :2]).buffer(space.radius + reach)
    worst = (0.0, 0.0, 0.0)
    for (a, b, area), (_, _, want) in zip(slabs, drawn, strict=True):
        if want.is_empty:
            continue
        gone = want.difference(area.buffer(0.01)).difference(want.buffer(-skin)).intersection(zone)
        for g in getattr(gone, "geoms", [gone]):
            if g.geom_type != "Polygon" or g.area < 0.02:
                continue
            thick = 2 * maximum_inscribed_circle(g, tolerance=0.02).length
            worst = max(worst, (float(thick), float(g.area), b))
    return worst


def floor(slabs, x, z, ys):
    """Thinnest unbroken plastic under a flat bore along print y. Solid layers are counted down from the bore.

    Seams up to 0.12 mm between two beads count as closed.
    """
    thin, slabs = np.inf, [(a, b, area.buffer(0.06)) for a, b, area in slabs]
    for y in ys:
        total, begun = 0.0, False
        for a, b, area in sorted(slabs, key=lambda s: -s[1]):
            if (a + b) / 2 > z:
                continue
            if contains_xy(area, x, y):
                total, begun = total + b - a, True
            elif begun:
                break
        thin = min(thin, total)
    return float(thin)


def lip_corners(slabs, x, z, inside, way, turn=60):
    """Turn, in degrees, that a tight line makes at each layer corner of a rounded mouth.

    The line leaves along the bore floor towards `way` (+1 or -1 in y) and is pulled down by `turn`. `inside` is a y well
    within the floor. A smooth lip would spread the turn; every number here falls on one edge of one layer.
    """
    points = []
    for a, b, area in slabs:
        if (a + b) / 2 > z:
            continue
        cut = area.intersection(LineString([(x, inside), (x, inside + way * 8)]))
        for g in getattr(cut, "geoms", [cut]):
            if g.is_empty or g.geom_type != "LineString":
                continue
            ys = sorted(((c[1] - inside) * way for c in g.coords))
            if ys[0] < 0.3:  # this layer is solid from the floor outwards
                points += [(ys[-1], a), (ys[-1], b)]
    points = np.array(points)
    angles = np.radians(np.arange(0, turn, 0.25))
    touch = np.argmax(np.outer(np.sin(angles), points[:, 0]) + np.outer(np.cos(angles), points[:, 1]), 1)
    return [round(float(n) * 0.25, 1) for _, n in sorted(zip(*np.unique(touch, return_counts=True)), key=lambda t: -t[1])]
