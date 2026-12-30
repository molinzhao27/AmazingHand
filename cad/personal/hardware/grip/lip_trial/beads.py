"""What the slicer really lays into the slot wall, read from every extrusion move. Millimetres.

first_print/slicing.py asks if the drawn wall is covered. This also counts how often the nozzle goes along it and how
much plastic comes out there, so two passes on top of each other are not mistaken for one bead.
"""

import math
import re
from itertools import pairwise

import numpy as np
from shapely import LineString, box
from shapely.affinity import translate
from shapely.ops import unary_union

from hardware.passage import check as passage
from hardware.passage.toolpath import TEMPORARY

WORD = re.compile(r"([XYZEF])(-?\d*\.?\d+)")
FILAMENT = math.pi * 1.75**2 / 4
SLICES = np.arange(4.6, 6.41, 0.1)  # link y along the slot wall
SIDE = -1  # the index slot lies at negative x


def moves(txt):
    """(kind, width, height, top, start, end, mm3, mm/s) for every extrusion that stays on the part."""
    kind, width, height, top, x, y, z, speed, out = "Custom", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, []
    for line in txt.splitlines():
        if line.startswith(";TYPE:"):
            kind = line[6:]
        elif line.startswith(";WIDTH:"):
            width = float(line[7:])
        elif line.startswith(";HEIGHT:"):
            height = float(line[8:])
        elif line.startswith(";Z:"):
            top = float(line[3:])
        elif line[:3] in ("G0 ", "G1 "):
            w = {k: float(v) for k, v in WORD.findall(line.split(";")[0])}
            old, x, y, z, speed = (x, y), w.get("X", x), w.get("Y", y), w.get("Z", z), w.get("F", speed * 60) / 60
            if w.get("E", 0) > 0 and (x, y) != old and kind not in TEMPORARY:
                out.append((kind, width, height, round(top, 3), old, (x, y), w["E"] * FILAMENT, speed))
    return out


class Part:
    """One part of a sliced plate, moved back to its own STL. There x and y start at the first-knuckle pin."""

    def __init__(self, txt, mesh, shift):
        dx, dy = -shift[0], -shift[1]
        lo, hi = mesh.bounds[:, :2] + [dx, dy]
        self.layers, self.mesh = {}, mesh
        for kind, w, h, top, p, q, v, f in moves(txt):
            p, q = (p[0] + dx, p[1] + dy), (q[0] + dx, q[1] + dy)
            if lo[0] - 1 < p[0] < hi[0] + 1 and lo[1] - 1 < p[1] < hi[1] + 1:
                self.layers.setdefault((round(top - h, 3), top), []).append((kind, w, LineString([p, q]), v, f))
        spans = sorted(self.layers)
        self.want = {s: translate(g, dx, dy) for s, (*_, g) in zip(spans, passage.drawn_layers(mesh, spans))}

    def plastic(self, box_=None, top=99):
        """[(bottom, top, area)] of all beads as laid, for the solver and pictures."""
        out = []
        for (a, b), rows in sorted(self.layers.items()):
            if a < top:
                g = unary_union([s.buffer(w / 2) for _, w, s, *_ in rows]).buffer(0.01)
                out.append((a, b, g if box_ is None else g.intersection(box_)))
        return out


def crossing(area, y):
    """The stretch of plastic between the slot and the main line's mouth on a cut across the link at y, or None."""
    cut = area.intersection(LineString([(SIDE * 3.4, y), (0, y)]))
    pieces = sorted((g.bounds[0], g.bounds[2]) for g in getattr(cut, "geoms", [cut]) if g.geom_type == "LineString" and g.length > 0.02)
    return next(((a, b) for a, b in pieces if a > -2.0 and b < -0.2), None)


def wall(part, low=0.8, high=2.5):
    """Layer by layer, the wall between slot and main mouth where both are open."""
    rows = []
    for (a, b), beads in sorted(part.layers.items()):
        if not low < b < high:
            continue
        spans = {y: crossing(part.want[a, b], y) for y in SLICES}
        spans = {y: s for y, s in spans.items() if s}
        if len(spans) < 5:
            continue
        drawn = [q - p for p, q in spans.values()]
        # Plastic put down between the two drawn faces, against the room there is.
        ys = sorted(spans)
        zone = unary_union([box(spans[y][0] - 0.22, y - 0.05, spans[y][1] + 0.22, y + 0.05) for y in ys])
        laid, passes, speeds, kinds = 0.0, [], [], {}
        for kind, w, s, v, f in beads:
            inside = s.intersection(zone)
            if inside.length > 0.02 and abs(s.coords[1][1] - s.coords[0][1]) > 0.5 * s.length:
                laid += v * inside.length / s.length
                speeds.append((f, inside.length))
                kinds[kind] = kinds.get(kind, 0) + inside.length
        for y in ys:
            at = LineString([(spans[y][0], y), (spans[y][1], y)])
            hit = sorted((s.intersection(at).x, w) for _, w, s, *_ in beads if s.intersects(at) and s.intersection(at).geom_type == "Point")
            passes.append(len(hit))
        area = unary_union([s.buffer(w / 2) for _, w, s, *_ in beads])
        got = [crossing(area, y) for y in ys]
        room = sum(drawn) * 0.1 * (b - a)
        rows.append({"z_mm": round(b, 2), "length_mm": round(len(ys) * 0.1, 1), "drawn_min_mm": round(min(drawn), 2),
                     "drawn_mean_mm": round(float(np.mean(drawn)), 2), "beads_min_mm": round(min((q - p for p, q in filter(None, got)), default=0), 2),
                     "missing_slices": sum(g is None for g in got), "passes": [min(passes), round(float(np.mean(passes)), 1), max(passes)],
                     "plastic_laid_over_room": round(laid / room, 2), "mm_per_s": round(sum(f * n for f, n in speeds) / max(sum(n for _, n in speeds), 1e-9)),
                     "bead_kinds_mm": {k: round(v, 1) for k, v in kinds.items()}})
    return rows


def bond(part, low=0.8, high=2.5):
    """Narrowest overlap between the wall's plastic in neighbouring layers, by height."""
    spans = [s for s in sorted(part.layers) if low < s[1] < high]
    area = {s: unary_union([g.buffer(w / 2) for _, w, g, *_ in part.layers[s]]) for s in spans}
    out = []
    for p, q in pairwise(spans):
        w = []
        for y in SLICES:
            a, b = crossing(area[p], y), crossing(area[q], y)
            if a and b:
                w.append(max(0.0, min(a[1], b[1]) - max(a[0], b[0])))
        if len(w) >= 5:
            out.append({"at_z_mm": round(p[1], 2), "narrowest_mm": round(min(w), 2), "mean_mm": round(float(np.mean(w)), 2)})
    return out
