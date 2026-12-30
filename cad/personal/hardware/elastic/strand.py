"""Return strand: what each span must do, what a 0.4 mm nozzle can lay down, and the solver between them. mm, N, MPa.

One printed strip runs from a head in the knuckle's knot pocket to the last clamp. Each span between two fixings gets
its own section and its own relaxed length. Two unknowns per span, two forces per span (rest and fist).
"""

import csv
import json
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.optimize import brentq, least_squares

HERE = Path(__file__).resolve().parent
PERSONAL = HERE.parents[1]
sys.path.insert(0, str(PERSONAL))
from digits import digit  # noqa: E402
from mechanism import dimensions  # noqa: E402

TARGETS = HERE.parent / "dynamics/spring_targets.csv"
JOINTS = ("mcp", "pip", "dip")
# flexor tension used by ../dynamics/balance.py for the two poses, at the finger
FLEXOR = {n: (2.0, t) for n, t in zip(("index", "middle", "ring", "little"), (4.8, 4.8, 4.6, 4.0))} | {"thumb": (1.2, 2.65)}
MODEL_ANCHOR = digit.TAB_Y[0] + 3  # where ../dynamics/model.py ties the cord, y from the MCP pin

LAYER, LAYERS, WIDTH = 0.2, (3, 4, 5), (0.70, 1.10)  # two clean beads per layer: slicing.json
EDGE = 0.0429  # mm: the slicer lays LAYER * (width - EDGE) per layer (rounded bead edges), fitted to slicing.json
LAND, TAPER = 1.5, 2.0  # half length of the full section at a clamp, and the run down to the thinner neighbour
HEAD = (3.2, 2.4, 2.0)  # x, y, z. Knot pockets are 3.4 wide, 2.8 long
TAIL = 1.5  # past the last clamp mark: the tunnel ends 2 mm past it
LEADER = 45.0
TAUT = 0.03  # mm: a span may be just taut with the joint straight, never slack


def area(w, n):
    return n * LAYER * (w - EDGE)


def anchor(name):
    """Front wall of the pocket that holds the strand's head. Fingers use the knuckle module's base, the thumb digits/digit.py's."""
    d = dims(name)
    if name == "thumb":
        return MODEL_ANCHOR
    return -(((d.R[0] + digit.RADIAL_GAP) ** 2 - d.line_r[0] ** 2) ** 0.5) - 2.2  # knuckles/module.py: knot1


@lru_cache
def dims(name):
    s = dimensions()[name]
    return digit.Dims(s.lengths, s.widths)


@lru_cache
def spans(name, scale=1.0):
    """Per span: stretched length and force at rest and fist, length when straight and at the stop.

    scale < 1 lowers the flexor tension the hand is tuned for; the part of each force that carries weight stays.
    """
    d, rest, out = dims(name), dimensions()[name].rest, []
    shift = anchor(name) - MODEL_ANCHOR
    with open(TARGETS, newline="") as fh:
        rows = {r["joint"]: {k: float(v) for k, v in r.items() if k != "joint"} for r in csv.DictReader(fh)}
    keys = [k for k in rows if k.startswith(name + "_")]
    for j, key in enumerate(keys):
        r, cut = rows[key], shift if j == 0 else 0.0
        reach = lambda a: digit.elastic_at(d, j, a)[0]
        straight = r["rest_span_mm"] - reach(rest[j]) + reach(0)
        fist = brentq(lambda a: straight + reach(a) - reach(0) - r["fist_span_mm"], 0, d.flex_max[j] + 1)
        force = []
        for f, t, a in ((r["rest_N"], FLEXOR[name][0], rest[j]), (r["fist_N"], FLEXOR[name][1], fist)):
            line = t * digit.flexor_at(d, j, a)[1] / digit.elastic_at(d, j, a)[1]
            force.append(f - (1 - scale) * line)
        # how far this joint turns if the strand pulls 1 N too hard at rest, flexor tension held, other joints still
        pull = lambda a: scale * FLEXOR[name][0] * digit.flexor_at(d, j, a)[1] / digit.elastic_at(d, j, a)[1]
        a0, h = rest[j], 1.0
        least = (pull(a0 + h) - pull(a0 - h)) / (reach(a0 + h) - reach(a0 - h))
        k = (force[1] - force[0]) / (r["fist_span_mm"] - r["rest_span_mm"])
        arm = digit.elastic_at(d, j, a0)[1]
        out.append(dict(deg_per_n=np.degrees(1 / arm / (k - least)) if k > least else np.inf, span=key.split("_")[1], length=(r["rest_span_mm"] - cut, r["fist_span_mm"] - cut), force=tuple(force),
                        straight=straight - cut, stop=straight + reach(d.flex_max[j]) - reach(0) - cut,
                        shift=cut))
    return out


# ---------------------------------------------------------------- material: force = area * E * e / (1 + e / c)
class Curve:
    """Stress in N per mm2 of LAID section against strain between marks. c = inf is a straight line."""

    def __init__(self, E, c=np.inf, dead=0.0):
        self.E, self.c, self.dead = E, c, dead  # dead: laid area that carries nothing

    def stress(self, e):
        return self.E * e / (1 + e / self.c)

    def strain(self, s):
        room = 1 - s / (self.E * self.c)
        return s / self.E / room if room > 0 else np.inf

    def stretched(self, force, pieces):
        """Length under load of [(relaxed length, laid area), ...] in series."""
        return sum(l * (1 + self.strain(force / max(a - self.dead, 1e-6))) for l, a in pieces)

    def force(self, length, pieces):
        if length <= sum(l for l, _ in pieces):
            return 0.0
        hi = 0.999 * self.E * self.c * min(a - self.dead for _, a in pieces) if np.isfinite(self.c) else 1e3
        return brentq(lambda f: self.stretched(f, pieces) - length, 0, hi) if self.stretched(hi, pieces) > length else hi


def section_for(a):
    """Layers and width for a laid area, and whether it is inside the two-bead window. Prefers middling widths."""
    n = min(LAYERS, key=lambda n: (max(WIDTH[0] - (a / n / LAYER + EDGE), a / n / LAYER + EDGE - WIDTH[1], 0), abs(a / n / LAYER + EDGE - 0.9)))
    w = a / n / LAYER + EDGE
    return n, float(np.clip(w, *WIDTH)), bool(WIDTH[0] - 1e-6 <= w <= WIDTH[1] + 1e-6)


AREA = (area(WIDTH[0], LAYERS[0]), area(WIDTH[1], LAYERS[-1]))


def pieces(L, own, before, after):
    """A span as series pieces: land and taper at each clamp whose neighbour is thicker. before/after: that area or None."""
    out, used = [], 0.0
    for nb in (before, after):
        if nb is not None and nb > own:
            out += [(LAND, nb), *[(TAPER / 4, own + (nb - own) * (i + 0.5) / 4) for i in range(4)]]
            used += LAND + TAPER
    return [(L - used, own), *out]


def solve(targets, curve, bounds=AREA, areas=None):
    """Relaxed length and laid area of every span. areas: fixed (a plain cord), so only the lengths are free."""
    n = len(targets)
    A = np.array(areas if areas is not None else [np.clip(t["force"][1] / curve.stress(0.15), *bounds) for t in targets], float)
    L = np.array([t["straight"] - 1.0 for t in targets])
    err = np.zeros((n, 2))
    for sweep in range(6):  # neighbours only matter through the short lands, so this settles fast
        old = np.r_[A, L]
        for i, t in enumerate(targets):
            nb = (A[i - 1] if i else None, A[i + 1] if i + 1 < n else None) if areas is None else (None, None)

            def miss(x):
                a = A[i] if areas is not None else x[1]
                return [curve.force(l, pieces(x[0], a, *nb)) / f - 1 for l, f in zip(t["length"], t["force"])]

            lo, hi = [0.6 * t["straight"]], [t["straight"] - TAUT]
            x0 = [min(L[i], hi[0] - 1e-3)]
            if areas is None:
                lo, hi, x0 = lo + [bounds[0]], hi + [bounds[1]], x0 + [np.clip(A[i], bounds[0] + 1e-4, bounds[1] - 1e-4)]
            s = least_squares(miss, x0, bounds=(lo, hi), x_scale=[1.0, 0.1][: len(x0)])
            L[i], err[i] = s.x[0], miss(s.x)
            if areas is None:
                A[i] = s.x[1]
        if abs(np.r_[A, L] - old).max() < 1e-4:
            break
    return L, A, err


def best_scale(name, curve, tol=0.05):
    """Largest tuning tension, as a share of the model's, at which the printed strand meets both forces within tol."""
    for s in np.arange(1.0, 0.29, -0.05):
        t = spans(name, round(float(s), 2))
        if min(min(q["force"]) for q in t) > 0.3 and abs(solve(t, curve)[2]).max() <= tol:
            return round(float(s), 2)
    return None


# ---------------------------------------------------------------- printed shape
def profile(L, sections):
    """[(y, width, layers)] of the strand, y = 0 at the head's face. A step in layers is two entries at the same y."""
    marks = np.cumsum(L)
    out = [(0.0, sections[0][1], sections[0][0])]
    for m, (n0, w0), (n1, w1) in zip(marks, sections, [*sections[1:], (LAYERS[0], WIDTH[0])]):
        last = m == marks[-1]
        lead = m + LAND + TAIL if last else m  # after the last clamp the leader begins
        thick0 = area(w0, n0) >= area(w1, n1)
        a, b = (lead + LAND, lead + LAND + TAPER) if thick0 else (m - LAND - TAPER, m - LAND)
        out += [(a, w0, n0), (b, w1, n0), (b, w1, n1)]
    out.append((marks[-1] + LEADER, WIDTH[0], LAYERS[0]))
    return out, marks.tolist()


def solid(prof, head=True, second_head=False):
    """CadQuery solid, printed flat: one prism per layer, so steps in height fall on layer lines."""
    import cadquery as cq

    y = np.array([p[0] for p in prof])
    top, part = max(p[2] for p in prof), None
    for k in range(top):
        run, runs = [], []
        for i in range(len(prof) - 1):
            if prof[i][2] > k and prof[i + 1][2] > k and prof[i + 1][0] > prof[i][0]:
                run += [prof[i], prof[i + 1]]
            elif run and prof[i + 1][0] > prof[i][0]:
                runs.append(run)
                run = []
        runs.append(run)
        for r in filter(None, runs):
            side = list(dict.fromkeys((round(p[1] / 2, 4), round(p[0], 4)) for p in r))
            pts = side + [(-a, b) for a, b in reversed(side)]
            s = cq.Workplane("XY", origin=(0, 0, k * LAYER)).polyline(pts).close().extrude(LAYER)
            part = s if part is None else part.union(s)
    hx, hy, hz = HEAD
    for on, y0 in ((head, -hy), (second_head, y[-1])):
        if on:
            part = part.union(cq.Workplane("XY").box(hx, hy, hz, centered=(True, False, False)).translate((0, y0, 0)))
    s = part.clean().val()
    if len(s.Solids()) != 1 or not s.isValid():
        raise RuntimeError("strand is not one valid solid")
    return s


def laid_limits():
    """The fitted edge loss and two-bead window must agree with the last slicer run."""
    rows = [r for r in json.loads((HERE / "slicing.json").read_text())["sweep"]["arachne"] if WIDTH[0] <= r["width"] <= WIDTH[1]]
    return max(abs(r["laid_mm2"] - area(r["width"], 4)) for r in rows), {r["beads"] for r in rows}
