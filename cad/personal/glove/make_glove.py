# /// script
# requires-python = ">=3.11"
# dependencies = ["shapely>=2.0", "pymupdf>=1.24"]
# ///
"""1:1 sewing templates for a removable fabric glove on a life-size robot RIGHT hand.

    uv run make_glove.py [hand_input.json] [--out out]

Pattern frame (mm): x = across the hand, y = towards the fingertips, y = 0 at the wrist
crease. The trank (main piece) is seen from its RIGHT side: palm half at x < 0, back half at
x > 0, folded along x = 0 on the index side. "Stitch" outlines are the finished size and
"cut" outlines add the seam allowance. See README.md for the input fields and the method.
"""
import argparse, json, math, sys
from pathlib import Path

import pymupdf
from shapely import affinity
from shapely.geometry import LineString, MultiPoint, Point, Polygon, box
from shapely.ops import unary_union

FINGERS = ["index", "middle", "ring", "little"]
N_SHAFT, N_TIP = 48, 20          # stations along a finger edge: straight part, fingertip dome


def fail(msg):
    sys.exit(f"input error: {msg}")


# ---------------------------------------------------------------- input

# (section, key): (min, max). Outside these the drafting method is not meant to be used.
RANGES = {
    ("hand", "hand_length"): (120, 240), ("hand", "palm_width_mcp"): (55, 120),
    ("hand", "palm_depth_mcp"): (15, 60), ("hand", "wrist_width"): (35, 100),
    ("hand", "wrist_depth"): (15, 80), ("hand", "cuff_end_width"): (35, 120),
    ("hand", "cuff_end_depth"): (15, 120),
    ("fingers", "tip_diameter_ratio"): (0.6, 1.0), ("fingers", "dorsal_web_drop"): (0, 12),
    ("fingers", "tip_pad_extra"): (0, 6),
    ("thumb", "exposed_length"): (30, 90), ("thumb", "diameter"): (10, 35),
    ("thumb", "tip_diameter_ratio"): (0.6, 1.0), ("thumb", "thenar_base_diameter"): (12, 45),
    ("thumb", "base_center_y"): (15, 90), ("thumb", "base_center_from_radial_edge"): (12, 60),
    ("thumb", "splay_deg"): (0, 80), ("thumb", "lift_deg"): (25, 80),
    ("rest_pose", "pip_deg"): (0, 60), ("rest_pose", "dip_deg"): (0, 45),
    ("rest_pose", "pattern_curl_share"): (0, 1),
    ("max_flex", "mcp_deg"): (0, 100), ("max_flex", "pip_deg"): (0, 120),
    ("max_flex", "dip_deg"): (0, 100),
    ("fit", "girth_scale"): (0.75, 1.15), ("fabric", "thickness_mm"): (0.1, 3),
    ("sewing", "seam_allowance"): (2, 8), ("sewing", "hem_allowance"): (0, 30),
    ("cuff", "length_past_wrist"): (5, 200), ("cuff", "opening_top_y"): (0, 80),
    ("cuff", "underlap"): (0, 30), ("cuff", "palm_turn_under"): (0, 20), ("cuff", "radial_dart_share"): (0, 0.5),
    ("page", "width"): (100, 1200), ("page", "height"): (100, 1200),
    ("page", "margin_x"): (5, 30), ("page", "margin_top"): (12, 30),
    ("page", "margin_bottom"): (12, 30), ("page", "overlap"): (5, 30),
}
FINGER_RANGES = {"exposed_length": (30, 110), "diameter": (10, 32), "root_y": (50, 150),
                 "pip_from_web": (5, 80), "dip_from_web": (10, 100)}


def check_number(name, v, lo, hi):
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        fail(f"{name} must be a number, got {v!r}")
    if not lo <= v <= hi:
        fail(f"{name} = {v} is outside {lo} ... {hi}")


def load(path):
    try:
        P = json.loads(Path(path).read_text())
    except (OSError, json.JSONDecodeError) as e:
        fail(f"{path}: {e}")
    try:
        for (sec, key), (lo, hi) in RANGES.items():
            check_number(f"{sec}.{key}", P[sec][key], lo, hi)
        for f in FINGERS:
            for key, (lo, hi) in FINGER_RANGES.items():
                check_number(f"fingers.{f}.{key}", P["fingers"][f][key], lo, hi)
            q = P["fingers"][f]
            if not q["pip_from_web"] < q["dip_from_web"] < q["exposed_length"] - q["diameter"] / 3:
                fail(f"fingers.{f}: need pip_from_web < dip_from_web < the start of the fingertip")
        for i, s in enumerate(P["fit"]["test_girth_scales"]):
            check_number(f"fit.test_girth_scales[{i}]", s, 0.75, 1.15)
        if P["fit"]["test_finger"] not in FINGERS:
            fail(f"fit.test_finger must be one of {FINGERS}")
        fab = P["fabric"]
        if fab["greatest_stretch"] not in ("length", "width"):
            fail('fabric.greatest_stretch must be "length" (along the fingers) or "width"')
        for key in ("measured_stretch_length_pct", "measured_stretch_width_pct", "measured_recovery_pct"):
            if fab[key] is not None:
                check_number(f"fabric.{key}", fab[key], 0, 300)
    except KeyError as e:
        fail(f"missing field {e}")
    m = P["fingers"]["middle"]
    if abs(m["root_y"] + m["exposed_length"] - P["hand"]["hand_length"]) > 3:
        fail("fingers.middle root_y + exposed_length must equal hand.hand_length (within 3 mm)")
    return P


# ---------------------------------------------------------------- small geometry helpers

def ellipse_girth(w, d):
    a, b = w / 2, d / 2
    return math.pi * (3 * (a + b) - math.sqrt((3 * a + b) * (a + 3 * b)))


def plen(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def at_length(pts, s):
    """Point and unit tangent at arc length s along a polyline."""
    s = max(0.0, s)
    for a, b in zip(pts, pts[1:]):
        d = math.dist(a, b)
        if d > 1e-9 and s <= d:
            return (a[0] + (b[0] - a[0]) * s / d, a[1] + (b[1] - a[1]) * s / d), \
                   ((b[0] - a[0]) / d, (b[1] - a[1]) / d)
        s -= d
    a, b = next((a, b) for a, b in zip(pts[-2::-1], pts[::-1]) if math.dist(a, b) > 1e-9)
    d = math.dist(a, b)
    return pts[-1], ((b[0] - a[0]) / d, (b[1] - a[1]) / d)


def smooth(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3 - 2 * u)


class Piece:
    """One pattern piece in its own frame, with everything that gets printed on it."""

    def __init__(self, name, stitch, cut, title, notes=()):
        self.name, self.stitch, self.cut = name, stitch, cut
        self.title, self.notes = title, list(notes)
        self.label_at = None     # (x, y, angle)
        self.label_size = 3.2
        self.lines = []          # (style, points)
        self.texts = []          # (x, y, size_mm, angle_deg, text), centred
        self.notches = {}        # name -> (x, y)

    def notch(self, name, pts, s, inward=1, size=3.2, double=False):
        """Tick across the stitch line at arc length s. inward=1: the piece is on the left of pts."""
        p, t = at_length(pts, s)
        n = (-t[1] * inward, t[0] * inward)
        for off in ((-0.8, 0.8) if double else (0,)):
            q = (p[0] + t[0] * off, p[1] + t[1] * off)
            self.lines.append(("mark", [(q[0] - n[0] * size, q[1] - n[1] * size),
                                        (q[0] + n[0] * 1.2, q[1] + n[1] * 1.2)]))
        self.notches[name] = p

    def arrow(self, P, x, y, length, text=True):
        """Greatest-stretch arrow centred at (x, y); up the piece or across it, per the input."""
        d = length / 2
        if P["fabric"]["greatest_stretch"] == "length":
            self.lines.append(("grain", [(x, y - d), (x, y + d)]))
            label = (x - 2.5, y, 2.6, 90, "GREATEST STRETCH")
        else:
            d = min(d, 11)
            self.lines.append(("grain", [(x - d, y), (x + d, y)]))
            label = (x, y + 2, 2.2, 0, "GREATEST STRETCH")
        if text:
            self.texts.append(label)


# ---------------------------------------------------------------- finger geometry

class Finger:
    """Girth split of one finger, as functions of s = distance from the web over the surface.

    A finger is a tapered cylinder with a hemispherical end. Two panels (palm and back) of
    width f(s) and `sides` fourchettes of width h(s) add up to its girth at every s.
    """

    def __init__(self, name, P, scale, h_root=None):
        q, t = P["fingers"][name], P["fabric"]["thickness_mm"]
        self.name, self.q = name, q
        self.sides = 1 if name in ("index", "little") else 2
        self.L = q["exposed_length"]
        self.C0 = scale * math.pi * (q["diameter"] + t)
        self.ratio = P["fingers"]["tip_diameter_ratio"]
        self.R = q["diameter"] * self.ratio / 2        # fingertip radius (body, not cloth)
        self.s_dome = self.L - self.R                  # where the hemisphere starts
        self.S = self.s_dome + math.pi / 2 * self.R    # surface length web -> tip apex
        self.pad_extra = P["fingers"]["tip_pad_extra"]
        self.h0 = h_root

    @property
    def f0(self):
        return (self.C0 - self.sides * self.h0) / 2

    def girth(self, s):
        if s <= 0:
            return self.C0
        c = self.C0 * (1 - (1 - self.ratio) * min(1, s / self.s_dome))
        return c if s <= self.s_dome else c * math.cos(min(math.pi / 2, (s - self.s_dome) / self.R))

    @property
    def s_point(self):
        """Where the fourchette has run out and the two panels meet over the fingertip."""
        c = 2 * self.f0 / self.C0
        return self.s_dome + self.R * math.acos(min(1.0, c))

    def f(self, s):
        if s >= self.s_point:          # rounded end; a strict two-piece dome would come to a peak
            u = (s - self.s_point) / (self.S - self.s_point)
            return self.f0 * self.ratio * math.sqrt(max(0.0, 1 - min(1, u) ** 2))
        return self.f0 * (self.girth(min(s, self.s_dome)) / self.C0 if s > 0 else 1)

    def h(self, s):
        """Shaft: whatever girth the panels leave. Fingertip: straight taper to a point.

        Following the hemisphere exactly would need a nose blunter than its own two seams can
        form, so the taper is limited and starts a little early. The cloth is therefore short
        in girth at the tip (see `tip_shortage`) and stretches over it.
        """
        shaft = lambda x: max(0.0, (self.girth(min(x, self.s_dome)) - 2 * self.f(min(x, self.s_dome))) / self.sides)
        return min(shaft(s), max(0.0, self.TAPER * (self.s_point - s)))

    TAPER = 1.4      # fourchette width lost per mm of finger; 2 is the geometric limit

    def tip_shortage(self):
        """Largest missing share of body girth between shaft and tip."""
        n = 60
        ss = [self.s_dome - 8 + (self.s_point - self.s_dome + 8) * i / n for i in range(n + 1)]
        return max(1 - (2 * self.f(x) + self.sides * self.h(x)) / self.girth(x) for x in ss)

    def stations(self, s0=0.0):
        a = [s0 + (self.s_dome - s0) * i / N_SHAFT for i in range(N_SHAFT + 1)]
        return a + [self.s_dome + (self.s_point - self.s_dome) * i / N_TIP for i in range(1, N_TIP + 1)]

    def tip_shift(self, s):
        """Length moved from the back panel to the palm panel at s, for an apex above the bone axis.

        It is finished at the fourchette point, so both fingertip lobes keep one shape and their
        seam still matches. It starts one fingertip radius before the dome, where the fourchette
        is wide enough to turn gently towards the nail side.
        """
        a = self.s_dome - self.R
        return self.pad_extra / 2 * smooth((s - a) / (self.s_point - a))

    def back_shift(self, s, P):
        """How much further up the back panel sits at s (the palm panel sits as much lower)."""
        return self.curl_shift(s, P) - self.tip_shift(s)

    def curl_shift(self, s, P):
        """Extra length of the back panel at s (the palm panel loses the same amount)."""
        r = P["rest_pose"]
        out = 0.0
        for deg, joint in ((r["pip_deg"], "pip_from_web"), (r["dip_deg"], "dip_from_web")):
            half = self.q["diameter"] * 0.5
            ramp = smooth((s - (self.q[joint] - half)) / (2 * half))
            out += math.radians(deg) * r["pattern_curl_share"] * self.h0 / 2 * ramp
        return out


def solve_fourchette_width(P, fingers, half_palm):
    """Common fourchette width at the web.

    The four panels plus three slits (each two seam allowances wide) must add up to half the
    palm girth, while each finger keeps its own girth. More fourchette = narrower panels.
    """
    gap = 2 * P["sewing"]["seam_allowance"] + 0.6
    h = (sum(f.C0 for f in fingers.values()) / 2 - (half_palm - 3 * gap)) / 3
    dmin = min(f.q["diameter"] for f in fingers.values())
    if not 5 <= h <= 1.15 * dmin:
        fail(f"finger girths and palm girth do not fit together: the fourchettes would be {h:.1f} mm "
             f"wide (usable 5 ... {1.15 * dmin:.1f}). Check palm_width_mcp, palm_depth_mcp, the finger "
             "diameters and seam_allowance")
    return h, gap


def tip_arc(fg, cx, y_of, sign, n=40):
    """Panel edge from the fourchette point over the fingertip to the other side."""
    side = [fg.s_point + (fg.S - fg.s_point) * math.sin(math.pi / 2 * i / n) for i in range(n + 1)]
    left = [(cx + sign * fg.f(s) / 2, y_of(s)) for s in side]
    right = [(cx - sign * fg.f(s) / 2, y_of(s)) for s in reversed(side[:-1])]
    return left + right


# ---------------------------------------------------------------- trank

def draft_trank(P, fingers, h_web, gap):
    H, F, cuff, sc = P["hand"], P["fingers"], P["cuff"], P["fit"]["girth_scale"]
    sa, th = P["sewing"]["seam_allowance"], P["fabric"]["thickness_mm"]
    grow = math.pi * th
    half = lambda w, d: sc * (ellipse_girth(w, d) + grow) / 2
    Hp, Hw = half(H["palm_width_mcp"], H["palm_depth_mcp"]), half(H["wrist_width"], H["wrist_depth"])
    He = half(H["cuff_end_width"], H["cuff_end_depth"])
    y_hem = -cuff["length_past_wrist"]
    y_knuckle = F["little"]["root_y"]

    def half_girth(y):
        if y >= 0:
            return Hw + (Hp - Hw) * smooth(y / y_knuckle) if y < y_knuckle else Hp
        return Hw + (He - Hw) * y / y_hem

    # panel centres across half the palm, from the fold outwards
    centre, x = {}, 0.0
    for n in FINGERS:
        centre[n] = x + fingers[n].f0 / 2
        x += fingers[n].f0 + gap
    webs = [("index", "middle"), ("middle", "ring"), ("ring", "little")]
    web_y = {w: (F[w[0]]["root_y"] + F[w[1]]["root_y"]) / 2 for w in webs}
    drop = F["dorsal_web_drop"]

    edges = {}        # (side, finger, "inner"/"outer") -> polyline from web to fourchette point

    def panel_edges(side, n):
        """inner = towards the index/fold, outer = towards the little finger. s = 0 at the web."""
        fg, sg = fingers[n], (-1 if side == "palm" else 1)
        root = F[n]["root_y"]
        cx = centre[n]
        y_of = lambda s: root + s + (1 if side == "back" else -1) * fg.back_shift(s, P)

        def edge(which, web):
            # the web between two fingers sits at the mean of their roots, so start there
            y0 = web - (drop if side == "back" else 0)
            pts = []
            for s in fg.stations():
                y = y_of(s)
                blend = max(0.0, 1 - s / 18)
                y += (y0 - root) * blend
                w = fg.f(s) / 2
                if which == "inner":
                    xx = 0.0 if n == "index" else cx - w
                else:
                    xx = cx + w if n != "index" else 2 * w
                pts.append((sg * xx, y))
            return pts

        i = FINGERS.index(n)
        lo = web_y[webs[i - 1]] if i > 0 else root
        hi = web_y[webs[i]] if i < 3 else root
        edges[side, n, "inner"] = edge("inner", lo)
        edges[side, n, "outer"] = edge("outer", hi + (drop if side == "back" and i == 3 else 0))
        # the index panel is anchored to the fold, so its centre moves as it narrows
        cxt = cx if n != "index" else fg.f(fg.s_point) / 2
        return tip_arc(fg, sg * cxt, y_of, -sg)       # inner -> outer

    tips = {(sd, n): panel_edges(sd, n) for sd in ("palm", "back") for n in FINGERS}

    # slit bottoms: half circles joining neighbouring panels
    ubend = {}
    for a, b in webs:
        for sd in ("palm", "back"):
            p, q = edges[sd, a, "outer"][0], edges[sd, b, "inner"][0]
            c, r = ((p[0] + q[0]) / 2, p[1]), abs(q[0] - p[0]) / 2
            sg = 1 if q[0] > p[0] else -1
            ubend[sd, a, b] = [(c[0] - sg * r * math.cos(u), c[1] - r * math.sin(u))
                               for u in (math.pi * i / 24 for i in range(25))]

    # ulnar edge and radial wrist dart
    def dart_profile(top):
        w0 = cuff["radial_dart_share"] * (Hp - Hw)
        return lambda y: w0 * (1 - smooth(y / top)) if y > 0 else w0

    hole, thumb = draft_thumb(P)
    top = F["index"]["root_y"] * 0.5
    while top > 6:                                   # raise the dart only as far as the hole allows
        d = dart_profile(top)
        line = LineString([(-d(y), y) for y in [top * i / 40 for i in range(41)]])
        if line.distance(hole) >= 2 * sa + 3:
            break
        top -= 1
    dart = dart_profile(top)

    ys = [y_hem + (y_knuckle - y_hem) * i / 120 for i in range(121)]
    ulnar = [(half_girth(y) + dart(y), y) for y in ys]
    # the little finger's outer panel edge starts at the palm half girth
    shift = Hp - edges["back", "little", "outer"][0][0]
    if abs(shift) > 0.05:
        fail(f"internal: finger panels miss the palm edge by {shift:.2f} mm")

    ring = []
    ring += [(-x, y) for x, y in ulnar]
    ring += edges["palm", "little", "outer"][1:]
    for n in reversed(FINGERS):
        ring += tips["palm", n][::-1]
        if n != "index":
            i = FINGERS.index(n)
            ring += edges["palm", n, "inner"][::-1]
            ring += ubend["palm", FINGERS[i - 1], n][::-1]
            ring += edges["palm", FINGERS[i - 1], "outer"]
    for n in FINGERS:
        ring += tips["back", n]
        if n != "little":
            i = FINGERS.index(n)
            ring += edges["back", n, "outer"][::-1]
            ring += ubend["back", n, FINGERS[i + 1]]
            ring += edges["back", FINGERS[i + 1], "inner"]
    ring += edges["back", "little", "outer"][::-1]
    ring += ulnar[::-1][1:]
    dys = [y_hem + (top - y_hem) * i / 60 for i in range(61)]
    ring += [(dart(y), y) for y in dys] + [(-dart(y), y) for y in reversed(dys)][1:]
    outline = Polygon(ring)
    if not outline.is_valid:
        fail("the trank outline crosses itself: check finger positions, diameters and seam allowance")
    stitch = outline.difference(hole)

    # clearances that keep the piece sewable
    clear = {
        "thumb hole to index/middle slit": hole.distance(LineString(ubend["palm", "index", "middle"])),
        "thumb hole to ulnar seam": hole.distance(LineString([(-x, y) for x, y in ulnar])),
        "thumb hole to fold line": -hole.bounds[2],
        "thumb hole to wrist dart": hole.distance(LineString([(-dart(y), y) for y in dys])),
    }
    for k in list(clear)[:2]:
        if clear[k] < 2 * sa + 2:
            fail(f"{k} is only {clear[k]:.1f} mm: move or shrink the thumb base")

    # cut line: seam allowance everywhere, hem at the bottom, closure underlap on the back
    cut = outline.buffer(sa, join_style="round")
    x_end, hem = ulnar[0][0], P["sewing"]["hem_allowance"]
    cut = cut.difference(box(-500, -500, 500, y_hem))
    ot, ul, turn = cuff["opening_top_y"], cuff["underlap"], cuff["palm_turn_under"]
    for sg, extra in ((1, ul), (-1, turn)):
        if extra > sa:
            edge = [(half_girth(y) + dart(y), y) for y in ys if y <= ot + extra + 1]
            grow_x = lambda y: sa + (extra - sa) * (1 - smooth((y - ot) / extra))
            strip = [(sg * (x + grow_x(y)), y) for x, y in edge] + [(sg * (x - 1), y) for x, y in reversed(edge)]
            cut = cut.union(Polygon(strip))
    if hem:
        for sg in (-1, 1):
            a, b = sg * max(0.0, dart(y_hem) - sa), sg * (x_end + max(ul if sg > 0 else turn, sa))
            cut = cut.union(box(min(a, b), y_hem - hem, max(a, b), y_hem + 0.01))
    slits_keep = [LineString(ubend[s, a, b]) for s in ("palm", "back") for a, b in webs]
    cut = cut.difference(hole.buffer(-sa, join_style="round"))
    if cut.geom_type != "Polygon":
        cut = max(cut.geoms, key=lambda g: g.area)

    T = Piece("trank", stitch, cut, "1  TRANK (palm + back)",
              ["Cut 1, printed side up", "on RIGHT side of cloth"])
    T.label_at = (42, 46, 0)
    T.texts += [(-58, 73, 4.2, 0, "PALM"), (52, 73, 4.2, 0, "BACK OF HAND"),
                (-3, 78, 2.6, 90, "FOLD LINE (index side, do not cut)"),
                (x_end - 32, y_hem - hem / 2 - 0.9, 2.6, 0, "turn hem to wrong side"),
                (-x_end + 32, y_hem - hem / 2 - 0.9, 2.6, 0, "turn hem to wrong side")]
    T.lines.append(("fold", [(0, top + 2), (0, edges["back", "index", "inner"][-1][1])]))
    T.lines.append(("fold", [(-x_end, y_hem), (-dart(y_hem), y_hem)]))
    T.lines.append(("fold", [(dart(y_hem), y_hem), (x_end, y_hem)]))
    for x0 in (-70, 74):
        T.arrow(P, x0, 30, 50)
    T.lines.append(("faint", [(-Hw, 0), (-dart(0), 0)]))
    T.lines.append(("faint", [(dart(0), 0), (Hw + dart(0), 0)]))
    T.texts += [(-40, 1.2, 2.4, 0, "wrist line"), (40, 1.2, 2.4, 0, "wrist line")]
    for sd, sg in (("palm", -1), ("back", 1)):
        for n in FINGERS:
            tip_y = F[n]["root_y"] + F[n]["exposed_length"] * 0.62
            T.texts.append((sg * centre[n], tip_y, 2.8, 90, n.upper()))

    # notches. Single tick = palm side, double tick = back side.
    for sd in ("palm", "back"):
        for n in FINGERS:
            fg = fingers[n]
            for which in ("inner", "outer"):
                if n == "index" and which == "inner":
                    continue
                e = edges[sd, n, which]
                st = fg.stations()
                # the ring runs palm edges with the piece on one side; work it out from x
                p0, p1 = e[0], e[5]
                body_left = (sd == "palm") == (which == "inner")
                for j in ("pip_from_web", "dip_from_web"):
                    k = min(range(len(st)), key=lambda i: abs(st[i] - fg.q[j]))
                    T.notch(f"{sd}/{n}/{which}/{j[:3]}", e, plen(e[:k + 1]),
                            inward=1 if body_left else -1, size=sa * 0.75, double=sd == "back")
    for i, (a, b) in enumerate(webs, 1):
        for sd in ("palm", "back"):
            u = ubend[sd, a, b]
            mid = u[len(u) // 2]
            T.notches[f"{sd}/web{i}"] = mid
            T.lines.append(("mark", [(mid[0], mid[1] - 0.4), (mid[0], mid[1] - 4)]))
            T.texts.append((mid[0], mid[1] - 7.2, 2.8, 0, f"W{i}"))
    for sg, lab in ((-1, "close from here up"), (1, "close from here up")):
        x = sg * (half_girth(ot) + dart(ot))
        T.lines.append(("mark", [(x - 5, ot), (x + 5, ot)]))
        T.texts.append((x - sg * 16, ot - 0.8, 2.4, 0, lab))
        T.notches["opening/" + ("palm" if sg < 0 else "back")] = (x, ot)
    if ul:
        T.texts.append((x_end + ul / 2 + 1.2, y_hem + 28, 2.4, 90, "underlap (back half only)"))
        T.lines.append(("faint", [p for p in ulnar if p[1] <= ot]))
    if dart(0) > 0.5:
        T.texts.append((-dart(0) - 2, 13, 2.4, 90, "sew wrist dart"))

    # thumb-hole matching marks, same letters as the thumb base
    hr = thumb["hole_pts"]
    cx, cy = hole.centroid.x, hole.centroid.y
    for lab, k in thumb["match"].items():
        p = hr[k]
        d = math.hypot(cx - p[0], cy - p[1])
        ux, uy = (cx - p[0]) / d, (cy - p[1]) / d
        T.lines.append(("mark", [(p[0] - ux * 1.2, p[1] - uy * 1.2), (p[0] + ux * sa * 0.75, p[1] + uy * sa * 0.75)]))
        T.texts.append((p[0] - ux * 4, p[1] - uy * 4 - 1, 3, 0, lab))
        T.notches[f"thumb/{lab}"] = p
    T.texts.append((cx, cy - 1, 2.6, 0, "thumb hole"))

    info = dict(edges=edges, ubend=ubend, webs=webs, tips=tips, half_girth=half_girth, ulnar=ulnar,
                dart_top=top, clear=clear, Hp=Hp, Hw=Hw, hole=hole, thumb=thumb, gap=gap, y_hem=y_hem)
    return T, info


# ---------------------------------------------------------------- thumb

def draft_thumb(P):
    """Thumb = straight cone standing at an angle on the palm plane, with a round tip.

    A plane cuts a cone in a true ellipse (the thumb hole), and a cone unrolls without
    distortion, so the thumb's base curve is exactly as long as the hole.
    """
    q, sc, th = P["thumb"], P["fit"]["girth_scale"], P["fabric"]["thickness_mm"]
    cloth = lambda d: sc * (d + th) / 2
    r0, r1 = cloth(q["thenar_base_diameter"]), cloth(q["diameter"] * q["tip_diameter_ratio"])
    if r0 < r1 + 0.3:
        fail("thumb.thenar_base_diameter must be larger than the thumb tip")
    Rtip = q["diameter"] * q["tip_diameter_ratio"] / 2
    az, el = math.radians(q["splay_deg"]), math.radians(q["lift_deg"])
    u = (math.sin(az), math.cos(az), 0.0)                       # lean direction in the palm plane
    a = (u[0] * math.cos(el), u[1] * math.cos(el), math.sin(el))
    e1 = (u[0] * math.sin(el), u[1] * math.sin(el), -math.cos(el))   # shortest side (index web)
    e2 = (a[1] * e1[2] - a[2] * e1[1], a[2] * e1[0] - a[0] * e1[2], a[0] * e1[1] - a[1] * e1[0])

    # axis length so that the short side, hole edge -> tip, is the exposed length
    def base_t(psi, k):
        c = math.cos(psi) / math.tan(el)
        return r0 * c / (1 + k * c)
    te = q["exposed_length"]
    for _ in range(60):
        k = (r0 - r1) / te
        short = (te - base_t(0, k)) * math.sqrt(1 + k * k)
        te += (q["exposed_length"] - Rtip) - short
    k = (r0 - r1) / te
    cx, cy = -q["base_center_from_radial_edge"], q["base_center_y"]

    n = 240
    psi = [2 * math.pi * i / n for i in range(n + 1)]
    hole_pts, dev = [], []
    sinb = k / math.sqrt(1 + k * k)
    mid = math.pi * sinb
    for w in psi:
        t = base_t(w, k)
        r = r0 - k * t
        d = [a[i] * t + r * (math.cos(w) * e1[i] + math.sin(w) * e2[i]) for i in range(3)]
        hole_pts.append((cx + d[0], cy + d[1]))
        rho, ang = r / sinb, w * sinb - mid
        dev.append((rho * math.sin(ang), -rho * math.cos(ang)))
    y0 = -r1 / sinb
    dev = [(x, y - y0) for x, y in dev]                          # y = 0 where the round tip starts

    # cos is the exact two-lobe dome and sews up with a peak; the ellipse is round but baggy
    wide = lambda v: (math.cos(math.pi / 2 * v) + math.sqrt(1 - v * v)) / 2

    def lobe(c, sgn):
        """Half the fingertip as a flat lobe centred at fraction c of the girth."""
        out = []
        for i in range(31):
            phi = math.pi / 2 * i / 30
            rho = r1 / sinb - Rtip * phi
            ang = c * 2 * math.pi * sinb - mid + sgn * math.pi / 2 * sinb * wide(i / 30)
            out.append((rho * math.sin(ang), -rho * math.cos(ang) - y0))
        return out
    top = lobe(0.25, -1) + lobe(0.25, 1)[::-1][1:] + lobe(0.75, -1)[1:] + lobe(0.75, 1)[::-1][1:]
    ring = dev + top[::-1]
    match = {"A": 0, "B": n // 4, "C": n // 2, "D": 3 * n // 4}
    return Polygon(hole_pts), dict(hole_pts=hole_pts, base=dev, top=top, ring=ring, match=match,
                                   n=n, r0=r0, r1=r1, te=te, short=plen([dev[0], top[0]]))


def thumb_piece(P, th):
    sa = P["sewing"]["seam_allowance"]
    st = Polygon(th["ring"])
    if not st.is_valid:
        fail("the thumb outline crosses itself: check the thumb dimensions")
    T = Piece("thumb", st, st.buffer(sa, join_style="round"), "3  THUMB", ["Cut 1, printed side up", "on RIGHT side of cloth"])
    b = st.bounds
    T.label_at = (-4 if P['fabric']['greatest_stretch'] == 'length' else 0, b[1] * 0.45 - 6, 0)
    T.arrow(P, 17, -14, 34)
    base = th["base"]
    for lab, k in th["match"].items():
        if lab == "A":               # the corner itself, at both ends of the base
            T.notches["thumb/A"], T.notches["thumb/A2"] = base[0], base[-1]
            T.texts += [(sg * (abs(base[0][0]) - 5), base[0][1] + 3, 3, 0, "A") for sg in (-1, 1)]
        else:
            T.notch(f"thumb/{lab}", base, plen(base[:k + 1]), size=sa * 0.75)
            p = base[k]
            T.texts.append((p[0] * 0.8, p[1] + 5, 3, 0, lab))
    T.texts.append((0, b[1] + 11, 2.4, 0, "(palm heel)"))
    return T


# ---------------------------------------------------------------- fourchettes

def march(pal, dor, hs):
    """Flat strip whose two edges have given step lengths and whose width follows hs.

    Every step is a four-sided cell with all sides known. The one remaining freedom (its
    shear) is set so both ends sit the same way across the strip's centre line. A longer back
    edge therefore turns the strip towards the palm, which is what makes the finger curl.
    """
    def corner(o, a, b):
        return abs(math.remainder(math.atan2(a[1] - o[1], a[0] - o[0]) - math.atan2(b[1] - o[1], b[0] - o[0]), math.tau))

    def cell(p, d, a, b):
        """Palm edge on the x axis from 0 to p. Returns top-left, top-right."""
        def right(t):
            tl = (a * math.sin(t), a * math.cos(t))
            dx, dy = p - tl[0], -tl[1]
            c = math.hypot(dx, dy)
            if c > d + b or c < abs(d - b):
                return None
            u = (d * d - b * b + c * c) / (2 * c)
            v = math.sqrt(max(0.0, d * d - u * u))
            ex, ey = dx / c, dy / c
            return tl, (tl[0] + ex * u - ey * v, tl[1] + ey * u + ex * v)
        best = None
        lo, hi = -1.2, 1.2
        for _ in range(5):
            step = (hi - lo) / 60
            for i in range(61):
                t = lo + step * i
                r = right(t)
                if r:
                    (tl, tr), pl, pr = r, (0.0, 0.0), (p, 0.0)
                    e = abs((corner(pl, pr, tl) - corner(tl, pl, tr)) - (corner(pr, pl, tr) - corner(tr, pr, tl)))
                    if best is None or e < best[0]:
                        best = (e, t, r)
            if best is None:
                fail("a fourchette cannot be drafted: palm and back edges differ too much")
            lo, hi = best[1] - step, best[1] + step
        return best[2]

    P0, D0 = [(0.0, 0.0)], [(0.0, hs[0])]
    for p, d, a, b in zip(pal, dor, hs, hs[1:]):
        tl, tr = cell(p, d, a, b)
        # place the cell so its left side lies on the strip's current end
        q, w = P0[-1], D0[-1]
        rot = math.atan2(w[1] - q[1], w[0] - q[0]) - math.atan2(tl[1], tl[0])
        c, s = math.cos(rot), math.sin(rot)
        P0.append((q[0] + c * p, q[1] + s * p))
        D0.append((q[0] + c * tr[0] - s * tr[1], q[1] + s * tr[0] + c * tr[1]))
    return P0, D0


def steps(pts):
    return [math.dist(a, b) for a, b in zip(pts, pts[1:])]


def level(P0, D0, mid):
    """Rotate/shift so the web centre is at the origin with the back edge up."""
    q, w = P0[mid], D0[mid]
    ang = math.pi / 2 - math.atan2(w[1] - q[1], w[0] - q[0])
    c, s = math.cos(ang), math.sin(ang)
    tr = lambda p: (c * (p[0] - q[0]) - s * (p[1] - q[1]), s * (p[0] - q[0]) + c * (p[1] - q[1]))
    # The strip was built with finger a on the left, which is the view from inside the glove.
    # Mirror it: the right side of the cloth faces into the gap between the two fingers.
    mir = lambda p: (-p[0], p[1])
    return [mir(tr(p)) for p in P0], [mir(tr(p)) for p in D0]


def fourchette_piece(P, fingers, info, i):
    a, b = info["webs"][i - 1]
    sa, E, U = P["sewing"]["seam_allowance"], info["edges"], info["ubend"]
    path = {sd: E[sd, a, "outer"][::-1] + U[sd, a, b][1:] + E[sd, b, "inner"][1:] for sd in ("palm", "back")}
    fa, fb = fingers[a], fingers[b]
    hs = [fa.h(s) for s in fa.stations()][::-1] + [fa.h0] * 23 + [fb.h(s) for s in fb.stations()]
    tiny = 0.05
    hs = [max(tiny, h) for h in hs]
    na = len(fa.stations())
    P0, D0 = march(steps(path["palm"]), steps(path["back"]), hs)
    mid = na - 1 + 12
    P0, D0 = level(P0, D0, mid)
    st = Polygon(P0 + D0[::-1])
    if not st.is_valid:
        fail(f"fourchette {i} crosses itself: reduce the rest curl or dorsal_web_drop")
    T = Piece(f"fourchette_{i}", st, st.buffer(sa, join_style="round"),
              f"2.{i}  FOURCHETTE {i}", [f"{a} / {b}", "Cut 1, printed side up"])
    T.palm, T.back = P0, D0
    h = fa.h0
    # x > 0 is finger a (index side), x < 0 finger b, back edge up, seen from the RIGHT side
    T.lines.append(("mark", [(0, 0.3), (0, -3)]))
    T.lines += [("mark", [(o, h - 0.3), (o, h + 3)]) for o in (-0.8, 0.8)]
    T.texts.append((0, h / 2 - 1, 3, 0, f"W{i}"))
    T.notches["palm/web"], T.notches["back/web"] = P0[mid], D0[mid]
    for n, fg, base, dirn in ((a, fa, na - 1, -1), (b, fb, na - 1 + 24, 1)):
        ss = fg.stations()
        for j in ("pip_from_web", "dip_from_web"):
            k = min(range(len(ss)), key=lambda m: abs(ss[m] - fg.q[j]))
            for sd, pts, inward, dbl in (("palm", P0, -1, False), ("back", D0, 1, True)):
                T.notch(f"{sd}/{n}/{j[:3]}", pts, plen(pts[:base + dirn * k + 1]),
                        inward=inward, size=sa * 0.75, double=dbl)
        k = min(range(len(ss)), key=lambda m: abs(ss[m] - (fg.q["pip_from_web"] + fg.q["dip_from_web"]) / 2))
        m = base + dirn * k
        c = ((P0[m][0] + D0[m][0]) / 2, (P0[m][1] + D0[m][1]) / 2)
        dx, dy = P0[m][0] - P0[m + 1][0], P0[m][1] - P0[m + 1][1]
        T.texts.append((c[0], c[1] - 0.9, 2.8, math.degrees(math.atan2(dy, dx)), n.upper()))
    T.lines.append(("grain", [(-13, h * 0.24), (13, h * 0.24)]) if P["fabric"]["greatest_stretch"] == "length"
                   else ("grain", [(9, 2), (9, h - 2)]))
    T.label_at = (0, -9 - 3.2, 0)
    T.outside_label = True
    T.texts.append((0, h + sa + 1.6, 2.4, 0, "back edge (double marks)"))
    T.texts.append((0, -sa - 3.4, 2.4, 0, "palm edge (single marks)"))
    return T


# ---------------------------------------------------------------- test finger

def test_finger_pieces(P, scale, tag, palm_h_ratio, stub=22):
    """One finger as four strips on a short tube, to choose the cloth and the girth scale."""
    n, sa = P["fit"]["test_finger"], P["sewing"]["seam_allowance"]
    fg = Finger(n, P, scale)
    fg.sides = 2
    fg.h0 = palm_h_ratio * fg.C0
    ss = [-stub + stub * i / 10 for i in range(10)] + fg.stations()
    out, E = [], {}
    for sd, sg in (("palm", -1), ("back", 1)):
        y_of = lambda s, sg=sg: s + sg * fg.back_shift(s, P)
        left = [(-fg.f(s) / 2, y_of(s)) for s in ss]
        right = [(-x, y) for x, y in left]
        E[sd] = right
        st = Polygon(left + tip_arc(fg, 0, y_of, -1)[1:] + right[::-1])
        T = Piece(f"test_{tag}_{sd}", st, st.buffer(sa, join_style="round"),
                  f"T-{tag}", [sd.upper(), "cut 1", f"girth", f"x {scale:.2f}"])
        T.label_at, T.label_size = (0, 47, 0), 2.6
        for e, inw in ((right, 1), (left, -1)):
            for j in ("pip_from_web", "dip_from_web"):
                k = min(range(len(ss)), key=lambda i: abs(ss[i] - fg.q[j]))
                T.notch(f"{sd}/{j[:3]}/{inw}", e, plen(e[:k + 1]), inward=inw, size=sa * 0.75, double=sd == "back")
        T.arrow(P, 0, -1, 30 if P["fabric"]["greatest_stretch"] == "length" else 9, text=False)
        out.append(T)
    hs = [max(0.05, fg.h(s)) for s in ss]
    P0, D0 = march(steps(E["palm"]), steps(E["back"]), hs)
    for m, side in ((1, "a"), (-1, "b")):            # the second side wall is the mirror image
        pp, dd = [(m * y, x) for x, y in P0], [(m * y, x) for x, y in D0]
        st = Polygon(pp + dd[::-1])
        T = Piece(f"test_{tag}_side_{side}", st, st.buffer(sa, join_style="round"),
                  f"T-{tag}", [f"SIDE {side}", "cut 1", "girth", f"x {scale:.2f}"])
        T.palm, T.back = pp, dd
        k0 = min(range(len(ss)), key=lambda i: abs(ss[i] - 36))
        T.label_at = ((pp[k0][0] + dd[k0][0]) / 2, pp[k0][1] + 5, 0)
        T.label_size = 2.3
        for sd, pts, dbl in (("palm", pp, False), ("back", dd, True)):
            for j in ("pip_from_web", "dip_from_web"):
                k = min(range(len(ss)), key=lambda i: abs(ss[i] - fg.q[j]))
                inw = -1 if (sd == "palm") == (m == 1) else 1
                T.notch(f"{sd}/{j[:3]}", pts, plen(pts[:k + 1]), inward=inw, size=sa * 0.75, double=dbl)
        out.append(T)
    out[0].notes = ["PALM"] + out[0].notes[1:]
    return out, fg, E


def swatch_piece():
    """40 mm strip with 100 mm gauge marks for the stretch test in the README."""
    st = box(-20, -70, 20, 70)
    T = Piece("swatch", None, st, "SWATCH", ["Cut 2 per cloth:", "1 lengthwise", "1 crosswise"])
    T.label_at = (0, 14, 0)
    for y in (-50, 50):
        T.lines.append(("mark", [(-20, y), (20, y)]))
    T.texts += [(0, 52, 2.6, 0, "gauge line"), (0, -54, 2.6, 0, "gauge line"),
                (0, -20, 2.6, 0, "100 mm between lines"), (0, 60, 2.6, 0, "clip here"),
                (0, -64, 2.6, 0, "hang 200 g here")]
    return T


# ---------------------------------------------------------------- drawing

STYLE = {  # stroke, width (mm), dash
    "cut": ("#000000", 0.35, None), "stitch": ("#b3261e", 0.25, "2 1.2"),
    "mark": ("#000000", 0.35, None), "fold": ("#1f5fa8", 0.3, "6 1.5 1 1.5"),
    "grain": ("#1a7a3c", 0.4, None), "faint": ("#777777", 0.18, "1 1"),
    "tile": ("#8a8a8a", 0.15, "3 2"), "frame": ("#000000", 0.25, None),
}


class Sheet:
    """Page in mm with y down. The same primitives are written as SVG and as PDF."""

    def __init__(self, w, h, title):
        self.w, self.h, self.title, self.items = w, h, title, []

    def path(self, pts, style, close=False):
        self.items.append(("path", list(pts), style, close))

    def fill(self, pts):
        self.items.append(("fill", list(pts)))

    def text(self, x, y, size, s, angle=0, anchor="middle", bold=False):
        self.items.append(("text", x, y, size, s, angle, anchor, bold))

    def write_svg(self, path):
        """viewBox units are millimetres, so 1 unit prints as 1 mm."""
        out = []
        for it in self.items:
            if it[0] == "text":
                _, x, y, size, t, angle, anchor, bold = it
                t = t.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
                rot = f' transform="rotate({angle:.2f} {x:.3f} {y:.3f})"' if angle else ""
                wt = ' font-weight="bold"' if bold else ""
                out.append(f'<text x="{x:.3f}" y="{y:.3f}" font-size="{size:.2f}" text-anchor="{anchor}" '
                           f'font-family="Helvetica, Arial, sans-serif"{wt}{rot}>{t}</text>')
                continue
            d = "M" + " L".join(f"{x:.3f},{y:.3f}" for x, y in it[1])
            if it[0] == "fill":
                out.append(f'<path d="{d} Z" fill="#000000"/>')
            else:
                c, w, dash = STYLE[it[2]]
                da = f' stroke-dasharray="{dash}"' if dash else ""
                out.append(f'<path class="{it[2]}" d="{d}{" Z" if it[3] else ""}" fill="none" '
                           f'stroke="{c}" stroke-width="{w}"{da}/>')
        path.write_text(
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}mm" height="{self.h}mm" '
            f'viewBox="0 0 {self.w} {self.h}">\n<title>{self.title}</title>\n'
            f'<rect width="{self.w}" height="{self.h}" fill="#ffffff"/>\n' + "\n".join(out) + "\n</svg>\n")

    def add_to_pdf(self, doc):
        k = 72 / 25.4
        page = doc.new_page(width=self.w * k, height=self.h * k)
        sh = page.new_shape()
        for it in self.items:
            if it[0] == "text":
                continue
            sh.draw_polyline([(x * k, y * k) for x, y in it[1]])
            if it[0] == "fill":
                sh.finish(color=None, fill=(0, 0, 0), closePath=True)
            else:
                c, w, dash = STYLE[it[2]]
                rgb = tuple(int(c[i:i + 2], 16) / 255 for i in (1, 3, 5))
                da = "[" + " ".join(f"{float(v) * k:.2f}" for v in dash.split()) + "] 0" if dash else None
                sh.finish(color=rgb, width=w * k, dashes=da, closePath=it[3], lineJoin=1)
        sh.commit()
        for it in self.items:
            if it[0] == "text":
                _, x, y, size, t, angle, anchor, bold = it
                font, fs = ("hebo" if bold else "helv"), size * k
                shift = {"start": 0, "middle": 0.5, "end": 1}[anchor] * pymupdf.get_text_length(t, font, fs)
                o = pymupdf.Point(x * k, y * k)
                page.insert_text((o.x - shift, o.y), t, fontsize=fs, fontname=font,
                                 morph=(o, pymupdf.Matrix(-angle)) if angle else None)


def rings(g):
    for p in ([g] if g.geom_type == "Polygon" else g.geoms):
        yield list(p.exterior.coords)
        for i in p.interiors:
            yield list(i.coords)


def draw_piece(svg, pc, ox, oy, window=None):
    """Draw with the piece's (0, 0) at page (ox, oy). `window` = page rectangle to clip to."""
    pt = lambda p: (ox + p[0], oy - p[1])

    def stroke(pts, style):
        pts = [pt(p) for p in pts]
        if window is None:
            svg.path(pts, style)
            return
        g = LineString(pts).intersection(window)
        for part in getattr(g, "geoms", [g]):
            if part.geom_type == "LineString" and part.length > 0.05:
                svg.path(list(part.coords), style)

    for r in rings(pc.stitch) if pc.stitch else ():
        stroke(r, "stitch")
    for r in rings(pc.cut):
        stroke(r, "cut")
    for style, pts in pc.lines:
        stroke(pts, style)
        if style == "grain":
            for a, b in ((pts[0], pts[1]), (pts[1], pts[0])):
                d = math.dist(a, b)
                ux, uy = (b[0] - a[0]) / d, (b[1] - a[1]) / d
                for s in (1, -1):
                    stroke([a, (a[0] + ux * 2.6 - s * uy * 1.2, a[1] + uy * 2.6 + s * ux * 1.2)], "grain")

    def text(x, y, size, ang, s, bold=False):
        q = pt((x, y))
        half = 0.27 * size * len(s)      # keep a label only on tiles that hold all of it
        c, sn = abs(math.cos(math.radians(ang))), abs(math.sin(math.radians(ang)))
        b = box(q[0] - half * c - size, q[1] - half * sn - size, q[0] + half * c + size, q[1] + half * sn + size)
        if window is None or window.buffer(1).contains(b):
            svg.text(q[0], q[1], size, s, -ang, bold=bold)
    for x, y, size, ang, s in pc.texts:
        text(x, y, size, ang, s)
    if pc.label_at:
        x, y, ang = pc.label_at
        z = pc.label_size
        text(x, y, z * 1.15, ang, pc.title, bold=True)
        for i, s in enumerate(pc.notes, 1):
            text(x, y - i * z * 1.45, z * 0.9, ang, s)


def frame(svg, P, title, page, pages):
    g = P["page"]
    svg.text(g["margin_x"], 10.5, 3.2, f"Robot glove, right hand  |  {title}", anchor="start", bold=True)
    svg.text(g["width"] - g["margin_x"], 10.5, 3, f"page {page} of {pages}", anchor="end")
    y = g["height"] - 9.5
    x = g["margin_x"]
    for i in range(6):
        svg.path([(x + 10 * i, y - (2.4 if i in (0, 5) else 1.4)), (x + 10 * i, y)], "frame")
    svg.path([(x, y), (x + 50, y)], "frame")
    svg.text(x + 53, y, 2.8, "must measure 50 mm. Print at 100 % / actual size, never fit to page.", anchor="start")


def diamond(svg, x, y, label, window):
    r = 4
    for tri in ([(x, y - r), (x, y), (x - r, y)], [(x, y + r), (x, y), (x + r, y)]):
        svg.fill(tri)
    svg.path([(x, y - r), (x + r, y), (x, y + r), (x - r, y), (x, y - r)], "frame")
    svg.text(x + (6 if x < window.centroid.x else -6), y - 2, 3, label, bold=True)


def cover(P, facts, pages):
    g = P["page"]
    s = Sheet(g["width"], g["height"], "calibration and sewing card")
    frame(s, P, "calibration and sewing card", 1, pages)
    x0, y0 = 20, 24
    s.text(x0, y0 - 5, 3.6, "CHECK THE PRINT FIRST: both rulers must read 100 mm (within 0.5 mm)", anchor="start", bold=True)
    s.path([(x0, y0), (x0 + 100, y0)], "frame")
    s.path([(x0, y0), (x0, y0 + 100)], "frame")
    for i in range(101):
        n = 5 if i % 10 == 0 else 3.4 if i % 5 == 0 else 2
        s.path([(x0 + i, y0), (x0 + i, y0 + n)], "frame")
        s.path([(x0, y0 + i), (x0 + n, y0 + i)], "frame")
        if i % 10 == 0 and i:
            s.text(x0 + i, y0 + 8.4, 2.8, str(i))
            s.text(x0 + 7.4, y0 + i + 1, 2.8, str(i))
    s.path([(x0 + 22, y0 + 22), (x0 + 72, y0 + 22), (x0 + 72, y0 + 72), (x0 + 22, y0 + 72)], "frame", close=True)
    s.text(x0 + 47, y0 + 46, 3.2, "50 x 50 mm")
    s.text(x0 + 47, y0 + 51, 2.6, "diagonals must be equal (70.7)")
    kx, ky = x0 + 112, y0 + 6
    s.text(kx, ky, 3.4, "LINES", anchor="start", bold=True)
    for i, (st, lab) in enumerate((("cut", "cut line"), ("stitch", "stitch line"), ("fold", "fold, do not cut"),
                                   ("grain", "greatest stretch"), ("faint", "reference line"))):
        s.path([(kx, ky + 6 + 6 * i), (kx + 16, ky + 6 + 6 * i)], st)
        s.text(kx + 19, ky + 7 + 6 * i, 2.8, lab, anchor="start")
    s.text(kx, ky + 42, 2.8, "one mark = palm-side seam", anchor="start")
    s.text(kx, ky + 47, 2.8, "two marks = back-side seam", anchor="start")
    s.text(kx, ky + 52, 2.8, "W1 W2 W3 = finger webs", anchor="start")
    s.text(kx, ky + 57, 2.8, "A B C D = thumb to hole", anchor="start")
    y = y0 + 112
    s.text(x0, y, 3.6, "SEWING ORDER (full guide in README.md)", anchor="start", bold=True)
    for i, t in enumerate(facts["steps"]):
        s.text(x0, y + 6.4 + 5.3 * i, 2.85, t, anchor="start")
    return s


def layout(P, groups):
    """Shelf-pack pieces on Letter pages. A piece too large for one page gets tiled."""
    g = P["page"]
    W, H = g["width"] - 2 * g["margin_x"], g["height"] - g["margin_top"] - g["margin_bottom"]
    pages = []       # (title, [(piece, ox, oy)], tile info or None)
    for title, pcs in groups:
        cur, x, y, shelf = [], 0, 0, 0
        for pc in pcs:
            if pc is None:                       # start a new row
                x, y, shelf = 0, y + shelf + 3, 0
                continue
            b = extent(pc)
            w, h = b[2] - b[0], b[3] - b[1]
            if w > W or h > H:
                if cur:
                    pages.append((title, cur, None))
                    cur, x, y, shelf = [], 0, 0, 0
                ov = g["overlap"]
                nx = 1 if w <= W else math.ceil((w - ov) / (W - ov))
                ny = 1 if h <= H else math.ceil((h - ov) / (H - ov))
                tw, tht = nx * W - (nx - 1) * ov, ny * H - (ny - 1) * ov
                # slide sideways if there is room: a join on the fold would run along the wrist dart
                side = (tw - w) / 2 - min(14, (tw - w) / 2)
                for r in range(ny):
                    for c in range(nx):
                        ox = g["margin_x"] - c * (W - ov) + side - b[0]
                        oy = g["margin_top"] - r * (H - ov) + (tht - h) / 2 + b[3]
                        pages.append((title, [(pc, ox, oy)], (r, c, ny, nx)))
                continue
            if x + w > W:
                x, y, shelf = 0, y + shelf + 3, 0
            if y + h > H:
                pages.append((title, cur, None))
                cur, x, y, shelf = [], 0, 0, 0
            cur.append((pc, g["margin_x"] + x - b[0], g["margin_top"] + y + b[3]))
            x, shelf = x + w + 3, max(shelf, h)
        if cur:
            pages.append((title, cur, None))
    return pages


def extent(pc):
    b = list(pc.cut.bounds)
    if getattr(pc, "outside_label", False):
        b[1] = min(b[1], pc.label_at[1] - 12)
        b[3] += 1
    return b


def tile_marks(svg, P, info):
    g = P["page"]
    r, c, ny, nx = info
    x0, x1 = g["margin_x"], g["width"] - g["margin_x"]
    y0, y1 = g["margin_top"], g["height"] - g["margin_bottom"]
    ov = g["overlap"]
    win = box(x0, y0, x1, y1)
    name = lambda r, c: f"{'ABCDEF'[r]}{c + 1}"
    svg.text(g["width"] / 2 + 38, 10.5, 3, f"tile {name(r, c)}", bold=True)
    # the shared line runs down the middle of the overlap; diamonds sit on it
    if c > 0:
        svg.path([(x0 + ov / 2, y0), (x0 + ov / 2, y1)], "tile")
        for i, f in enumerate((0.03, 0.9)):
            diamond(svg, x0 + ov / 2, y0 + f * (y1 - y0), f"{name(r, c - 1)}-{name(r, c)}{'ab'[i]}", win)
    if c < nx - 1:
        svg.path([(x1 - ov / 2, y0), (x1 - ov / 2, y1)], "tile")
        for i, f in enumerate((0.03, 0.9)):
            diamond(svg, x1 - ov / 2, y0 + f * (y1 - y0), f"{name(r, c)}-{name(r, c + 1)}{'ab'[i]}", win)
    if r > 0:
        svg.path([(x0, y0 + ov / 2), (x1, y0 + ov / 2)], "tile")
        for i, f in enumerate((0.12, 0.88)):
            diamond(svg, x0 + f * (x1 - x0), y0 + ov / 2, f"{name(r - 1, c)}-{name(r, c)}{'cd'[i]}", win)
    if r < ny - 1:
        svg.path([(x0, y1 - ov / 2), (x1, y1 - ov / 2)], "tile")
        for i, f in enumerate((0.12, 0.88)):
            diamond(svg, x0 + f * (x1 - x0), y1 - ov / 2, f"{name(r, c)}-{name(r + 1, c)}{'cd'[i]}", win)
    return win


# ---------------------------------------------------------------- checks and report

def demands(P, fingers, info):
    """Stretch the cloth has to supply, from geometry only. Compare with a measured swatch."""
    H, mf, sc = P["hand"], P["max_flex"], P["fit"]["girth_scale"]
    out = {}
    worst = 0
    for n in FINGERS:
        q = P["fingers"][n]
        e = info["edges"]["back", n, "inner" if n != "index" else "outer"]
        have = fingers[n].S + fingers[n].curl_shift(fingers[n].S, P)
        need = fingers[n].S + math.radians(mf["pip_deg"] + mf["dip_deg"]) * q["diameter"] / 2
        worst = max(worst, need / have - 1)
    out["length_finger_pct"] = 100 * worst
    q = P["fingers"]["middle"]
    back = H["hand_length"] + fingers["middle"].curl_shift(q["exposed_length"], P)
    need = H["hand_length"] + math.radians(mf["mcp_deg"]) * H["palm_depth_mcp"] / 2 + \
        math.radians(mf["pip_deg"] + mf["dip_deg"]) * q["diameter"] / 2
    out["length_wrist_to_tip_pct"] = 100 * (need / back - 1)
    out["width_worn_pct"] = 100 * (1 / sc - 1)
    # donning: palm plus the thumb lying against it must pass the first closed ring of the glove
    a, b, d = H["palm_width_mcp"] / 2, H["palm_depth_mcp"] / 2, P["thumb"]["diameter"]
    palm = affinity.scale(Point(0, 0).buffer(1, 64), a, b)
    hull = palm.union(Point(a * 0.75, b + d / 2 - 3).buffer(d / 2)).convex_hull
    ring = 2 * info["half_girth"](P["cuff"]["opening_top_y"])
    out["donning_girth_thumb_folded_mm"] = hull.length
    out["donning_ring_mm"] = ring
    out["width_donning_pct"] = max(0.0, 100 * (hull.length / ring - 1))
    out["width_donning_palm_only_pct"] = max(0.0, 100 * (ellipse_girth(2 * a, 2 * b) / ring - 1))
    return out


def seam_table(P, fingers, info, thumb, four):
    rows = []
    E, U = info["edges"], info["ubend"]
    for i, (a, b) in enumerate(info["webs"], 1):
        for sd in ("palm", "back"):
            t = plen(E[sd, a, "outer"]) + plen(U[sd, a, b]) + plen(E[sd, b, "inner"])
            f = plen(four[i - 1].palm if sd == "palm" else four[i - 1].back)
            rows.append((f"fourchette {i} ({a}/{b}), {sd} edge", t, f, 0))
    hp = info["hole"]
    rows.append(("thumb base to thumb hole", hp.exterior.length, plen(thumb["base"]), 0))
    for n in FINGERS:
        rows.append((f"{n} fingertip, palm to back", plen(info["tips"]["palm", n]), plen(info["tips"]["back", n]), 0))
    ot = P["cuff"]["opening_top_y"]
    side = plen([p for p in info["ulnar"] if p[1] >= ot])
    pl, bl = plen(E["palm", "little", "outer"]) + side, plen(E["back", "little", "outer"]) + side
    rows.append(("little-finger side seam, back eased onto palm", pl, bl, 1))
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    here = Path(__file__).resolve().parent
    ap.add_argument("input", nargs="?", default=here / "hand_input.json")
    ap.add_argument("--out", default=here / "out")
    args = ap.parse_args()
    P = load(args.input)
    out = Path(args.out)

    sc = P["fit"]["girth_scale"]
    fingers = {n: Finger(n, P, sc) for n in FINGERS}
    H = P["hand"]
    half_palm = sc * (ellipse_girth(H["palm_width_mcp"], H["palm_depth_mcp"]) + math.pi * P["fabric"]["thickness_mm"]) / 2
    h_web, gap = solve_fourchette_width(P, fingers, half_palm)
    for f in fingers.values():
        f.h0 = h_web
        if not 7 <= f.f0:
            fail(f"{f.name} panel would be only {f.f0:.1f} mm wide")
    trank, info = draft_trank(P, fingers, h_web, gap)
    th = info["thumb"]
    thumb = thumb_piece(P, th)
    four = [fourchette_piece(P, fingers, info, i) for i in (1, 2, 3)]
    tests, tf = [], P["fit"]["test_finger"]
    for i, s in enumerate(P["fit"]["test_girth_scales"]):
        tests += test_finger_pieces(P, s, f"{i + 1}", h_web / fingers[tf].C0)[0] + [None]
    tests[-1] = swatch_piece()                   # beside the last size

    rows = seam_table(P, fingers, info, th, four)
    for name, a, b, eased in rows:
        if not eased and abs(a - b) > 0.3:
            fail(f"internal: seam '{name}' does not match ({a:.2f} vs {b:.2f} mm)")
        if eased and b / a - 1 > 0.12:
            fail(f"seam '{name}' needs {100 * (b / a - 1):.0f} % ease: reduce the curl")
    dem = demands(P, fingers, info)

    groups = [(f"test {tf} finger, sew this first", tests), ("trank", [trank]),
              ("fourchettes and thumb", four + [thumb])]
    pages = layout(P, groups)
    n = len(pages) + 1
    letters = [p for p, (t, _, _) in enumerate(pages, 2) if t == "trank"]
    facts = {"steps": [
        f"1  Pages 2 to {letters[0] - 1}: measure the swatches, then sew test fingers T-1, T-2, T-3 in each cloth.",
        "2  Put the winning size in fit.girth_scale, regenerate, print again. Then cut the trank from scrap of the same cloth.",
        f"3  Tape the trank tiles (pages {letters[0]} to {letters[-1]}): trim one sheet on the grey dashed line, match the diamonds.",
        "4  Transfer all marks with chalk or pen. Never snip notches: the seam allowance is only "
        f"{P['sewing']['seam_allowance']:g} mm.",
        "5  Sew the wrist dart (below the thumb, on the fold side).",
        "6  Thumb: sew its long edge and round tip shut, then set it in the hole. Seam at A, then B, C, D.",
        "7  Fourchettes: pin W to W on the palm slit, sew from the web to each fingertip. Repeat on the back slit.",
        "8  Fold the trank on the fold line. Close each fingertip from fourchette point to fourchette point.",
        "9  Sew the little-finger side from its tip down to the 'close from here up' mark, easing the back onto the palm.",
        "10 Below the mark: turn the palm edge under, keep the underlap behind it, add flat hooks or thin snaps. Hem last.",
        "11 Try it on the unpowered hand. Mark tight and loose spots, correct the numbers, make the next one.",
    ]}

    (out / "pages").mkdir(parents=True, exist_ok=True)
    for old in (out / "pages").glob("letter_*.svg"):
        old.unlink()
    svgs = [cover(P, facts, n)]
    for i, (title, items, tile) in enumerate(pages, 2):
        s = Sheet(P["page"]["width"], P["page"]["height"], title)
        frame(s, P, title, i, n)
        win = tile_marks(s, P, tile) if tile else None
        for pc, ox, oy in items:
            draw_piece(s, pc, ox, oy, win)
        svgs.append(s)
    doc = pymupdf.open()
    for i, s in enumerate(svgs, 1):
        s.write_svg(out / "pages" / f"letter_{i:02d}.svg")
        s.add_to_pdf(doc)
    doc.set_metadata({"title": "Robot glove templates, right hand, 1:1 Letter"})
    doc.save(out / "glove_letter.pdf", deflate=True, garbage=3, no_new_id=True)

    # one untiled sheet for a plotter, cutter or projector
    allp = [trank] + four + [thumb]
    x, items, top = 10, [], max(extent(p)[3] - extent(p)[1] for p in allp)
    b = extent(trank)
    items.append((trank, x - b[0], 22 + b[3]))
    x += b[2] - b[0] + 10
    y, wmax = 22, 0
    for p in four + [thumb]:
        b = extent(p)
        if y + b[3] - b[1] > 22 + top + 25:
            x, y, wmax = x + wmax + 8, 22, 0
        items.append((p, x - b[0], y + b[3]))
        y += b[3] - b[1] + 5
        wmax = max(wmax, b[2] - b[0])
    full = Sheet(round(x + wmax + 10, 1), round(top + 60, 1), "full pattern, untiled")
    full.text(10, 11, 4, "Robot glove, right hand, all pieces at 1:1 (1 unit = 1 mm)", anchor="start", bold=True)
    full.path([(10, 16), (110, 16)], "frame")
    for i in range(11):
        full.path([(10 + 10 * i, 14), (10 + 10 * i, 16)], "frame")
    full.text(113, 16, 3, "100 mm", anchor="start")
    for p, ox, oy in items:
        draw_piece(full, p, ox, oy)
    full.write_svg(out / "full_pattern.svg")
    with pymupdf.open() as d:
        full.add_to_pdf(d)
        d[0].get_pixmap(dpi=110).save(out / "full_pattern.png")

    write_report(P, out, fingers, h_web, info, th, rows, dem, n)
    print((out / "report.txt").read_text())


def write_report(P, out, fingers, h_web, info, th, rows, dem, n):
    fab = P["fabric"]
    L = ["Glove pattern report (generated by make_glove.py, all lengths in mm)", "",
         f"Girth scale {P['fit']['girth_scale']}, cloth {fab['name']}, {fab['thickness_mm']} mm thick, "
         f"{n} Letter pages", "", "Finished girths"]
    L.append(f"  palm at knuckles {2 * info['Hp']:.1f}, wrist {2 * info['Hw']:.1f}, fourchette width at web {h_web:.1f}")
    for f in fingers.values():
        L.append(f"  {f.name:<7} girth {f.C0:5.1f} = 2 x {f.f0:.1f} panel + {f.sides} x {f.h0:.1f} fourchette, "
                 f"web to tip over the surface {f.S:.1f}, {100 * f.tip_shortage():.0f} % short in girth at the tip")
    L.append(f"  thumb   girth {2 * math.pi * th['r0']:.1f} at the palm, {2 * math.pi * th['r1']:.1f} at the tip, "
             f"hole {info['hole'].exterior.length:.1f} around")
    L += ["", "Seam lengths: first piece, second piece, difference"]
    for name, a, b, eased in rows:
        L.append(f"  {name:<48} {a:7.2f} {b:7.2f} {b - a:+6.2f}" + (f"  = {100 * (b / a - 1):.1f} % ease" if eased else ""))
    L += ["", "Clearances on the trank"]
    L += [f"  {k:<34} {v:5.1f}" for k, v in info["clear"].items()]
    L += [f"  wrist dart ends {info['dart_top']:.0f} above the wrist line"]
    L += ["", "Stretch the cloth must supply (geometry only, no fabric data assumed)"]
    lines = [("along the finger, full bend, finger only", "length_finger_pct", "measured_stretch_length_pct"),
             ("along the finger, full bend, wrist to tip", "length_wrist_to_tip_pct", "measured_stretch_length_pct"),
             ("around the hand, worn", "width_worn_pct", "measured_stretch_width_pct"),
             ("around the hand, putting on, palm only", "width_donning_palm_only_pct", "measured_stretch_width_pct"),
             ("around the hand, putting on, thumb folded", "width_donning_pct", "measured_stretch_width_pct")]
    for lab, key, meas in lines:
        m = fab[meas]
        verdict = "NOT CHECKED, swatch not measured" if m is None else \
            f"swatch {m:.0f} %: " + ("ok" if m >= dem[key] * 1.25 else "TOO TIGHT, want 1.25 x the need")
        L.append(f"  {lab:<44} {dem[key]:5.1f} %   {verdict}")
    r = fab["measured_recovery_pct"]
    L.append("  recovery: " + ("NOT CHECKED" if r is None else f"{r:.0f} %, " + ("ok" if r >= 90 else "LOW, will bag at the joints")))
    L += [f"  (putting on: {dem['donning_girth_thumb_folded_mm']:.0f} around palm + folded thumb through a "
          f"{dem['donning_ring_mm']:.0f} ring above the opening)", ""]
    (out / "report.txt").write_text("\n".join(L))


if __name__ == "__main__":
    main()
