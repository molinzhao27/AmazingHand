"""Draw hand_assembly.pdf. Run from cad/personal with the project's Python.

    python hardware/build_guide/guide.py
"""

import sys
import json

import numpy as np

import model as m
from page import BOLD, CURL, H, INK, M, MM, REG, RETURN, SOFT, SPREAD, W, Cut, Guide
from render import View

PDF = m.HERE / "hand_assembly.pdf"
WHITE, PALM, BASE, STEEL = "#f7f6f2", "#a9bbc4", "#dbe4e5", "#59646b"
GROUP = {"frame": "palm", "carrier": "base", "link": "link", "steel": "steel", "pin": "steel"}
NAME = {"index": "Index", "middle": "Middle", "ring": "Ring", "little": "Little", "thumb": "Thumb"}
# Wrist port tags count from the palm side to the back, as on the wrist fitting.
TAGS = {"thumb_side": "T1", "index_side": "T2", "index_flex": "T3", "middle_side": "T4", "thumb_flex": "T5",
        "little_side": "L1", "ring_side": "L2", "little_flex": "L3", "ring_flex": "L4", "middle_flex": "L5"}
STRAIGHT = m.pose(**m.STRAIGHT)
unit = lambda v: np.asarray(v, float) / np.linalg.norm(v)


def motion(key):
    n, kind = key.split("_")
    return f"{NAME[n]} " + ("curl" if kind == "flex" else "opposition" if n == "thumb" else "spread")


def tone(part):
    return GROUP[m.PARTS[part]["group"]]


def put(view, part, by=(0, 0, 0), pose=None, color=None):
    a = m.placed(part, pose)
    a.apply_translation(np.asarray(by, float))
    view.add(a, color or tone(part))
    return np.asarray(by, float)


def centre(part, pose=None):
    p = np.array(m.PARTS[part]["center_mm"])
    return p if pose is None else m.move(p, m.K.transforms(pose)[m.PARTS[part]["bone"]])


def line_color(key):
    return CURL if key.endswith("flex") else SPREAD


# ------------------------------------------------------------------ 1
def cover(g):
    g.page(None)
    g.text(M, H - M - 25, "Right hand, ten motions", 27, BOLD)
    g.text(M, H - M - 45, "Hand assembly guide for the slim 199 mm build", 13, color=SOFT)

    v = View((0, 0, 1))
    for part in m.PARTS:
        put(v, part, pose=STRAIGHT)
    for key in TAGS:
        v.tube(m.route(key, STRAIGHT), "curl" if key.endswith("flex") else "spread", 1.0)
    png = v.png("cover", dpi_mm=11)
    s = 2.56
    x0 = W - M - (png[1][2] - png[1][0]) * s
    y0 = 128
    f = g.picture(v, png, x0, y0, s)
    tip = f((-5.636, 198.242, 0))
    base = f((-5.636, 0, 0))
    xd = x0 - 9
    for q in (tip, base):
        g.line([(q[0] if q is tip else f((34, 0, 0))[0], q[1]), (xd - 4, q[1])], SOFT, 0.4)
    g.dim((xd, base[1]), (xd, tip[1]), "199 mm, wrist crease to covered middle fingertip")
    for n in m.DIGITS:
        t = m.K.points(STRAIGHT)[n][-1]
        q = f(t + ([0, 5, 0] if n != "thumb" else [3, 6, 0]))
        g.text(q[0], q[1] if n != "middle" else q[1] - 2, NAME[n], 9, BOLD, align="c")
    g.text((f((20, 0, 0))[0] + f((-20, 0, 0))[0]) / 2, y0 - 9, "Palm side. Lines are drawn to their end stops.", 8.2, color=SOFT, align="c")

    w = x0 - M - 32
    y = g.panel(M, H - 116, w, "Unpowered build", [
        "Every pull in this guide is made by hand. No drive is fitted at any step.",
        "The design has been checked in CAD. It has not been printed, assembled or pulled."])
    y = g.head(M, y - 18, "Ten motions")
    lim = {n: m.K.interfaces[n]["limits"][1] for n in m.DIGITS}
    y = g.table(M, y, [50, 40, w - 90], [["Digit", "Curl", "Sideways"]] + [
        [NAME[n], "yes", f"spread, {lim[n]:g}°" if n != "thumb" else f"opposition, {lim[n]:g}°"] for n in m.DIGITS])
    y = g.head(M, y - 20, "Line colours")
    for color, a, b in ((CURL, "Curl line", "bends the digit"), (SPREAD, "Spread line", "swings it outward"),
                        (RETURN, "Elastic", "brings it back")):
        g.line([(M + 2, y - 7), (M + 24, y - 7)], color, 3)
        g.text(M + 31, y - 10, a, 9.2, BOLD)
        g.text(M + 31, y - 21, b, 8.8, color=SOFT)
        y -= 27
    y = g.head(M, y - 10, "Build order")
    order = [("Parts, tools and fit test", 2), ("Index links on the bench", 3), ("Index lines and elastic", 4),
             ("Index knuckle pivot", 5), ("Palm and thumb hinge", "6, 7"), ("Four fingers", 6), ("Finish the thumb", 7), ("Wrist and curl lines", 8),
             ("Hand checks and white skin", 9)]
    for i, (s_, p) in enumerate(order, 1):
        g.text(M + 11, y - 9, str(i), 9.5, BOLD, align="r")
        g.text(M + 18, y - 9, s_, 9.3)
        g.text(M + w - 2, y - 9, f"p {p}", 8.6, color=SOFT, align="r")
        y -= 14.6


# ------------------------------------------------------------------ 2
def outline(part, u, v, at, s):
    """Projected outline of a STEP solid, for the actual-size drawings."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union

    mesh = m.meshes()[part]
    p = np.column_stack([mesh.vertices @ u, mesh.vertices @ v])
    p -= (p.min(0) + p.max(0)) / 2
    tri = [Polygon(t).buffer(0.004) for t in p[mesh.faces] if abs(np.linalg.det(t[1:] - t[0])) > 1e-6]
    q = unary_union(tri).simplify(0.01)
    put_ = lambda r: np.array(r.coords) * s + at
    return put_(q.exterior), [put_(h) for h in q.interiors if abs(Polygon(h).area) > 0.3]


COUNTS = [  # part, index trial, whole hand, use
    ("Steel dowel, smooth, Ø2 x 10", 0, 3, "Little pivot, little middle and end joints"),
    ("Steel dowel, smooth, Ø2 x 12", 4, 13, "Three pivots and ten finger or thumb joints"),
    ("Steel dowel, smooth, Ø2 x 14", 0, 2, "Middle and ring first joints"),
    ("Steel dowel, smooth, Ø3 x 10", 0, 1, "Thumb hinge"),
    ("M2 x 4 set screw, cup point", 4, 19, "14 link clamps, 4 return clamps, 1 thumb clamp"),
    ("M2 x 5 set screw, cup point", 1, 4, "Play screws"),
    ("M2 x 16 cap screw", 0, 2, "Thumb base"),
    ("M2 plain nut, 4 mm across flats", 0, 2, "Thumb base"),
    ("Line end, 3.2 mm across at most", 2, 10, "Knot, crimp or knotted washer"),
    ("Braided line, 0.5 mm", 2, 10, "Five curl, four spread, one opposition"),
    ("Digit elastic, 1.0 mm trial size", 1, 5, "Straightens each digit. 1.2 mm at most"),
    ("Return cord, 1.0 mm trial", 1, 4, "Spread return, about 60 mm each"),
    ("Thumb return elastic, 1.2 mm", 0, 1, "About 80 mm"),
]


def parts(g):
    g.page("Parts and tools", "Select the standard parts first. The printed holes are fitted to them.")
    y = g.table(M, H - 92, [172, 56, 62, 236], [["Standard part, mm", "Index trial", "Whole hand", "Use"]] + [
        [a, b or "", c, d] for a, b, c, d in COUNTS], size=8.8, align="lccl", pad=2.7)

    # Actual size, from the solids
    y -= 16
    y = g.head(M, y, "Metal parts at actual size")
    F = m.SPEC["thumb"].frame
    x3, y3, z3 = F[:3, :3].T
    jx, jy, jz = m.JOINT[:3, :3].T
    ix, iy, iz = m.SPEC["index"].frame[:3, :3].T
    shots = [("little_pivot_pin", m.SPEC["little"].frame[:3, 2], m.SPEC["little"].frame[:3, 1], "Ø2 x 10"),
             ("index_pivot_pin", iz, iy, "Ø2 x 12"),
             ("middle_pin0", m.SPEC["middle"].frame[:3, 0], m.SPEC["middle"].frame[:3, 1], "Ø2 x 14"),
             ("thumb_hinge_pin", jx, jy, "Ø3 x 10"), ("index_return_clamp", iz, iy, "M2 x 4"),
             ("index_play_screw", iz, iy, "M2 x 5"), ("thumb_bolt0", z3, y3, "M2 x 16"), ("thumb_nut0", x3, y3, "M2 nut")]
    xs = np.array([25, 82, 145, 206, 257, 303, 362, 424]) + M
    for (part, u, v, s), cx in zip(shots, xs):
        ring, holes = outline(part, u, v, (cx, y - 12), MM)
        g.poly(ring, "#c9d0d3", holes, INK, 0.7)
        g.text(cx, y - 33, s, 8.4, align="c")
    a, b = M + 458, M + 458 + 20 * MM
    g.line([(a, y - 12), (b, y - 12)], INK, 0.9)
    for t in (a, b):
        g.line([(t, y - 16), (t, y - 8)], INK, 0.9)
    g.text((a + b) / 2, y - 33, "20 mm check", 8.4, align="c")
    y = g.para(M, y - 39, W - 2 * M, "Print at 100 percent. Threads are left out. The set screws are drawn at the pilot size.", 8.2, SOFT)

    top = y - 16
    half = (W - 2 * M - 18) / 2
    yl = g.head(M, top, "Printed parts, 21 pieces in PETG")
    yl = g.table(M, yl, [112, 26, half - 138], [
        ["Part", "Qty", "File in assembly/stl"], ["Palm with five hinge seats", 1, "palm_10"],
        ["Splay base", 4, "four *_splay_base files"], ["Finger link", 12, "three files per finger"],
        ["Thumb link", 2, "thumb_proximal, thumb_distal"], ["Thumb base", 1, "thumb_base"], ["Thumb carrier", 1, "thumb_carrier"]],
        size=8.4, align="lcl", pad=2.4)
    yl = g.para(M, yl - 6, half, "0.16 mm layers, 4 walls, 40 percent infill. The palm prints heel down with supports. "
                "The splay bases, the links and the carrier print without them.", 8.6)
    x2 = M + half + 18
    yr = g.head(x2, top, "Tools")
    yr = g.table(x2, yr, [112, half - 112], [
        ["Tool", "Use"], ["<b>0.9 mm hex, straight</b>", "Return clamps, 16 mm narrow reach"],
        ["Flat-ended 2.0 reamer", "Dowel press holes, no drill point"], ["2.2, 3.0 and 3.2 reamers", "Free fits and thumb hinge"],
        ["1.6 mm drill", "Clears the M2 holes"], ["1.8 mm flat punch", "Seats the pivot dowels"], ["Stepped drift, page 6", "Takes a pivot dowel out"],
        ["6 mm post", "Supports the lower plate"],
        ["1.5 hex, 4 mm socket", "Thumb screws and nuts"], ["Small spring scale", "Return cords and hand pulls"],
        ["Stiff leader, wire loop", "Lines and thumb elastic"]], size=8.4, pad=2.4)
    y = min(yl, yr) - 12
    g.panel(M, y, W - 2 * M, "Fit test before any finger", [
        "Print digits/bench/pin_fit_coupon.stl with the hand's own filament and settings. One to five notches mark 1.9 to 2.3 mm. "
        "Choose a firm push fit for the fork ears and a free turn for the tongue. CAD uses 2.0 and 2.2."])


# ------------------------------------------------------------------ 3
def exploded(g):
    g.page("Index links, exploded", "Back of the finger, seen from the thumb side. Build this finger first, off the hand.")
    F = m.SPEC["index"].frame
    x, y, z = F[:3, :3].T
    v = View(0.62 * x - 0.26 * y - 0.74 * z, up=y)
    flat = m.pose(index=[0, 10, 0, 0])
    v.add(m.cropped("palm_10", "index", (-13, -34, -12), (12, 8, 22)), "palm")
    gap = {"base": 21, "proximal": 41, "middle": 57, "distal": 73}
    for k, d in gap.items():
        put(v, "index_" + k, y * d, flat)
    owner = ("base", "proximal", "middle")
    axes = []
    for j, k in enumerate(owner):
        by = put(v, f"index_pin{j}", y * gap[k] - x * 24, flat)
        c = centre(f"index_pin{j}", flat) + y * gap[k]
        axes.append((c - x * 24, c - x * 5))
    for j, k in enumerate(("proximal", "middle", "distal")):
        by = put(v, f"index_link_clamp{j}", y * gap[k] - x * 15, flat)
        c = centre(f"index_link_clamp{j}", flat) + y * gap[k]
        axes.append((c - x * 15, c - x * 4))
    lift = {"pivot_pin": 27, "play_screw": 17, "return_clamp": 30}
    for k, d in lift.items():
        put(v, "index_" + k, z * d)
        c = centre("index_" + k)
        axes.append((c + z * d, c + z * 9))
    png = v.png("exploded", dpi_mm=15)
    s = 3.02
    f = g.picture(v, png, M + 26, 70, s)
    for a, b in axes:
        g.line([f(a), f(b)], SOFT, 0.55, (4, 2.5))

    T = lambda part, k, extra=0: f(centre("index_" + part, flat) + y * gap[k] + extra)
    left, right = M + 9, M + 26 + f.size[0] + 6
    for num, part, k in ((3, "distal", "distal"), (2, "middle", "middle"), (1, "proximal", "proximal")):
        t = T(part, k, x * 3 + z * 3)
        g.balloon((right, t[1] + 14), num, t)
    t = T("base", "base", x * 3 + z * 4 + y * 3)
    g.balloon((right, t[1] + 14), 4, t)
    t = f(centre("index_pivot_pin") - z * 6 - y * 13 - x * 2)
    g.balloon((left + 20, t[1] - 22), 5, t)
    for j, k in enumerate(owner):
        t = f(centre(f"index_pin{j}", flat) + y * gap[k] - x * 28)
        g.balloon((left, t[1] + 14), 6, t)
    for j, k in enumerate(("proximal", "middle", "distal")):
        t = f(centre(f"index_link_clamp{j}", flat) + y * gap[k] - x * 16)
        g.balloon((left, t[1] + 4), 7, t)
    for num, k, dy in ((8, "pivot_pin", 20), (9, "play_screw", -2), (10, "return_clamp", -24)):
        t = f(centre("index_" + k) + z * (lift[k] + 1))
        g.balloon((right + 12, t[1] + dy), num, t)

    x0 = M + 278
    w = W - M - x0
    yy = g.table(x0, H - 92, [26, w - 156, 28, 102], [["Key", "Part", "Qty", "Size, mm"], ["1", "Proximal link", 1, "46.1 pivot to pivot"],
        ["2", "Middle link", 1, "25.2 pivot to pivot"], ["3", "Distal link", 1, "24.6 to covered tip"], ["4", "Splay base", 1, "turns on key 8"],
        ["5", "Palm clevis", 1, "part of the palm"], ["6", "Joint dowel", 3, "Ø2 x 12"], ["7", "Link clamp", 3, "M2 x 4 cup"],
        ["8", "Pivot dowel", 1, "Ø2 x 12"], ["9", "Play screw", 1, "M2 x 5 cup"], ["10", "Return clamp", 1, "M2 x 4 cup"]],
        size=8.6, align="clcl", pad=2.6)
    yy = g.head(x0, yy - 18, "Build the links")
    yy, _ = g.steps(x0, yy, w, [
        "Ream the fork ears for a firm push fit on the dowel. Ream the tongues to 2.2 mm so they turn freely.",
        "Deburr every line mouth and the flat faces beside each tongue.",
        "Let one M2 screw cut the thread in each 1.6 mm clamp hole, once and slowly. Back it out clear of the elastic tunnel.",
        "Join base and links with the three dowels. Centre each dowel so both ends sit inside the ears.",
        "Move each joint by hand. It should turn freely. Correct a tight tongue before any elastic goes in."])
    yy = g.panel(x0, yy - 8, w, "Fit the first joint now", [
        "All finger dowels go in on the bench. On the finished hand the 14 mm middle dowel has 9.4 and 7.7 mm of room beside it."])
    g.panel(x0, yy - 12, w, "Try one index before the palm", [
        "The short foot in trials/stl/index_knuckle_foot.stl has the same index clevis. "
        "Clamp it on both sides at a desk edge with its three holes hanging clear. Pages 3 to 5 apply unchanged."], tint="#e8f0ef", bar=SPREAD)


# ------------------------------------------------------------------ 4
def lines(g):
    g.page("Index line and elastic", "Cut along the middle of the straight finger, back of the hand up. Pieces of one part join outside the cut.")
    F = m.SPEC["index"].frame
    pts = m.K.points(STRAIGHT)["index"]
    x = F[:3, 0]
    u = unit(pts[3] - pts[0])
    v = np.cross(x, u)
    s = 4.38
    cord, clamps = m.elastic("index", STRAIGHT["index"][1:])
    cord = m.move(np.column_stack([0 * cord[:, 0], cord]), F)
    clamps = m.move(np.column_stack([0 * clamps[:, 0], clamps]), F)
    curl = m.route("index_flex", STRAIGHT)
    y0 = H - 196

    def cut(ox, oy, k, window=None):
        with Cut(g, pts[0], u, v, ox, oy, k, window) as c:
            c.add("palm_10", PALM)
            c.add("index_base", BASE, STRAIGHT)
            for n in ("proximal", "middle", "distal"):
                c.add("index_" + n, WHITE, STRAIGHT)
            for i in range(3):
                c.add(f"index_pin{i}", STEEL, STRAIGHT)
            for n in ("pivot_pin", "play_screw"):
                c.add("index_" + n, STEEL)
            g.line(c.at(cord), RETURN, 0.42 * k)
            g.line(c.at(curl[3:]), CURL, 0.42 * k)
        return c

    ox = W - M - 95.4 * s
    c = cut(ox, y0, s, (-24.5, -16, 97, 16))
    piv = m.K.interfaces["index"]["pivot"]
    P = [c.at(np.array(piv))] + [c.at(p) for p in pts]
    yd = y0 + 62
    for a, b, t in zip(P[:-1], P[1:], ("12.4", "46.1", "25.2", "24.6")):
        g.dim((a[0], yd), (b[0], yd), t)
    for p in P:
        g.line([(p[0], yd + 5), (p[0], p[1])], SOFT, 0.4, (3, 2))
    g.text(P[0][0], yd + 9, "Spread axis", 8, color=SOFT, align="c")
    for p, t in zip(P[1:4], ("First joint", "Middle joint", "End joint")):
        g.text(p[0], yd + 9, t, 8, color=SOFT, align="c")
    g.text(P[4][0], yd + 9, "Covered tip", 8, color=SOFT, align="r")

    stop = c.at(curl[-1])
    knot = c.at(cord[0])
    marks = [("A", stop, (0, -30), CURL), ("B", c.at(clamps[2]), (12, 27), RETURN), ("C", c.at(clamps[1]), (0, 30), RETURN),
             ("D", c.at(clamps[0]), (0, 33), RETURN), ("E", knot, (-2, 36), RETURN)]
    for t, p, d, col in marks:
        g.balloon(np.add(p, d), t, p, col)
    a = c.at(curl[3]) + np.array([4, -21])
    g.arrow(a, a - np.array([44, 0]), CURL)
    g.text(a[0] - 44, a[1] - 13, "Curl line pulls to the wrist", 8.6, BOLD, CURL)
    e = np.array([c.uv((66, 0))[0], a[1]])
    g.arrow(e, e - np.array([44, 0]), RETURN)
    g.text(e[0] + 40, a[1] - 13, "Elastic pulls along the back and straightens the links", 8.6, BOLD, RETURN, "r")

    # details, all cut from the same solids
    top = y0 - 92
    g.head(M, top, "Where each end is held")
    ty = top - 24
    k, w, h = 9.6, 160, 128
    lab = [("A", CURL, "Curl line end"), ("B C D", RETURN, "Elastic under a link clamp"), ("E", RETURN, "Elastic knot in the base")]
    xs = [M, M + 183, M + 366]
    for (t, col, title), bx in zip(lab, xs):
        g.text(bx, ty - 9, t, 10.5, BOLD, col)
        g.text(bx + 8 + g.c.stringWidth(t, BOLD, 10.5), ty - 9, title, 9.2, BOLD)
    by = ty - 18 - h

    def window(cx, cy, bx):
        half = np.array([w, h]) / 2 / k
        return (cx - half[0], cy - half[1], cx + half[0], cy + half[1]), (bx + w / 2 - cx * k, by + h / 2 - cy * k)

    def frame(bx):
        g.c.setStrokeColor(g_color("#8b979d"))
        g.c.setLineWidth(0.6)
        g.c.rect(bx, by, w, h)

    loc = lambda p: (np.dot(np.subtract(p, pts[0]), u), np.dot(np.subtract(p, pts[0]), v))
    q = loc(curl[-1])
    win, o = window(q[0] - 1, q[1] + 1.5, xs[0])
    d = cut(*o, k, win)
    # the end stop is a bought or tied part, drawn at its size limit
    e = d.at(curl[-1])
    g.poly([e + np.array(t) * k for t in ((0, -1.6), (2.6, -1.6), (2.6, 1.6), (0, 1.6))], "#f1c99b", stroke=CURL, w=0.9)
    frame(xs[0])
    q = loc(cord[0])
    win, o = window(q[0] + 1, q[1] - 0.5, xs[2])
    d = cut(*o, k, win)
    e = d.at(cord[0])
    g.poly([e + np.array(t) * k for t in ((0, -1.3), (-2.2, -1.3), (-2.2, 1.3), (0, 1.3))], "#dcc6e4", stroke=RETURN, w=0.9)
    frame(xs[2])
    # across the link, through the clamp screw
    bone = m.LINKS["index"][0]
    L = m.K.world(STRAIGHT)[bone][:3, :3]
    bx = xs[1]
    with Cut(g, clamps[0], L[:, 0], L[:, 2], bx + w / 2, by + h / 2 + 27, k, (-9, -9.5, 9, 4.2)) as d:
        d.add("index_proximal", WHITE, STRAIGHT)
        d.add("index_link_clamp0", STEEL, STRAIGHT)
        g.c.setFillColor(g_color(RETURN))
        g.c.circle(*d.at(clamps[0]), 0.5 * k, stroke=0, fill=1)
        g.c.setFillColor(g_color(CURL))
        a_, b_ = curl[6], curl[7]  # the straight run inside the proximal link
        t = np.dot(clamps[0] - a_, L[:, 1]) / np.dot(b_ - a_, L[:, 1])
        g.c.circle(*d.at(a_ + t * (b_ - a_)), 0.25 * k, stroke=0, fill=1)
    g.text(bx + 5, by + h - 11, "Thumb side", 8, color=SOFT)
    frame(bx)
    for bx, t in zip(xs, ("The end stop bears on the wall beside the pocket. It may be 3.2 mm across.",
                          "Index, middle and thumb clamps face the thumb side. Ring and little clamps face the little side.",
                          "The knot bears on the wall. Keep it below the back surface.")):
        g.para(bx, by - 5, w, t, 8.6)

    y = by - 54
    cw = 252
    ya = g.head(M, y, "Elastic, tip first", RETURN)
    ya, n = g.steps(M, ya, cw, [
        "Feed the cord from the base pocket E through the three back tunnels until it stops in the blind hole in the distal link.",
        "Tighten clamp B. Draw the cord back until the end joint straightens, then tighten C.",
        "Repeat for the middle joint and clamp D.",
        "Tie the last span behind the wall at E. Keep the knot below the back surface."], size=9.4)
    yb = g.head(M + cw + 22, y, "Temporary curl line", CURL)
    yb, _ = g.steps(M + cw + 22, yb, cw, [
        "Thread the palm-side tunnels from fingertip to base. Seat the end stop in pocket A.",
        "Pull by hand. All three joints should close, then open when the line is eased.",
        "Adjust one clamp at a time. The planned rest bend is 28, 29 and 12° from the base with the line under tension.",
        "Take the curl line out again. The pivot dowel needs that space."], start=n, size=9.4)
    g.para(M, min(ya, yb) - 5, W - 2 * M, "Set each clamp just tight enough to hold. Cup points can cut the cord. The final cord grade and its tension are still open.", 8.6, SOFT)


def g_color(c):
    from reportlab.lib.colors import HexColor

    return HexColor(c)


# ------------------------------------------------------------------ 5
def pivot(g):
    g.page("Index knuckle pivot", "One dowel carries the spread motion. Two set screws reach in from the back of the hand.")
    F = m.SPEC["index"].frame
    x, y, z = F[:3, :3].T
    G = m.KNUCKLE["index"]
    o = np.array(m.K.interfaces["index"]["pivot"])
    k = 9.5
    top = H - 102
    curl, side, back = m.route("index_flex"), m.route("index_side"), m.return_cord("index")

    # 1. through the pivot
    g.text(M, top, "Through the pivot", 10.5, BOLD)
    ox, oy = M + 10.5 * k, top - 156
    with Cut(g, o, y, z, ox, oy, k, (-10.5, -9, 14, 13)) as c:
        c.add("palm_10", PALM)
        c.add("index_base", BASE)
        for n in ("pivot_pin", "play_screw"):
            c.add("index_" + n, STEEL)
        g.line(c.at(curl[2:]), CURL, 3.4)
    R = ox + 14 * k + 50
    lab = lambda uv, at, s, col=INK, al="l": g.label(at, s, c.uv(uv), col, al)
    zp = lambda q: np.dot(q, z) - np.dot(o, z)
    lab((0.3, 9.2), (R - 40, oy + 9.9 * k), "Pivot dowel\nØ2 x 12")
    lab((-3.1, 8.6), (M, oy + 13.2 * k), "Play screw M2 x 5")
    lab((2.0, G.zt + 1.2), (R - 40, oy + 5.2 * k), "Tongue, turns\nwith the finger")
    lab((3.7, -1.6), (R - 40, oy + 0.4 * k), "Lower plate\nround, fixed")
    g.label((ox + 6 * k, oy - 7.4 * k), "0.6 mm floor, 1.0 mm hole", c.uv((0.9, G.zl0 + 0.3)))
    g.text(M, oy - 8.6 * k, "Curl line, fitted last", 8.6, BOLD, CURL)

    # 2. through the return clamp
    x2 = M + 318
    g.text(x2, top, "Through the return clamp", 10.5, BOLD)
    ox2 = x2 + 108
    a = m.KNUCKLE["index"].k.arm
    with Cut(g, o + x * a, y, z, ox2, oy, k, (-10.5, -9, 10.6, 13)) as c2:
        for n, col in (("palm_10", PALM), ("index_base", BASE), ("index_return_clamp", STEEL)):
            c2.add(n, col)
        g.line(c2.at(back), RETURN, 8.6)
        kn = c2.at(back[-1])
        g.poly([kn + np.array(t) * k for t in ((0, -1.5), (2.4, -1.5), (2.4, 1.2), (0, 1.2))], "#dcc6e4", stroke=RETURN, w=0.9)
    cl = -7.1
    bed = c2.at(centre("index_return_clamp"))
    tip = bed[1] + 1.0 * k
    for lo, hi, r in ((0, 1, 0.75), (1, 13, 1.0)):
        g.poly([(bed[0] + sx * r * k, tip + t * k) for sx, t in ((-1, lo), (1, lo), (1, hi), (-1, hi))], None, stroke=CURL, w=0.9)
    g.label((x2 + 74, oy + 12.8 * k), "0.9 mm hex, straight driver\n2.0 mm across at most in the bore\n1.5 mm at most in the last 1 mm", (bed[0] + k, tip + 12.4 * k), CURL)
    g.dim((x2 - 2, bed[1] + 2.0 * k), (x2 - 2, bed[1] + 12.5 * k), "10.5 deep")
    g.label((bed[0], oy - 8.6 * k), "M2 x 4 pinches the cord", (bed[0], bed[1] - 1.2 * k), align="c")
    g.label((W - M, oy - 8.6 * k), "Cord knot", kn + np.array([1.2 * k, -1.3 * k]), RETURN, "r")
    g.text(ox2 + 3.2 * k, oy + 6.4 * k, "Base", 8.6, color=SOFT)

    # 3. from the palm
    top3 = oy - 112
    g.text(M, top3, "Line level, seen from the palm", 10.5, BOLD)
    k3 = 9.6
    ox3, oy3 = M + 140, top3 - 144
    with Cut(g, o - z * (G.r + 0.0), -x, y, ox3, oy3, k3, (-10, -11.8, 10, 11.4)) as c3:
        c3.add("palm_10", PALM)
        c3.add("index_base", BASE)
        g.line(c3.at(curl[2:]), CURL, 4)
        g.line(c3.at(side[2:]), SPREAD, 4)
        g.line(c3.at(np.vstack([back[0] - y * 4.6, back])), RETURN, 8)
        for p, col, fill in ((side[-1], SPREAD, "#b9dcd8"), (back[-1], RETURN, "#dcc6e4")):
            q = c3.at(p)
            g.poly([q + np.array(t) * k3 for t in ((-1.5, 0), (1.5, 0), (1.5, 2.3), (-1.5, 2.3))], fill, stroke=col, w=0.9)
    S, B, C = c3.at(side[-1]), c3.at(back[-1]), c3.at(curl[2])
    low = oy3 - 11.8 * k3
    sx = c3.at(side[2])[0]
    g.arrow((sx - 3, low - 2), (sx - 5, low - 24), SPREAD)
    g.text(sx + 5, low - 20, "Spread line to T2", 8.6, BOLD, SPREAD)
    g.arrow((C[0], low - 2), (C[0], low - 24), CURL)
    g.text(C[0] - 5, low - 20, "Curl to T3", 8.6, BOLD, CURL, "r")
    g.label((M, oy3 - 9.4 * k3), "Cord tail\n40 mm", c3.at(back[0] - y * 3.6), RETURN)
    g.text(M, oy3 + 9.8 * k3, "Little side", 8.2, color=SOFT)
    g.text(ox3 + 12.4 * k3, oy3 + 9.8 * k3, "Thumb side", 8.2, color=SOFT, align="c")
    # swing directions at the finger end, drawn as short arcs about the pivot
    r = 12.4 * k3
    arc = lambda t0, t1: [(ox3 + r * np.sin(t), oy3 + r * np.cos(t)) for t in np.linspace(np.radians(t0), np.radians(t1), 20)]
    p = arc(4, 21)
    g.line(p[:-2], SPREAD, 1.6)
    g.arrow(p[-3], p[-1], SPREAD)
    p = arc(-4, -21)
    g.line(p[:-2], RETURN, 1.6)
    g.arrow(p[-3], p[-1], RETURN)
    g.text(ox3 + 5.2 * k3, oy3 + 12.3 * k3, "12.5° out", 8.6, BOLD, SPREAD)
    g.text(ox3 - 5.2 * k3, oy3 + 12.3 * k3, "return", 8.6, BOLD, RETURN, "r")

    # steps
    xs, w = M + 288, W - 2 * M - 288
    yy = g.head(xs, top3 + 10, "Fit the finger")
    yy, _ = g.steps(xs, yy, w, [
        "Ream both clevis plates to 2.0 mm from the back and stop at 12.0 mm. A deeper cut removes the floor.",
        "Knot the spread line in the thumb-side pocket. Lead it back through the lug and the outer clevis hole.",
        "Knot the return cord in the other pocket. Lead it through the inner clevis hole and leave a 40 mm tail.",
        "Slide the base straight back until the tongue touches the wall. Leave the curl line out.",
        "Test the swing with a loose pin. It should stop at rest and again about 13° out.",
        "Rest the round lower plate on a 6 mm post, centred 1.5 mm toward the fingertip. Press the dowel in from the back. "
        "Stop at first contact with the floor.",
        "Turn the play screw until the finger stops rocking. Back off until it swings freely.",
        "Pull the cord tail to 2.5 to 3 N at rest. Tighten the return clamp just enough to hold it."], size=9.2, gap=4)
    g.panel(xs, yy - 4, w, "The short leg of an L key is too short", [
        "A typical 0.9 mm key has an 11 mm short leg and stops on the plastic. Use the long straight driver on page 2."], size=8.7)


# ------------------------------------------------------------------ 6
def palm(g):
    g.page("Palm and four fingers", "Each finished finger slides straight in from the front. Any order works.")
    v = View((0.35, 0.35, -0.85))
    put(v, "palm_10")
    ax = {n: m.SPEC[n].frame[:3, :3].T for n in m.FINGERS}
    out, up = 33, {"pivot_pin": 24, "play_screw": 15, "return_clamp": 15}
    for n in m.FINGERS:
        for part in m.PARTS:
            if not part.startswith(n):
                continue
            k = part.split("_", 1)[1]
            if k in up:
                put(v, part, ax[n][2] * up[k])
            else:
                put(v, part, ax[n][1] * out, STRAIGHT)
    png = v.png("palm", dpi_mm=11)
    s = 1.84
    x0, y0 = M + 26, H - 104 - (png[1][3] - png[1][1]) * s
    f = g.picture(v, png, x0, y0, s)
    for n in m.FINGERS:
        o = np.array(m.K.interfaces[n]["pivot"])
        a, b = o + ax[n][1] * 26, o + ax[n][1] * 10
        g.arrow(f(a), f(b), CURL, 1.8)
        g.text(*(np.array(f(m.K.points(STRAIGHT)[n][-1] + ax[n][1] * out)) + (0, 9)), NAME[n], 9, BOLD, align="c")
    xr = x0 + f.size[0] + 14
    ring = lambda k, d: f(centre("little_" + k) + ax["little"][2] * d)
    g.label((xr, ring("pivot_pin", 24)[1] + 20), "Pivot dowel", ring("pivot_pin", 28), INK)
    g.label((xr, ring("play_screw", 15)[1] - 4), "Play screw", ring("play_screw", 16), INK)
    t = ring("return_clamp", 15)
    g.label((xr, t[1] - 24), "Return clamp", t, INK)
    j = f(m.JOINT[:3, 3])
    g.label((M, j[1] + 56), "Thumb fork\npage 7", (j[0] - 5, j[1] + 13))
    g.label((xr, y0 + 10), "Ten line ports", f((24, 0, 0)))

    w = W - M - xr - 70
    x1 = xr + 74
    w = W - M - x1
    yy = g.head(x1, H - 92, "Bare palm")
    yy, n1 = g.steps(x1, yy, w, [
        "Clear the supports, all ten line holes and the 1.6 mm screw holes. Smooth every mouth.",
        "Ream each knuckle to its own depth below.",
        "Try all four bases without lines. Expect about 0.2 mm up and down and 0.3 mm sideways.",
        "Fit the thumb carrier and its hinge dowel now, steps 1 and 2 on page 7."], size=9.2)
    yy = g.head(x1, yy - 8, "Each finger")
    yy, _ = g.steps(x1, yy, w, [
        "Finish dowels, elastic and link clamps on the bench as on pages 3 and 4.",
        "Knot the spread line in the outer pocket and the return cord in the inner pocket.",
        "Slide in, press the dowel, set the play screw, then the cord and return clamp as on page 5.",
        "Lead the spread line to its port on page 8. Leave every curl line out."], start=n1, size=9.2)
    yy = g.panel(x1, yy - 6, w, "Outer pocket", [
        "Thumb side on index and middle.", "Little-finger side on ring and little."], tint="#e8f0ef", bar=SPREAD)
    g.panel(x1, yy - 12, w, "Taking a pivot dowel out", [
        "Move the curl line aside. Support the upper plate and push from the palm side with a stepped drift, tip Ø0.9&nbsp;x&nbsp;5.5, shank Ø1.8.",
        "Stop if the drift binds or bends."])

    y = y0 - 20
    y = g.head(M, y, "Pivot sizes by finger, mm")
    rows = [["Finger", "Pivot dowel", "Ream depth", "Dowel below plate when seated", "Return clamp depth", "Joint dowels from knuckle to tip"]]
    for n in m.FINGERS:
        a, c = m.AUDIT[n + "_pivot_pin"], m.AUDIT[n + "_return_clamp"]
        joints = ", ".join(f"{m.AUDIT[f'{n}_pin{i}']['length_mm']:g}" for i in range(3))
        rec = a["recess_when_seated_mm"]
        rows.append([NAME[n], f"Ø2 x {a['length_mm']:g}", f"{a['ream_depth_mm']:.1f}",
                     "level" if rec < 0.05 else f"{rec:.2f}", f"{c['bore_to_screw_mm']:g}", joints])
    y = g.table(M, y, [60, 74, 70, 118, 88, 116], rows, size=8.8, align="lccccc")
    g.panel(M, y - 12, W - 2 * M, "Two easy mistakes", [
        "Finish the three recessed dowels with the 1.8 mm punch. A flat press stops at the plate before they are home.",
        "Set the middle finger's three link clamps on the bench. The index finger blocks a straight driver there later."])


# ------------------------------------------------------------------ 7
def thumb(g):
    g.page("Thumb", "The carrier swings on one 3 mm dowel. The finished thumb bolts into it.")
    J = m.JOINT
    jx, jy, jz = J[:3, :3].T
    tx, ty, tz = m.SPEC["thumb"].frame[:3, :3].T
    v = View(0.62 * jx - 0.12 * jy - 0.75 * jz, up=jy)
    v.add(m.cropped("palm_10", "hand", (-60, -1, -30), (-12, 30, 20)), "palm")
    c = jy * 15
    f_ = c + ty * 20
    pos = {}
    for part, by in (("thumb_carrier", c), ("thumb_hinge_pin", -jx * 17), ("thumb_clamp_screw", c + jz * 14),
                     ("thumb_base", f_), ("thumb_proximal", f_), ("thumb_distal", f_), ("thumb_pin0", f_ - tx * 17),
                     ("thumb_pin1", f_ - tx * 17), ("thumb_link_clamp0", f_ - tx * 13), ("thumb_link_clamp1", f_ - tx * 13),
                     ("thumb_bolt0", c - tz * 21), ("thumb_bolt1", c - tz * 21), ("thumb_nut0", c + tz * 11), ("thumb_nut1", c + tz * 11)):
        put(v, part, by)
        pos[part] = centre(part) + by
    png = v.png("thumb", dpi_mm=14)
    s = 2.42
    x0, y0 = M + 34, H - 92 - (png[1][3] - png[1][1]) * s
    f = g.picture(v, png, x0, y0, s)
    for part, end in (("thumb_hinge_pin", centre("thumb_hinge_pin") - jx * 5.5), ("thumb_clamp_screw", centre("thumb_clamp_screw") + c + jz * 5)):
        g.line([f(pos[part]), f(end)], SOFT, 0.55, (4, 2.5))
    left, right = M + 8, x0 + f.size[0] + 12
    for num, part, d, side in ((1, "thumb_carrier", tx * 0 + jz * 6 + jy * 6, "r"), (3, "thumb_base", tz * 4 + ty * 1, "r"), (4, "thumb_proximal", tz * 5, "r"),
                               (5, "thumb_distal", tz * 4, "r")):
        t = f(pos[part] + d)
        g.balloon((right if num != 1 else left, t[1] + 10), num, t)
    for num, part in ((2, "thumb_hinge_pin"), (6, "thumb_pin0"), (6, "thumb_pin1"), (7, "thumb_link_clamp0"), (7, "thumb_link_clamp1")):
        t = f(pos[part])
        g.balloon((left, t[1] + (16 if num == 2 else 8)), num, t)
    t = f(pos["thumb_bolt1"])
    g.balloon((right + 4, t[1] + 20), 8, t)
    t = f(pos["thumb_nut0"])
    g.balloon((left, t[1] + 14), 9, t)
    t = f(pos["thumb_clamp_screw"])
    g.balloon((right, t[1] - 14), 10, t)

    x1 = M + 252
    w = W - M - x1
    yy = g.table(x1, H - 92, [26, 122, 28, w - 176], [["Key", "Part", "Qty", "Size, mm"], ["1", "Thumb carrier", 1, "swings 36°"], ["2", "Hinge dowel", 1, "Ø3 x 10"],
        ["3", "Thumb base", 1, "printed"], ["4", "Proximal link", 1, "printed"], ["5", "Distal link", 1, "printed"],
        ["6", "Joint dowel", 2, "Ø2 x 12"], ["7", "Link clamp", 2, "M2 x 4 cup"], ["8", "Cap screw", 2, "M2 x 16"],
        ["9", "Plain nut", 2, "M2"], ["10", "Thumb return clamp", 1, "M2 x 4 cup"]], size=8.6, align="clcl", pad=2.4)
    yy = g.head(x1, yy - 14, "Hinge, before the fingers")
    yy, n = g.steps(x1, yy, w, [
        "Ream the fork to 3.0 mm for a firm fit and the carrier tongue to 3.2 mm for a free fit.",
        "Slide the tongue into the fork. Press the dowel from the outer side with a clamp. "
        "Keep the inner jaw within 8 mm across. Only the press fit holds this dowel."], size=9)
    yy = g.head(x1, yy - 6, "Thumb, after the four fingers")
    yy, n = g.steps(x1, yy, w, [
        "Build links, elastic and clamps on the bench as for the index.",
        "Slide the base into the carrier. Fit both cap screws from the palm side and the nuts on the back. "
        "Only 0.2 mm of thread clears each nut. Mark both and check that they stay put.",
        "Lead the opposition line from the carrier pocket through the fixed eyelet to port T1. Knot it behind a washer.",
        "Push both elastic ends in from the rear, over the tongue and out of the back window. Use a wire loop at the inner "
        "hole, which has 10 mm of room behind it.",
        "Pull both ends evenly and tighten the clamp. Start near 2 N per strand."], start=n, size=9)

    # line figures
    top = min(y0, yy) - 12
    g.text(M, top - 8, "Lines from the palm side", 10.5, BOLD)
    v2 = View((0.25, 0.1, 0.9))
    v2.add(m.cropped("palm_10", "hand", (-60, -1, -30), (-12, 30, 20)), "palm")
    for part in ("thumb_carrier", "thumb_base", "thumb_hinge_pin", "thumb_bolt0", "thumb_bolt1", "thumb_nut0", "thumb_nut1"):
        put(v2, part)
    r1, r2 = m.route("thumb_side"), m.route("thumb_flex")
    for r, col in ((r1, "spread"), (r2, "curl")):
        r = r.copy()
        r[0] = r[0] - [0, 9, 0]
        v2.tube(r, col, 0.9)
    lo = 62
    s2 = (top - 16 - lo) / 74
    bx = v2.flat(centre("thumb_carrier"))
    b2 = v2.flat((-38, 31, 0))
    box = np.array([b2[0] - 31, b2[1] - 41, b2[0] + 28, b2[1] + 33])
    png2 = v2.png("thumb_lines", box=box, dpi_mm=14)
    f2 = g.picture(v2, png2, M, lo, s2)
    a = f2(m.route("thumb_side")[-1])
    r2 = m.route("thumb_flex")
    b = f2((r2[3] + r2[4]) / 2)
    g.label((M + f2.size[0] + 4, b[1] + 30), "Curl line, fitted last\nThrough the fixed eyelet\nand the carrier tube", b, CURL)
    g.label((M + f2.size[0] + 4, a[1] + 52), "Opposition line\nKnot in the open pocket", a, SPREAD)

    x3 = M + 296
    g.text(x3, top - 8, "Return elastic, cut along the hinge", 10.5, BOLD)
    e = m.thumb_elastic()[1]
    k = 5.7
    ox, oy = x3 + 66, top - 104
    with Cut(g, J[:3, 3] + jx * 0.70, jy, jz, ox, oy, k, (-11.5, -11, 29, 11.5)) as c1:
        c1.add("palm_10", PALM)
        for part, col in (("thumb_carrier", BASE), ("thumb_hinge_pin", STEEL), ("thumb_clamp_screw", STEEL)):
            c1.add(part, col)
        g.line(c1.at(e), RETURN, 6)
    g.label((x3, oy + 11.2 * k), "Loop around the web", c1.uv((-8.6, 5.6)), RETURN)
    g.label((ox + 11 * k, oy + 13.0 * k), "Clamp screw", c1.uv((14.5, 8.8)))
    g.label((ox + 21.5 * k, oy + 10.4 * k), "Tails", c1.uv((19.2, 5.9)), RETURN)
    g.label((x3, oy - 12.6 * k), "Hinge dowel", c1.uv((-0.6, -1.0)))


# ------------------------------------------------------------------ 8
def wrist(g):
    g.page("Wrist routing and curl lines", "Seen from the palm. Ten lines cross open air and leave through ten ports in the heel.")
    v = View((0, 0, 1))
    put(v, "palm_10")
    for part in m.PARTS:
        if part.endswith("_base") or part == "thumb_carrier":
            put(v, part)
    for key in TAGS:
        r = m.route(key)
        near = r[r[:, 1] < 95] if "thumb" not in key else r[:5]
        v.tube(near, "curl" if key.endswith("flex") else "spread", 1.1)
    box = v.bounds(1.5)
    png = v.png("wrist", box=box, dpi_mm=12)
    s = 3.1
    x0, y0 = M + 8, H - 100 - (box[3] - box[1]) * s
    f = g.picture(v, png, x0, y0, s)
    for key, tag in TAGS.items():
        r = m.route(key)
        i = 2 if key != "thumb_flex" else 2
        a, b = np.array(f(r[1])), np.array(f(r[2]))
        t = {"index_side": 0.80, "index_flex": 0.66, "middle_side": 0.62, "middle_flex": 0.62, "ring_flex": 0.60, "ring_side": 0.80,
             "little_flex": 0.62, "little_side": 0.72}.get(key)
        if t is None:
            continue
        g.balloon(a + t * (b - a), tag, None, line_color(key), 8.6)
    for key, d in (("thumb_side", (66, -34)), ("thumb_flex", (-34, 40))):
        a = np.array(f((m.route(key)[3] + m.route(key)[4]) / 2))
        g.balloon(a + d, TAGS[key], a, line_color(key), 8.6)

    # port face, drawn from the solid as seen from the wrist end
    x1 = M + 330
    w = W - M - x1
    g.text(x1, H - 100, "Ports, seen from the wrist end", 10.5, BOLD)
    k = w / 74
    ox, oy = x1 + w / 2, H - 112 - 17 * k - 6
    with Cut(g, (0, 1.0, 0), (1, 0, 0), (0, 0, 1), ox, oy, k, (-31, -16, 31, 16)) as c:
        c.add("palm_10", PALM, w=0.7)
    # u x v points to the wrist, so the drawing is not mirrored
    for key, tag in TAGS.items():
        px, pz = m.DATA["wrist_ports_xz_mm"][key]
        q = c.uv((px, pz))
        g.dot(q, line_color(key), 2.6)
        g.text(ox + (-30.5 if px < 0 else 30.5) * k, q[1] - 2.8, tag, 8, BOLD, line_color(key), "r" if px < 0 else "l")
    g.text(ox, oy + 9.4 * k, "Back of the hand", 8, color=INK, align="c")
    g.text(ox, oy - 11.4 * k, "Palm", 8, color=INK, align="c")
    g.text(x1, oy - 16 * k - 3, "Thumb side", 8, color=SOFT)
    g.text(W - M, oy - 16 * k - 3, "Little side", 8, color=SOFT, align="r")
    y = oy - 16 * k - 14
    rows = [["Port", "Line", "Port", "Line"]]
    inv = {t: k_ for k_, t in TAGS.items()}
    for i in range(5, 0, -1):
        rows.append([f"<b>T{i}</b>", motion(inv[f"T{i}"]), f"<b>L{i}</b>", motion(inv[f"L{i}"])])
    y = g.table(x1, y, [26, w / 2 - 26, 26, w / 2 - 26], rows, size=8.5, pad=2.5)
    y = g.para(x1, y - 6, w, "Port 1 is nearest the palm. Ports sit 3.6 mm apart, 24 mm from the middle of the wrist. The four plain round holes take the wrist fitting.", 8.6, SOFT)
    g.panel(x1, y - 10, w, "Two runs to watch", [
        "L5 starts on the little side and ends at the middle finger. Near the port it runs through a channel in the little-finger rail.",
        "T5 passes 2.1 mm from T4 between line centres. Neither line should lift the other."], size=8.8)

    y = min(y0, y - 110) - 16
    cw = (W - 2 * M - 22) / 2
    ya = g.head(M, y, "Spread lines and opposition")
    ya, n = g.steps(M, ya, cw, [
        "Tag each line at both ends before it enters a port.",
        "Check that T1, T2, T4, L1 and L2 slide freely from digit to port.",
        "Set all five digits at rest and leave these lines slack."], size=9.2)
    yb = g.head(M + cw + 22, y, "Curl lines last", CURL)
    yb, _ = g.steps(M + cw + 22, yb, cw, [
        "Remove every press tool. Check all pivots, clamps and thumb screws.",
        "Feed a stiff leader from fingertip to wrist. Pass through the links, base, clevis and heel port.",
        "Draw the curl line through and seat its end stop in the fingertip pocket.",
        "Repeat for T3, L5, L4, L3 and T5. The thumb line also passes the carrier tube and the fixed eyelet.",
        "Leave long tails at the wrist. The cut length is not set yet. The wrist fitting and sheaths come later and are not covered here."], start=n, size=9.2)
    g.panel(M, min(ya - 8, yb - 8) if ya < yb else ya - 8, cw, "To take one finger off", [
        "Slacken its two knuckle screws. Free its curl and spread lines at the wrist. Push the dowel up and slide the finger forward. The other fingers stay on."],
        size=8.8, tint="#e8f0ef", bar=SPREAD)


# ------------------------------------------------------------------ 9
def checks(g):
    g.page("Hand checks, white skin and open fits", "Bare hand first. Pull slowly and keep your face out of line with the elastic.")
    y = g.head(M, H - 92, "Move one line at a time")
    tab = lambda n: m.K.interfaces[n]["pull_mm"][-1]
    travel = json.loads((m.HARDWARE / "wear/travel.json").read_text())["lines"]
    rows = [["Digit", "Outward range", "Stop contact", "Line pulled", "Watch"]]
    note = {"index": "Spread line must not scrape at the clevis mouth", "middle": "Half a millimetre of line is the whole motion",
            "ring": "Knot seating can hide this motion", "little": "Base sits 1.3 mm from the ring clevis",
            "thumb": "Swing out first, then fold the fingers"}
    for n in m.DIGITS:
        end = tab(n)[0] + (m.knuckle.STOP_MARGIN if n != "thumb" else m.thumb.OUT_GAP)
        rows.append([NAME[n], f"0 to {tab(n)[0]:g}°", f"{end:g}°", f"{travel[n + '_side']['stroke_mm']:.2f} mm", note[n]])
    y = g.table(M, y, [62, 84, 76, 70, 234], rows, size=9, align="lcccl", pad=3)
    y = g.para(M, y - 6, W - 2 * M, "Taut line around the rounded guides, from rest to the outer stop target. Stretch, knots and friction are extra.", 8.6, SOFT)
    cw = (W - 2 * M - 22) / 2
    top = y - 16
    ya = g.head(M, top, "Bare hand")
    ya, n = g.steps(M, ya, cw, [
        "With no line pulled, each finger rests on its inner stop. Hold the hand on edge and repeat.",
        "Pull each spread line. The finger meets a clean stop and returns by itself.",
        "Curl each digit at rest and at full spread. The curl pull should not swing the finger outward. If it does, raise the return pull.",
        "Swing the thumb out, fold the fingers, then wrap the thumb.",
        "Repeat each spread pull 200 times. Inspect lines, lug mouths, dowel holes and plate roots."], size=9.3)
    x2 = M + cw + 22
    yb = g.head(x2, top, "White skin")
    yb, _ = g.steps(x2, yb, cw, [
        "Run a cotton swab over printed edges, dowel ends and screw heads. Smooth anything that pulls a fibre.",
        "Slacken every line. Feed the fingers part way into a plain white stretch-knit glove, then the thumb, then ease each tip home.",
        "Repeat the bare checks. Remove the glove if cloth touches a line, catches in a joint or holds a finger back."], start=n, size=9.3)
    yb = g.para(x2, yb - 2, cw, "The knit goes straight over the frame. No rigid shell or fingertip cap belongs to this build.", 9)
    y = min(ya, yb) - 10
    y = g.panel(M, y, W - 2 * M, "Stop at once", [
        "Stop at a crack, a white mark, scraping, a frayed line or a clamp that creeps. "
        "The index trial limits are 8 N on the line and 5 N at the fingertip. The palm and thumb have no load rating."])
    y = g.head(M, y - 20, "Open fits, settle these on the bench")
    g.table(M, y, [128, 398], [
        ["Item", "What is still open"],
        ["Dowel press fits", "CAD is line to line at 2.0 and 3.0 mm. Printed grip is unknown. Watch the thumb dowel for creep."],
        ["M2 threads in PETG", "Set screws cut into 1.6 mm holes. Holding strength and reuse are unknown."],
        ["Finger elastic", "Try 1.0 mm first. Check passage and force before trying any thicker elastic."],
        ["Return cords", "2.5 to 3 N at rest is a starting value for the fingers. Friction and creep are not included."],
        ["Braided line", "Material and cut length are not chosen. Only the 0.5 mm diameter is set."],
        ["Line ends", "Knot, crimp or washer is a free choice up to 3.2 mm across. Holding strength is unknown."],
        ["Thumb screws", "CAD draws a 1.1 mm high head. A full 2.0 mm head also clears in the access check."],
        ["Knit glove", "Size, thickness and drag on the joints are unknown."]], size=8.9, pad=2.7)


PAGES = (cover, parts, exploded, lines, pivot, palm, thumb, wrist, checks)


def main(only=()):
    """All pages, or a quick draft of the page numbers in `only` under out/."""
    path = m.CACHE / f"draft_{'_'.join(map(str, only))}.pdf" if only else PDF
    m.CACHE.mkdir(exist_ok=True)
    g = Guide(path, "Right hand with ten motions, hand assembly guide", "Unpowered hand assembly. CAD checked only. Dimensions in mm.")
    for i, f in enumerate(PAGES, 1):
        if not only or i in only:
            g.n = i - 1 if only else g.n
            f(g)
    g.save()
    print(path.name, path.stat().st_size // 1024, "kB")


if __name__ == "__main__":
    main([int(a) for a in sys.argv[1:]])
