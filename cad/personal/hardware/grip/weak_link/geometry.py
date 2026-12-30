"""Printed bits for the strand links, and their fit in the real equalizer lanes and thumb tray. CadQuery, mm."""

import importlib.util
from pathlib import Path

import links as W  # noqa: F401  sets the paths
import cadquery as cq
import equalizer as e
import rack as r

HERE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location("equalizer_check", W.GRIP / "equalizer/check.py")   # ../rack has a check.py too
eqcheck = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(eqcheck)
COIL = 0.35                                     # allowed build-up of strand on a peg, radially
COIL_Z = 0.45                                   # and half its height
KNOT = 2.6                                      # longest tendon knot that leaves room for the coil
SL_OD, SL_ID, SL_H = 4.4, 2.2, 2.6              # smooth sleeve over the M2 thread, which would cut a strand
CC = W.TRAY_CC


def box(*a):
    return e.box(*a)


def sleeve():
    return e.one(e.cyl(0, 0, 0, SL_H, SL_OD / 2).cut(e.cyl(0, 0, -1, SL_H + 1, SL_ID / 2)))


def jig():
    """Trough that holds a loop_drive and loop_hand at running distance, and two M2 pilots for the sleeves of a tray link."""
    w, top = e.LK_W / 2 + 0.15, 3 + e.LK_H / 2 - 1.0            # walls stop 1 mm under the line
    s = box(-w - 2.4, w + 2.4, -2.6, e.LK_L + 2.8, 0, top).cut(box(-w, w, -0.1, e.LK_L + 0.3, 3, 20), box(-0.7, 0.7, -9, 40, 3, 20))
    s = s.fuse(box(w + 1, w + 13, -2.6, e.LK_L + 2.8, 0, top))
    x, y0 = w + 7.5, (e.LK_L - CC) / 2
    return e.one(s.cut(*[e.cyl(x, y, 0.8, 20, r.M2_PILOT / 2) for y in (y0, y0 + CC)]))


def ring(x, y, z, rad):
    return e.cyl(x, y, z - COIL_Z, z + COIL_Z, rad + COIL).cut(e.cyl(x, y, z - 1, z + 1, rad))


def legs(x, y0, y1, z, rad):
    return [box(x + s * rad + min(0, s * COIL), x + s * rad + max(0, s * COIL), y0, y1, z - COIL_Z, z + COIL_Z) for s in (-1, 1)]


def equalizer_lane():
    """Least gap from the wound strand to plastic, at both ends of the stroke, for both lanes. Then the opening once parted."""
    near, hits, opening = {}, [], {}
    for x in (e.m.X_HOME, 0.0, e.m.X_WORK, e.m.X_END):
        p = e.place(x, loops=True)
        for lane, lx, lz in (("assist", e.X_ASSIST, e.LOW), ("main", e.X_MAIN, e.HIGH)):
            y = p[f"{lane}_link_drive"].BoundingBox().ymin
            a, b = y + e.PEG_Y[0], y + e.PEG_Y[1]
            wire = [ring(lx, a, lz, e.PEG_R), ring(lx, b, lz, e.PEG_R), *legs(lx, a, b, lz, e.PEG_R)]
            knots = [e.along_y(lx, lz, y + 1.8, y + 1.8 + KNOT, 1.5), e.along_y(lx, lz, y + e.LK_L - 1.8 - KNOT, y + e.LK_L - 1.8, 1.5)]
            others = {"base": p["base"], "lid": p["lid"], "tendon knot": cq.Compound.makeCompound(knots)}
            for w in wire:
                for n, o in others.items():
                    near[n] = min(near.get(n, 99.0), eqcheck.gap(w, o))
                for n in ("drive", "hand"):
                    v = eqcheck.overlap(w, p[f"{lane}_link_{n}"])
                    if v > 1e-3:
                        hits.append([lane, x, n, v])
        for lane in ("assist", "main"):
            y = p[f"{lane}_link_drive"].BoundingBox().ymin
            opening.setdefault(lane, []).append(y - e.LANE0)
    return {"least_gap_mm": near, "wire_overlaps": hits, "halves_apart_mm": eqcheck.loop_link(),
            "opening_after_break_mm": {k: [min(v), max(v)] for k, v in opening.items()},
            "peg_spacing_mm": e.PEG_Y[1] - e.PEG_Y[0], "longest_knot_mm": KNOT, "free_behind_peg_with_3mm_knot_mm": e.PEG_Y[0] - e.PEG_R - 1.8 - 3.0,
            "peg_bending_MPa_at_8N": 8 * 0.8 / (3.1416 * e.PEG_R**3 / 4)}


def thumb_tray():
    """Two shuttles, sleeves and strand in the rack's own tray, from rest to the longest pull and parted."""
    q, hits, near = r.SHUTTLE, [], 99.0
    base, lid = r.link_base(), r.link_lid().translate((0, r.TRAY[0], 16.2))
    span = 2 * q["l"] + CC - 2 * q["pin"]
    room = r.TRAY_IN[1] - r.TRAY_IN[0] - span - 3.0
    for pull in (0.0, 12.0, 24.0, room):
        hand1 = r.TRAY_IN[1] - 3.0 - pull
        y0 = hand1 - span
        drive = r.shuttle().translate((0, y0, 0))
        hand = r.shuttle().rotate((0, 0, 0), (0, 0, 1), 180).translate((0, hand1, 0))
        a = y0 + q["l"] - q["pin"]
        sl = [cq.Workplane(obj=sleeve().translate(cq.Vector(0, y, r.UNIT_H - SL_H / 2))) for y in (a, a + CC)]
        wire = [cq.Workplane(obj=w) for w in (ring(0, a, r.UNIT_H, SL_OD / 2), ring(0, a + CC, r.UNIT_H, SL_OD / 2), *legs(0, a, a + CC, r.UNIT_H, SL_OD / 2))]
        for w in sl + wire:
            for n, o in (("tray", base), ("lid", lid), ("drive", drive), ("hand", hand)):
                near = min(near, eqcheck.gap(w.val(), o.val()))
                v = sum(s.Volume() for s in w.intersect(o).solids().vals())
                if v > 1e-3:
                    hits.append([pull, n, v])
        for n, o in (("drive", drive), ("hand", hand)):
            v = sum(s.Volume() for t in (base, lid) for s in o.intersect(t).solids().vals())
            if v > 1e-3:
                hits.append([pull, n + " in tray", v])
    return {"least_gap_mm": near, "overlaps": hits, "post_spacing_mm": CC, "gap_between_shuttles_mm": CC - 2 * q["pin"],
            "stroke_room_mm": room, "opening_after_break_at_rest_mm": room, "sleeve_side_play_in_height_mm": 3.0 - SL_H}


def spread_tray():
    """The four spread lanes: same posts, wider tray. They stay slack, but the link has to fit there too."""
    import spread as p
    hits, near = [], 99.0
    for pull in (0.0, 7.0):
        u = p.unit(pull=pull, back=CC - r.LINK_CC)          # drive side sits closer by the shorter link
        b = p.IN1 - p.REST - pull - p.HAND_L + r.SHUTTLE["pin"]
        a = b - CC
        z = p.AX
        new = [sleeve().translate(cq.Vector(0, y, z - SL_H / 2)) for y in (a, b)] + [ring(0, a, z, SL_OD / 2), ring(0, b, z, SL_OD / 2), *legs(0, a, b, z, SL_OD / 2)]
        for n, o in u.items():
            for w in new:
                near = min(near, eqcheck.gap(w, o.val()) if not n.startswith("post") else 99.0)
                v = sum(s.Volume() for s in cq.Workplane(obj=w).intersect(o).solids().vals())
                if v > 1e-3:
                    hits.append([pull, n, v])
        v = sum(s.Volume() for k in ("spread_tray", "spread_lid", "spread_shuttle") for s in u["spread_cartridge"].intersect(u[k]).solids().vals())
        if v > 1e-3:
            hits.append([pull, "cartridge", v])
    return {"least_gap_mm": near, "overlaps": hits, "spring_preload_N": p.PRELOAD}


def jig_fit():
    j = jig()
    up = cq.Vector(0, 0.1, 3 + e.LK_H / 2)
    return {"overlap_mm3": sum(eqcheck.overlap(j, s().translate(up)) for s in (e.loop_drive, e.loop_hand)),
            "wall_top_below_line_mm": 3 + e.LK_H / 2 - (3 + e.LK_H / 2 - 1.0)}


def checks():
    return {"equalizer_lane": equalizer_lane(), "thumb_tray": thumb_tray(), "spread_tray": spread_tray(), "jig": jig_fit(),
            "plastic_g": {n: s.Volume() * 1.27e-3 for n, s in (("sleeve", sleeve()), ("jig", jig()), ("loop_pair", cq.Compound.makeCompound([e.loop_drive(), e.loop_hand()])))}}


def export():
    (HERE / "stl").mkdir(exist_ok=True)
    for n, s in (("sleeve", sleeve()), ("winding_jig", jig())):
        cq.exporters.export(cq.Workplane(obj=s), str(HERE / f"stl/{n}.stl"), tolerance=0.01, angularTolerance=0.1)
    draw(HERE / "winding.png")


def draw(path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle
    fig, ax = plt.subplots(figsize=(9, 3.9), dpi=150)
    cu, body = "#c2571a", "#dfe5ea"
    for y0, flip in ((0, 1), (e.LK_L, -1)):
        for x0, x1, h, c in ((0, 7.1, 3.2, "#eef1f4"), (0, 4.7, 3.2, body), (1.8, 4.7, 1.7, "white")):
            a, b = sorted((y0 + flip * x0, y0 + flip * x1))
            ax.add_patch(Rectangle((a, -h), b - a, 2 * h, fc=c, ec="#8a949c", lw=1))
        ax.plot([y0 - flip * 5, y0 + flip * 2], [0, 0], color="#257de0", lw=3)
        ax.add_patch(Circle((y0 + flip * 3.1, 0), 1.25, color="#257de0"))
    p, q = e.PEG_Y
    for y in (p, q):
        ax.add_patch(Circle((y, 0), 1.1, fc="#8a949c", ec="none"))
        for k in range(3):
            ax.add_patch(Circle((y, 0), 1.16 + 0.11 * k, fill=False, ec=cu, lw=1.1))
    for h in (1.2, -1.2, 1.36):
        ax.plot([p, q], [h, h], color=cu, lw=1.6)
    text = dict(fontsize=10.5, color="#191919", ha="center")
    ax.annotate("1, 2, 3: each crossing is a leg", (8.25, 1.4), (8.25, 4.3), arrowprops=dict(arrowstyle="-", color="#666"), **text)
    ax.annotate("3 turns on the first and last peg\nno knot, tape the tails", (q, -1.4), (11.6, -5.4), arrowprops=dict(arrowstyle="-", color="#666"), **text)
    ax.annotate(f"tendon knot, {KNOT} mm at most", (3.1, -1.2), (1.8, -4.8), arrowprops=dict(arrowstyle="-", color="#666"), **text)
    ax.text(-5, 0.5, "to pulley", fontsize=10, color="#257de0")
    ax.text(e.LK_L + 5, 0.5, "to hand", fontsize=10, color="#257de0", ha="right")
    ax.set(xlim=(-5.5, 22), ylim=(-6.2, 5.2), aspect="equal")
    ax.axis("off")
    ax.set_title("One bare copper strand between the two existing loop halves, from above", loc="left", fontsize=12, fontweight="bold")
    fig.tight_layout()
    fig.savefig(path)
