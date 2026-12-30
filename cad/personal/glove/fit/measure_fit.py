"""How loose is the glove on the bare printed fingers, and does a thin lining fit on the index?

    /path/to/.venv/bin/python measure_fit.py        # about 15 s, writes report.json and strips.svg here

Reads only committed files: ../../models/{mechanism.glb,rest.stl,spread.stl,curl.stl},
../../assembly/stl, ../hand_input.json and ../out. Changes nothing outside this folder.

Every girth is cut square to the first free bone (finger or thumb proximal phalanx), in that bone's own
frame: y = 0 at its near joint, +Z dorsal, -Z palmar. Geometry only: no cloth behaviour is modelled.
"""
import json
import math
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import igl
import numpy as np
import trimesh as tm
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
GLOVE, CAD = HERE.parent, HERE.parents[1]
sys.path[:0] = [str(CAD), str(GLOVE)]
import make_glove as mg  # noqa: E402
from digits.digit import Dims, base_interface  # noqa: E402
from mechanism import dimensions  # noqa: E402
from rig import NAMES, Hand, apply, rx, transform  # noqa: E402

HAND = Hand()
SPEC = dimensions(HAND)
REST = HAND.frames("rest")
PAT = mg.load(GLOVE / "hand_input.json")
CLOTH = PAT["fabric"]["thickness_mm"]  # the pattern's placeholder, not a measured cloth

# The proposed index lining. Lengths in mm along the proximal bone from the MCP pin.
LINING = dict(y0=21.0, y1=36.0, thickness=1.5, gap=5.0)
THICKER = 2.0  # also measured, to show where the limit is
MIN_CLEAR = 2 * CLOTH + 1.0  # two cloth layers in a closing crease, plus 1 mm


# ---------------------------------------------------------------- meshes and sections
def moved(mesh, matrix):
    m = mesh.copy()
    m.apply_transform(matrix)
    return m


def load_parts():
    """Rigid parts of the committed viewer model, posed at rest in the hand frame, in mm."""
    out = {}
    for name, m in tm.load(CAD / "models/mechanism.glb").geometry.items():
        m = m.copy()
        m.apply_scale(1000)
        m.merge_vertices(digits_vertex=4)
        out[name] = m
    return out


def loops(mesh, y):
    s = mesh.section([0, 1, 0], [0, y, 0])
    return [Polygon(p[:, [0, 2]]).buffer(0) for p in s.discrete if len(p) > 3]


def core_shape(mesh, y):
    """Outer outline of the core, and the same with holes and slots bridged as a tape would."""
    outer = unary_union([Polygon(p.exterior) for p in loops(mesh, y)])
    return outer, outer.convex_hull


def skin_shape(mesh, y):
    """The loop around the bone. Too close to the web it takes in the palm or the next finger."""
    return max((p for p in loops(mesh, y) if p.contains(Point(0, 0))), key=lambda p: p.area)


# ---------------------------------------------------------------- sewn glove
def pattern():
    sc, hand = PAT["fit"]["girth_scale"], PAT["hand"]
    fs = {n: mg.Finger(n, PAT, sc) for n in mg.FINGERS}
    half = sc * (mg.ellipse_girth(hand["palm_width_mcp"], hand["palm_depth_mcp"]) + math.pi * CLOTH) / 2
    h, _ = mg.solve_fourchette_width(PAT, fs, half)
    for f in fs.values():
        f.h0 = h
    return fs, mg.draft_thumb(PAT)[1]


FINGERS, THUMB = pattern()


def web(n):
    """Where the pattern's finger starts, on the bone. The thumb's exposed length starts at the joint."""
    return 0.0 if n == "thumb" else HAND.lengths[n][0] - PAT["fingers"][n]["pip_from_web"]


def glove_girth(n, y):
    """Stitch-line girth of the sewn finger at y on the bone, unstretched."""
    if n == "thumb":
        q = PAT["thumb"]
        tip = THUMB["te"] + q["diameter"] * q["tip_diameter_ratio"] / 2
        t = tip - (q["exposed_length"] - y)
        return 2 * math.pi * (THUMB["r0"] - (THUMB["r0"] - THUMB["r1"]) * t / THUMB["te"])
    f = FINGERS[n]
    return 2 * f.f(y - web(n)) + f.sides * f.h(y - web(n))


# ---------------------------------------------------------------- checks on the inputs
def check_inputs(parts):
    """The viewer cores must be the printed cores, and out/ must come from the current pattern input."""
    worst = [0.0, 0.0]
    for i, n in enumerate(NAMES):
        for part in ("proximal", "distal") if n == "thumb" else ("proximal", "middle", "distal"):
            bone = {"proximal": int(n == "thumb"), "middle": 1, "distal": 2}[part]
            m = moved(parts[f"{n}_{part}"], np.linalg.inv(REST[i, bone]))
            flat = (m.face_normals[:, 2] < -0.99)
            k = np.round(m.face_normals[flat], 4)
            u, inv = np.unique(k, axis=0, return_inverse=True)
            nrm = u[np.bincount(inv.ravel(), m.area_faces[flat]).argmax()]
            bed = moved(m, transform(rx(-math.degrees(math.atan2(nrm[1], -nrm[2])))))  # as digits/build_bench.py
            ref = tm.load(CAD / f"assembly/stl/{n}_{part}.stl")
            worst = [max(worst[0], abs(bed.extents - ref.extents).max()),
                     max(worst[1], abs(bed.volume / ref.volume - 1) * 100)]
    if worst[0] > 0.03 or worst[1] > 0.1:
        sys.exit(f"models/ and assembly/ cores differ: {worst[0]:.3f} mm, {worst[1]:.3f} % volume")
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run([sys.executable, str(GLOVE / "make_glove.py"), str(GLOVE / "hand_input.json"), "--out", tmp],
                       check=True, capture_output=True, timeout=120)
        for f in ("report.txt", "full_pattern.svg"):
            if (Path(tmp) / f).read_bytes() != (GLOVE / "out" / f).read_bytes():
                sys.exit(f"glove/out/{f} is not what hand_input.json gives")
    return dict(core_extent_diff_mm=round(worst[0], 4), core_volume_diff_pct=round(worst[1], 4),
                glove_out_matches_input=True)


# ---------------------------------------------------------------- girths
def girths(parts, skins):
    rows = {}
    for i, n in enumerate(NAMES):
        j = int(n == "thumb")
        length, start = HAND.lengths[n][j], web(n)
        core = moved(parts[f"{n}_proximal"], np.linalg.inv(REST[i, j]))
        skin = {p: moved(m, np.linalg.inv(HAND.frames(p)[i, j])) for p, m in skins.items()}
        total = HAND.lengths[n][j:].sum()
        out = []
        for label, u in (("quarter", 0.25), ("mid", 0.5), ("three_quarter", 0.75)):
            y = start + u * (length - start)
            outer, hull = core_shape(core, y)
            r = {p: skin_shape(skin[p], y) for p in skins}
            glove = glove_girth(n, y)
            out.append({
                "station": label, "from_joint": y, "from_web": y - start, "from_tip": total - y,
                "core_outline": outer.length, "core_bridged": hull.length,
                "rest": r["rest"].length, "spread": r["spread"].length, "glove": glove,
                # slack = cloth's inner girth minus what it surrounds
                "slack_on_core": glove - math.pi * CLOTH - hull.length,
                "slack_on_rest_shape": glove - math.pi * CLOTH - r["rest"].length,
                "even_gap_core_to_rest": (r["rest"].length - hull.length) / 2 / math.pi,
            })
        d = SPEC[n]
        sy = base_interface(d.lengths, d.widths)["clamp_screws_yz"]["proximal"][0]
        outer, hull = core_shape(core, sy)  # the only side hole on the shaft: follow it, then bridge it
        rows[n] = {"at_clamp_screw": {"from_joint": sy, "core_outline": outer.length, "core_bridged": hull.length},
                   "free_length": length - start, "web_from_joint": start,
                   "glove_at_web": None if n == "thumb" else glove_girth(n, start), "stations": out}
    return rows


def ring_note(parts):
    """What the 3 mm shortening does to the ring's girths: move the station by its own share, nothing else."""
    old = HAND.lengths["ring"] / (1 - HAND.factors["ring_shortening_mm"] / (HAND.lengths["ring"].sum()
                                  + HAND.factors["ring_shortening_mm"]))
    core = moved(parts["ring_proximal"], np.linalg.inv(REST[2, 0]))
    y = (web("ring") + HAND.lengths["ring"][0]) / 2
    shift = (old[0] - HAND.lengths["ring"][0])
    return {"proximal_now": HAND.lengths["ring"][0], "proximal_before": old[0],
            "total_now": HAND.lengths["ring"].sum(), "total_before": old.sum(),
            "core_girth_error_if_old_length_used":
                core_shape(core, y + shift)[1].length - core_shape(core, y)[1].length,
            "glove_girth_error_if_old_length_used": glove_girth("ring", y + shift) - glove_girth("ring", y)}


# ---------------------------------------------------------------- index lining
def screw():
    y, z = base_interface(SPEC["index"].lengths, SPEC["index"].widths)["clamp_screws_yz"]["proximal"]
    return y, z


def lining_points(core, t, step=0.35):
    """Dense points on a lining of thickness t with its open seam centred on the clamp screw (-X side)."""
    _, sz = screw()
    pts, widths = [], []
    for y in np.linspace(LINING["y0"], LINING["y1"], round((LINING["y1"] - LINING["y0"]) / step) + 1):
        hull = core_shape(core, y)[1]
        ends = y in (LINING["y0"], LINING["y1"])
        for r in np.linspace(0, t, round(t / step) + 1) if ends else (0, t):
            ring = (hull.buffer(r, quad_segs=24) if r else hull).exterior
            hit = ring.intersection(LineString([(-50, sz), (0, sz)]))
            s0 = ring.project(hit if hit.geom_type == "Point" else hit.geoms[0])
            free = ring.length - LINING["gap"]
            for s in np.linspace(LINING["gap"] / 2, LINING["gap"] / 2 + free, round(free / step) + 1):
                p = ring.interpolate((s0 + s) % ring.length)
                pts.append((p.x, y, p.y))
        widths.append(hull.length + math.pi * t - LINING["gap"])  # strip width on its middle layer
    return np.array(pts), min(widths)


def nearest(points, mesh):
    d = igl.signed_distance(points, mesh.vertices, mesh.faces, igl.SIGNED_DISTANCE_TYPE_PSEUDONORMAL)[0]
    return float(np.min(d))


def sweep(parts, pts):
    """Smallest distance from the lining (fixed on the proximal bone) to the parts that move past it."""
    d = SPEC["index"]
    dims = Dims(d.lengths, d.widths)
    inv = np.linalg.inv(REST[0, 0])
    base_rest = np.linalg.inv(d.frame)  # tab frame: MCP angle 0 = straight on the bench
    in_tab = {k: moved(parts[k], base_rest) for k in ("index_base", "open_palm")}
    middle = moved(parts["index_middle"], np.linalg.inv(REST[0, 1]))
    distal = moved(parts["index_distal"], np.linalg.inv(REST[0, 2]))
    res = {}

    def note(key, value, at):
        if key not in res or value < res[key]["mm"]:
            res[key] = {"mm": value, "at_deg": at}

    for a in np.r_[-1:dims.flex_max[0] + 1:5, dims.flex_max[0] + 1]:
        world = apply(transform(rx(-a)), pts)
        for k, m in in_tab.items():
            note(k, nearest(world, m), [float(a)])
    for b in np.r_[-1:dims.flex_max[1] + 1:5, dims.flex_max[1] + 1]:
        m1 = transform(rx(-b), (0, d.lengths[0], 0))
        note("index_middle", nearest(apply(np.linalg.inv(m1), pts), middle), [float(b)])
        for c in np.linspace(0, dims.flex_max[2], 6):
            m2 = m1 @ transform(rx(-c), (0, d.lengths[1], 0))
            note("index_distal", nearest(apply(np.linalg.inv(m2), pts), distal), [float(b), float(c)])
    # whole hand, resting to curled: every rigid part of the other digits
    bone_inv = np.linalg.inv(REST)
    for f in np.linspace(0, 1, 6):
        F = HAND.frames(("rest", "curl", f))
        world = apply(F[0, 0], pts)
        for i, n in enumerate(NAMES[1:], 1):
            for part, bone in (("proximal", int(n == "thumb")), ("middle", 1), ("distal", 2)):
                if f"{n}_{part}" in parts:
                    back = np.linalg.inv(F[i, bone] @ bone_inv[i, bone])
                    note("other_digits", nearest(apply(back, world), parts[f"{n}_{part}"]), [n, part, round(float(f), 1)])
    # the lining's own proximal part is touched by design; its pins are not
    note("index_pins", min(nearest(apply(REST[0, 0], pts), parts[f"index_pin{k}"]) for k in (0, 1)), [])
    return res


def under_skin(pts, skins):
    """Smallest depth of the lining below the approved outer shape. The cloth needs its own thickness."""
    out = {}
    for p, m in skins.items():
        out[p] = -float(np.max(igl.signed_distance(apply(HAND.frames(p)[0, 0], pts), m.vertices, m.faces,
                                                   igl.SIGNED_DISTANCE_TYPE_PSEUDONORMAL)[0]))
    return out


def key_access(parts, pts, r=1.5, reach=40.0):
    """Straight 3 mm corridor to the index proximal clamp screw from outside, finger bare of its glove."""
    y, z = screw()
    radial = np.hypot(pts[:, 1] - y, pts[:, 2] - z)[pts[:, 0] < 0].min()
    a = np.linspace(0, 2 * math.pi, 24, endpoint=False)
    x = np.arange(-8.0, -reach, -0.5)
    tube = np.array([(xx, y + q * math.cos(b), z + q * math.sin(b)) for xx in x for b in a for q in (0, r)])
    world = apply(REST[0, 0], tube)
    block = {k: nearest(world, m) for k, m in parts.items() if "span" not in k}
    k = min(block, key=block.get)
    return {"screw_from_joint": y, "screw_above_axis": z, "lining_to_screw_axis": float(radial),
            "corridor_diameter": 2 * r, "corridor_length_outside_core": reach - 8,
            "nearest_part": k, "corridor_to_nearest_part": block[k]}


def tunnel_check(core):
    """Under the lining the core must be a closed wall except at the clamp screw."""
    sy, _ = screw()
    bad = []
    for y in np.arange(LINING["y0"], LINING["y1"] + 0.01, 0.25):
        outer, hull = core_shape(core, y)
        if hull.area - outer.area > 0.05 and abs(y - sy) > 1.0:
            bad.append(round(float(y), 2))
    return bad


def option(parts, skins, t):
    """One lining thickness against every limit. `fails` lists the limits it breaks."""
    core = moved(parts["index_proximal"], np.linalg.inv(REST[0, 0]))
    mid = (web("index") + HAND.lengths["index"][0]) / 2
    girth = core_shape(core, mid)[1].length + 2 * math.pi * t
    pts, width = lining_points(core, t)
    o = {"strip_width": width, "girth_mid": girth,
         "slack_left_in_sewn_glove": glove_girth("index", mid) - math.pi * CLOTH - girth,
         "clearance": sweep(parts, pts), "below_approved_shape": under_skin(pts, skins),
         "screw_access": key_access(parts, pts)}
    o["fails"] = ([f"clearance to {k}" for k, v in o["clearance"].items() if v["mm"] < MIN_CLEAR]
                  + [f"cloth outside the approved {k} shape" for k, v in o["below_approved_shape"].items() if v < CLOTH]
                  + ["screw access"] * (o["screw_access"]["lining_to_screw_axis"] < 1.5
                                        or o["screw_access"]["corridor_to_nearest_part"] < 0)
                  + [f"core open at y = {y}" for y in tunnel_check(core)])
    return o


def room(parts, skins):
    """Thinnest space between core and approved shape on each digit's matching stretch, rest and curl."""
    out = {}
    for i, n in enumerate(NAMES):
        j = int(n == "thumb")
        core = moved(parts[f"{n}_proximal"], np.linalg.inv(REST[i, j]))
        ys = np.arange(web(n) + (9 if j else 2.6), HAND.lengths[n][j] - 10 + 0.01, 1.0)
        out[n] = {p: min(core_shape(core, y)[1].exterior.distance(
            skin_shape(moved(skins[p], np.linalg.inv(HAND.frames(p)[i, j])), y).exterior) for y in ys)
            for p in skins}
    return out


# ---------------------------------------------------------------- 1:1 paper strips
def strips(g, lin):
    mid = g["index"]["stations"][1]
    o = lin["options"][str(LINING["thickness"])]
    w, h = o["strip_width"], lin["length"]
    sy, _ = screw()
    marks = [("bare core", mid["core_bridged"]), ("lined core", o["girth_mid"]), ("approved shape", mid["rest"])]
    t = lambda x, y, s, size=2.6, a="start": (f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" '
                                              f'text-anchor="{a}">{s}</text>')
    ln = lambda x0, y0, x1, y1, c="#000", sw=0.2, d="": (
        f'<line x1="{x0:.2f}" y1="{y0:.2f}" x2="{x1:.2f}" y2="{y1:.2f}" stroke="{c}" stroke-width="{sw}" {d}/>')
    s = [t(5, 8, "Index glove fit strips. Print at 100 %. The bar must read 50 mm.", 3.2),
         ln(5, 13, 55, 13, sw=0.4), ln(5, 11, 5, 15), ln(55, 11, 55, 15)]
    # girth tape: wrap with the ticks outside, read where the 0 edge meets the scale
    y = 24
    s += [t(5, y - 2, "1  GIRTH TAPE: cut out, wrap snugly at the mark, read at the 0 edge"),
          f'<rect x="5" y="{y}" width="85" height="8" fill="none" stroke="#000" stroke-width="0.2"/>']
    for k in range(0, 86):
        s.append(ln(5 + k, y, 5 + k, y + (3.5 if k % 10 == 0 else 2.4 if k % 5 == 0 else 1.4), sw=0.12))
        if k % 10 == 0 and k < 85:
            s.append(t(5 + k + 0.5, y + 6.6, k, 2.6))
    for name, v in marks:
        s += [ln(5 + v, y + 8, 5 + v, y + 11, "#c00", 0.3), t(5 + v, y + 14, name, 2.2, "middle"),
              t(5 + v, y + 17, f"{v:.1f}", 2.2, "middle")]
    # lining template
    x, y = 5, 54
    s += [t(x, y - 3, f"2  INDEX LINING {w:.0f} x {h:.0f} mm, one piece, {LINING['thickness']} mm thick in total"),
          f'<rect x="{x}" y="{y}" width="{w:.2f}" height="{h:.2f}" fill="none" stroke="#000" stroke-width="0.3"/>',
          t(x + w / 2, y + 3.6, "PIP (middle joint) end", 2.2, "middle"),
          t(x + w / 2, y + h - 1.4, "knuckle end", 2.2, "middle")]
    v = y + lin["y1"] - sy
    s += [ln(x, v, x + w, v, "#777", 0.15, 'stroke-dasharray="1.5 1"'),
          t(x + w / 2, v - 0.8, "level with clamp screw", 2.2, "middle"),
          t(x + w + 2, y + 6, "The two short edges face each other", 2.4),
          t(x + w + 2, y + 9.5, f"across an open {LINING['gap']:.0f} mm gap,", 2.4),
          t(x + w + 2, y + 13, "centred on the screw (thumb side).", 2.4)]
    svg = ('<svg xmlns="http://www.w3.org/2000/svg" width="110mm" height="78mm" viewBox="0 0 110 78" '
           'font-family="Helvetica,Arial,sans-serif"><rect width="110" height="78" fill="#fff"/>'
           + "\n".join(s) + "</svg>\n")
    (HERE / "strips.svg").write_text(svg)


def rounded(v):
    if isinstance(v, dict):
        return {k: rounded(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [rounded(x) for x in v]
    if isinstance(v, (float, np.floating)):
        return round(float(v), 4 if abs(v) < 0.01 else 2)
    return v


def task(name, *args):
    """Independent measurements, one process each."""
    parts = load_parts()
    skins = {p: tm.load(CAD / f"models/{p}.stl") for p in ("rest", "spread", "curl")}
    pick = lambda *k: {p: skins[p] for p in k}
    return {"inputs": lambda: (check_inputs(parts), ring_note(parts)),
            "girths": lambda: girths(parts, pick("rest", "spread")),
            "option": lambda: option(parts, skins, *args),
            "room": lambda: room(parts, skins)}[name]()


def main():
    with ProcessPoolExecutor(5) as ex:
        jobs = [ex.submit(task, *a) for a in (("inputs",), ("girths",), ("option", LINING["thickness"]),
                                              ("option", THICKER), ("room",))]
        (checks, ring), g, chosen, thicker, gaps = (j.result(timeout=240) for j in jobs)
    lin = {"y0": LINING["y0"], "y1": LINING["y1"], "length": LINING["y1"] - LINING["y0"], "seam_gap": LINING["gap"],
           "required_clearance": MIN_CLEAR, "options": {str(LINING["thickness"]): chosen, str(THICKER): thicker}}
    report = rounded({"units": "mm, degrees", "input_checks": checks, "assumed_cloth_thickness": CLOTH,
                      "girth_scale": PAT["fit"]["girth_scale"], "girths": g, "ring_shortening": ring,
                      "index_lining": lin, "thinnest_core_to_shape_gap": gaps})
    (HERE / "report.json").write_text(json.dumps(report, indent=1) + "\n")
    strips(g, lin)
    print("Girth in mm, halfway from web to middle joint (thumb: halfway along its first free bone)\n")
    print("        from tip  bare core   rest  spread  sewn glove  slack on core  at web")
    for n, d in report["girths"].items():
        s = d["stations"][1]
        print(f"{n:<8}{s['from_tip']:8.1f}{s['core_bridged']:11.1f}{s['rest']:7.1f}{s['spread']:8.1f}{s['glove']:12.1f}"
              f"{s['slack_on_core']:15.1f}{d['glove_at_web'] or float('nan'):8.1f}")
    print("\n" + json.dumps({k: report[k] for k in ("input_checks", "ring_shortening", "index_lining",
                                                    "thinnest_core_to_shape_gap")}, indent=1))
    if chosen["fails"]:
        sys.exit(f"lining check failed: {chosen['fails']}")


if __name__ == "__main__":
    main()
