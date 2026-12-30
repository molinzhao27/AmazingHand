"""Removable foam palm pad and optional back sheet for the open right hand.

    PY=/Users/molin/AmazingHand/.venv/bin/python
    $PY liner.py [--cad /Users/molin/AmazingHand/cad/personal]     # about 50 s

Reads --cad only (code, hand_10.json, palm STL, part meshes, skin_*.npz). Writes pads.json (outlines),
pads.svg, pads_letter.pdf, preview.png, pads.stl and report.json here. Then run check.py.
Hand frame: Y to the fingers, Z to the back, X to the little finger. Geometry only: no cloth or foam behaviour.
"""
import argparse
import hashlib
import json
import sys
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from pathlib import Path

import igl
import numpy as np
import trimesh as tm
from shapely import affinity
from shapely.geometry import MultiPolygon, Point, Polygon
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
ap = argparse.ArgumentParser()
ap.add_argument("--cad", type=Path, default=Path("/Users/molin/AmazingHand/cad/personal"))
CAD = ap.parse_known_args()[0].cad.resolve()
sys.path.insert(0, str(CAD))
sys.dont_write_bytecode = True
from hardware.cords import routes  # noqa: E402
from hardware.frames import CARRIER, LINKS, Kinematics  # noqa: E402
from hardware.parts import load_interfaces  # noqa: E402
from hardware.poses import ROUTES, presets, route  # noqa: E402

BUILD = CAD / "out/hardware"
SHEET, BACK = 3.0, 2.0      # foam sheets, mm
TOP = 4.4                   # just under the index and middle rails (4.47 mm at their lowest)
LAYERS = {"M": 6, "L1": 5, "L2": 4, "F1": 3, "F2": 2, "F3": 1, "F4": 0}  # sheets below TOP; M faces the palm skin
# Clearances for drawing the outlines. Lines are centrelines (cord radius 0.25). check.py applies the lower pass limits.
ROOM = dict(skin=1.0, line=3.0, moving=2.5, fixed=0.4)
CLOTH = 0.5                 # assumed, not measured
# Two thread holes through every sheet. The loop from A to B passes over the short tie beside the middle rail.
HOLES = {"A": (1.0, 39.0), "B": (1.0, 23.0)}


def slab(name):
    top = TOP - SHEET * LAYERS[name]
    return top - SHEET, top


def sd(p, m):
    return igl.signed_distance(np.asarray(p, float), np.asarray(m.vertices, float), np.asarray(m.faces),
                               igl.SIGNED_DISTANCE_TYPE_FAST_WINDING_NUMBER)[0]


def read():
    """Rigid parts joined per moving frame. The palm comes from the printable STL."""
    manifest = json.loads((CAD / "hardware/assembly/hand_10.json").read_text())
    group = {}
    for n, p in manifest["parts"].items():
        if n == "palm_10":
            m = tm.load_mesh(CAD / p["stl"]).apply_transform(np.array(p["print_to_hand"]))
            if not m.is_watertight or abs(m.volume - p["volume_mm3"]) > 5:
                raise SystemExit("palm STL does not match hand_10.json")
            palm = m
        else:
            with np.load(BUILD / "meshes" / f"{n}.npz") as f:
                m = tm.Trimesh(f["v"], f["f"], process=False)
        group.setdefault(p["bone"], []).append(m)
    skins = {}
    for p in presets(KIN):
        with np.load(BUILD / f"skin_{p}.npz") as f:
            skins[p] = tm.Trimesh(f["v"], f["f"], process=False)
    return palm, {b: tm.util.concatenate(v) for b, v in group.items()}, skins


KIN = Kinematics()
POSES = presets(KIN)
LINES = load_interfaces()
PALM, BODY, SKIN = read()


def path_poses(count):
    """Every preset and the steps between them on the four routes."""
    out = {}
    for r in ROUTES:
        for a, b, t, pose in route(POSES, r, count):
            out.setdefault(tuple(np.concatenate(list(pose.values())).round(3)), (f"{a}>{b} {t:.2f}", pose))
    return list(out.values())


def to_segments(p, line):
    best = np.full(len(p), np.inf)
    for a, b in zip(line[:-1], line[1:]):
        v = b - a
        if v @ v > 1e-10:
            t = np.clip((p - a) @ v / (v @ v), 0, 1)
            best = np.minimum(best, np.linalg.norm(p - a - t[:, None] * v, axis=1))
    return best


def motion(job):
    """Nearest moving part and nearest tendon line in one pose. Distances over 8 mm may read as inf."""
    p, pose = job
    T = KIN.transforms(pose)
    move, line = np.full(len(p), np.inf), np.full(len(p), np.inf)
    for b, m in BODY.items():
        if b:
            x = tm.transform_points(p, np.linalg.inv(T[b]))
            near = np.all((x > m.bounds[0] - 8) & (x < m.bounds[1] + 8), axis=1)
            if near.any():
                move[near] = np.minimum(move[near], sd(x[near], m))
    for v in routes(KIN, LINES, pose).values():
        line = np.minimum(line, to_segments(p, v))
    return move, line


def skin_room(p):
    with ThreadPoolExecutor(4) as e:
        return -np.max(list(e.map(lambda m: sd(p, m), SKIN.values())), axis=0)


def pieces(g):
    return [] if g.is_empty else list(g.geoms) if isinstance(g, MultiPolygon) else [g]


def contour(xs, ys, field):
    """Region where field > 0."""
    import contourpy
    gen = contourpy.contour_generator(xs, ys, field.T, fill_type="OuterOffset")
    pts, offs = gen.filled(0, np.inf)
    return unary_union([Polygon(p[o[0]:o[1]], [p[a:b] for a, b in zip(o[1:-1], o[2:])]).buffer(0)
                        for p, o in zip(pts, offs)])


def tidy(g, r, area):
    """Round corners to radius r so scissors can follow them. Never grows past g by more than the simplify step."""
    g = g.simplify(0.1).buffer(-r).buffer(r - 0.2).simplify(0.2)
    return unary_union([q for q in pieces(g) if q.area > area])


def outlines(pool):
    xs, ys = np.arange(-46, 47, 0.75), np.arange(6, 82, 0.75)
    def levels(n):  # the top sheet may touch the rails above it
        a, b = slab(n)
        return [round(z, 3) for z in (a, (a + b) / 2, b - (0.35 if n == "F4" else 0))]
    zs = sorted({z for n in LAYERS for z in levels(n)})
    P = np.stack(np.meshgrid(xs, ys, zs, indexing="ij"), -1).reshape(-1, 3)
    inside = sd(P, SKIN["rest"]) < -ROOM["skin"]
    p = P[inside]
    jobs = [(p, q) for _, q in path_poses(4)]
    rows = list(pool.map(motion, jobs))
    solid = np.min([np.min([r[0] for r in rows], 0) - ROOM["moving"],
                     np.min([r[1] for r in rows], 0) - ROOM["line"], sd(p, BODY[0]) - ROOM["fixed"]], axis=0)
    # Everything between a sheet and the palm must be clear too, so the pad goes in and out straight past the lines.
    path = np.full(len(P), 1.0)
    path[inside] = np.clip(solid, -1, 1)
    path = np.minimum.accumulate(path.reshape(len(xs), len(ys), len(zs)), axis=2)
    skin = np.full(len(P), -1.0)
    skin[inside] = np.clip(skin_room(p) - ROOM["skin"], -1, 1)
    field = np.minimum(path, skin.reshape(path.shape))
    out = {n: tidy(contour(xs, ys, field[:, :, [zs.index(z) for z in levels(n)]].min(-1)), 4.0, 120) for n in LAYERS}
    out["M"] = tidy(out["M"].intersection(out["L1"]), 3.0, 120)
    for a, b in zip(("L2", "F1", "F2", "F3"), ("F1", "F2", "F3", "F4")):
        out[b] = tidy(out[b].intersection(out[a]), 3.0, 120)
    return out


def back_sheet():
    """2 mm sheet lying on the rails, kept where the approved skin leaves room for it and the cloth."""
    from shapely.geometry import LineString, MultiPoint
    xs, ys = np.arange(-30, 42, 1.0), np.arange(8, 69, 1.0)
    pts, ids, flat = [], [], {}
    for j, y in enumerate(ys):
        s = tm.intersections.mesh_plane(PALM, [0, 1, 0], [0, y, 0]).reshape(-1, 3)[:, [0, 2]]
        hull = MultiPoint(s).convex_hull
        prof = []
        for i, x in enumerate(xs):
            c = hull.intersection(LineString([(x, -50), (x, 50)]))
            if not c.is_empty:
                pts.append((x, y, c.bounds[3]))
                ids.append((i, j))
                prof.append((x, c.bounds[3]))
        q = np.array(prof)  # length along the rails from x = 0, so a flat sheet covers the curve
        u = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]
        flat[y] = (q[:, 0], u - np.interp(0, q[:, 0], u))
    pts = np.array(pts)
    room = skin_room(pts)
    f = np.full((len(xs), len(ys)), -1.0)
    f[tuple(np.array(ids).T)] = room - BACK - CLOTH
    g = tidy(contour(xs, ys, f), 8.0, 400)
    g = max(pieces(g), key=lambda q: q.area)
    g = Polygon(g.exterior)
    keep = np.array([g.contains(Point(q[:2])) for q in pts])

    def unroll(x, y):
        return np.interp(x, *flat[min(flat, key=lambda k: abs(k - y))])
    edge = np.array(g.exterior.segmentize(1.0).coords)
    dev = Polygon([(unroll(x, y), y) for x, y in edge]).buffer(0).simplify(0.2)
    holes = {k: (float(unroll(*v)), v[1]) for k, v in HOLES.items()}
    return {"plan": g, "flat": dev, "holes": holes, "room": room[keep], "rail_top": pts[keep]}


def solids(pads):
    out = {}
    for n, g in pads.items():
        a, _ = slab(n)
        out[n] = tm.util.concatenate([tm.creation.extrude_polygon(q, SHEET).apply_translation([0, 0, a])
                                      for q in pieces(g)])
    return out


def gaps(extra=None):
    """Area of approved skin over the still part of the palm by distance to whatever is under it."""
    T = {k: KIN.transforms(p) for k, p in POSES.items()}

    def one(name):
        m = SKIN[name]
        v, n = m.vertices, m.vertex_normals
        area = np.zeros(len(v))
        np.add.at(area, m.faces.ravel(), np.repeat(m.area_faces / 3, 3))
        sel = (v[:, 1] > 6) & (v[:, 1] < 74) & (n[:, 2] < -0.5) & (v[:, 0] > -27)
        d = np.min([sd(tm.transform_points(v[sel], np.linalg.inv(T[name][b])), g) for b, g in BODY.items()], 0)
        if extra is not None:
            d = np.minimum(d, sd(v[sel], extra))
        w = area[sel]
        o = np.argsort(d)
        med = d[o][np.searchsorted(np.cumsum(w[o]), w.sum() / 2)]
        return {"area_mm2": w.sum(), "median_mm": med, "deepest_mm": d.max(),
                "area_deeper_than_mm2": {str(c): w[d > c].sum() for c in (3, 6, 10)}}
    with ThreadPoolExecutor(4) as e:
        return dict(zip(("rest", "spread", "fist"), e.map(one, ("rest", "spread", "fist"))))


def nips(digit):
    """How far cloth must sag below the approved skin to reach a joint gap that closes to under two cloth layers."""
    chain, out = [0, CARRIER[digit]] + LINKS[digit], {}
    names = ["side", "MCP", "PIP", "DIP"] if digit != "thumb" else ["swing", "MCP", "IP"]
    T = {k: KIN.transforms(p) for k, p in POSES.items()}
    for joint, a, b in zip(names, chain, chain[1:]):
        p = BODY[b].sample(30000, seed=1)
        d = np.array([sd(tm.transform_points(p, np.linalg.inv(T[k][a]) @ T[k][b]), BODY[a]) for k in POSES])
        best = None
        for i, k in enumerate(POSES):
            w = (d[i] < 2 * CLOTH) & (d.max(0) > 2.5)
            if w.sum() >= 8:
                depth = float(-sd(tm.transform_points(p[w], T[k][b]), SKIN[k]).max())
                if best is None or depth < best["sag_mm"]:
                    best = {"sag_mm": depth, "pose": k}
        out[joint] = best
    return out


def plain(v):
    if isinstance(v, dict):
        return {str(k): plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, np.ndarray)):
        return [plain(x) for x in v]
    if isinstance(v, np.bool_):
        return bool(v)
    return round(float(v), 2) if isinstance(v, (float, np.floating)) else v


def index_lining():
    """The 1.5 mm index strip from glove/fit, checked against the new deeper bends."""
    sys.path.insert(0, str(CAD / "glove/fit"))
    import measure_fit as mf
    T = {k: KIN.transforms(p) for k, p in POSES.items()}
    core = BODY[1].copy().apply_transform(np.linalg.inv(KIN.neutral[1]))
    p = tm.transform_points(mf.lining_points(core, 1.5, 0.7)[0], KIN.neutral[1])
    return {k: float(-sd(tm.transform_points(p, T[k][1]), SKIN[k]).max()) for k in POSES}


# ---------------------------------------------------------------- 1:1 sheet, one page, letter or A4
W, H = 215.9, 279.4


def layout(pads, back):
    """Closed cut lines, dashed guides, crosses and text in page mm, y down. Palm sheets are seen from the palm."""
    cut, dash, cross, text, bars = [], [], [], [], []

    def put(name, g, x0, y0, holes, label, mirror=True, guides=()):
        f = (lambda q: affinity.scale(q, -1 if mirror else 1, -1, origin=(0, 0)))
        a = f(g)
        dx, dy = x0 - a.bounds[0], y0 - a.bounds[1]
        place = lambda q: affinity.translate(f(q), dx, dy)  # noqa: E731
        for i, q in enumerate(pieces(place(g))):
            cut.append((name, np.array(q.exterior.coords)[:-1]))
        dash.extend(np.array(q.exterior.coords)[:-1] for h in guides for q in pieces(place(h)))
        cross.extend((place(Point(v)).x, place(Point(v)).y, k) for k, v in holes.items())
        text.append((x0, y0 - 1.8, label, 3.0))

    text += [(13, 14, "OPEN RIGHT HAND: PALM PAD (3 mm white foam) AND BACK SHEET (2 mm white foam)", 3.8),
             (13, 19.5, "Print at 100 %, not fit to page. Both bars must read 100 mm within 0.5 mm.", 3.0),
             (13, 24, "Cut on the solid line or just inside it. Printed side faces out: palm pieces to the palm, back sheet to the back.", 3.0),
             (13, 28.5, "Fingers point up. Pierce crosses A and B (2 mm), stack L1, L2, F1 to F4 on two toothpicks, then glue.", 3.0)]
    bars += [(13, 35, 113, 35), (205, 40, 205, 140)]
    put("L1", pads["L1"], 13, 46, HOLES, "L1  palm face. Dashed: glue M1, M2 here", guides=(pads["M"],))
    put("L2", pads["L2"], 92, 46, HOLES, "L2")
    y = 126
    put("F1", pads["F1"], 13, y, HOLES, "F1")
    put("F2", pads["F2"], 67, y, HOLES, "F2")
    put("F3", pads["F3"], 120, y, HOLES, "F3")
    y = 190
    put("F4", pads["F4"], 13, y, HOLES, "F4  under the rails")
    m = sorted(pieces(pads["M"]), key=lambda q: q.centroid.x)
    put("M1", m[0], 53, y, {}, "M1 thumb")
    put("M2", m[1], 78, y, {}, "M2 little")
    put("BACK", back["flat"], 110, y, back["holes"], "BACK  2 mm, optional", mirror=False)
    return cut, dash, cross, text, bars


def draw(plan):
    from reportlab.pdfgen import canvas
    from reportlab.lib.units import mm
    cut, dash, cross, text, bars = plan
    c = canvas.Canvas(str(HERE / "pads_letter.pdf"), pagesize=(W * mm, H * mm), invariant=1)
    c.setTitle("Open right hand foam pads, 1:1")
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" viewBox="0 0 {W} {H}" '
         f'font-family="Helvetica,Arial,sans-serif"><rect width="{W}" height="{H}" fill="#fff"/>']

    def poly(p, d, name=""):
        q = c.beginPath()
        q.moveTo(p[0][0] * mm, (H - p[0][1]) * mm)
        for x, y in p[1:]:
            q.lineTo(x * mm, (H - y) * mm)
        q.close()
        c.setLineWidth((0.15 if d else 0.3) * mm)
        c.setDash(*([1.5 * mm, 1 * mm], 0) if d else ())
        c.drawPath(q)
        s.append(f'<path {f"""id="{name}" """ if name else ""}d="M' + "L".join(f"{x:.3f} {y:.3f}" for x, y in p)
                 + f'Z" fill="none" stroke="#000" stroke-width="{0.15 if d else 0.3}"'
                 + (' stroke-dasharray="1.5 1"' if d else "") + "/>")

    def line(a, b, x, y, w):
        c.setLineWidth(w * mm)
        c.setDash()
        c.line(a * mm, (H - b) * mm, x * mm, (H - y) * mm)
        s.append(f'<line x1="{a:.3f}" y1="{b:.3f}" x2="{x:.3f}" y2="{y:.3f}" stroke="#000" stroke-width="{w}"/>')

    def word(x, y, t, size):
        c.setFont("Helvetica", size * mm)
        c.drawString(x * mm, (H - y) * mm, t)
        s.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}">{t}</text>')
    for n, p in cut:
        poly(p, False, n)
    for p in dash:
        poly(p, True)
    for x, y, k in cross:
        line(x - 2, y, x + 2, y, 0.15)
        line(x, y - 2, x, y + 2, 0.15)
        word(x + 1, y - 1, k, 2.6)
    for a, b, x, y in bars:
        line(a, b, x, y, 0.3)
        for t in range(0, 101, 10):
            e = 2 if t % 50 == 0 else 1.2
            u, v = a + (x - a) * t / 100, b + (y - b) * t / 100
            line(u - (e if a == x else 0), v - (e if b == y else 0), u, v, 0.2)
        word(*((x + 2, y + 1) if b == y else (x - 9, y + 5)), "100 mm", 2.8)
    for t in text:
        word(*t)
    c.save()
    (HERE / "pads.svg").write_text("\n".join(s) + "\n</svg>\n")


def preview(pads, back):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.6), width_ratios=[1.15, 1.15, 1])
    paths = routes(KIN, LINES, KIN.rest)
    for a, y in zip(ax, (28.0, 47.0)):
        cutline = lambda m: tm.intersections.mesh_plane(m, [0, 1, 0], [0, y, 0])[:, :, [0, 2]]  # noqa: E731
        for n, g in pads.items():
            z0, z1 = slab(n)
            hit = g.intersection(Polygon([(-60, y - .01), (60, y - .01), (60, y + .01), (-60, y + .01)]))
            for q in pieces(hit):
                x0, _, x1, _ = q.bounds
                a.add_patch(plt.Rectangle((x0, z0), x1 - x0, z1 - z0, fc="#cfe3f5", ec="#5b87ad", lw=.8))
        top = back["rail_top"][back["rail_top"][:, 1] == y]
        a.fill_between(top[:, 0], top[:, 2], top[:, 2] + BACK, fc="#f4dfb8", ec="#b58a3a", lw=.8)
        a.add_collection(LineCollection(cutline(SKIN["rest"]), colors="k", lw=1.4))
        for b, m in BODY.items():
            if m.bounds[0, 1] < y < m.bounds[1, 1]:
                a.add_collection(LineCollection(cutline(m), colors="#2c6d6d" if b == 0 else "#c60", lw=1.1))
        for v in paths.values():
            for p, q in zip(v[:-1], v[1:]):
                if (p[1] - y) * (q[1] - y) < 0:
                    r = p + (q - p) * (y - p[1]) / (q[1] - p[1])
                    a.plot(r[0], r[2], "o", c="#c0143c", ms=4)
        a.set(xlim=(-58, 50), ylim=(-32, 22), aspect="equal", xlabel="X, mm (thumb left)",
              title=f"Section {y:.0f} mm above the wrist, rest pose")
    ax[0].set_ylabel("Z, mm (back up)")
    a = ax[2]
    for n, col in zip(("L1", "L2", "F1", "F4", "M"), ("#e4eff9", "#cfe3f5", "#a9cbe8", "#7fafd6", "none")):
        for q in pieces(pads[n]):
            a.fill(-np.array(q.exterior.coords)[:, 0], np.array(q.exterior.coords)[:, 1], fc=col, ec="#36648b", lw=.9,
                   ls="--" if n == "M" else "-")
    for v in paths.values():
        a.plot(-v[:, 0], v[:, 1], c="#c0143c", lw=1)
    for k, (x, y) in HOLES.items():
        a.plot(-x, y, "k+")
        a.annotate(k, (-x + 1, y + 1))
    a.set(xlim=(-50, 50), ylim=(0, 90), aspect="equal", xlabel="palm view, mm", title="Pad and tendon lines (red)")
    fig.tight_layout()
    fig.savefig(HERE / "preview.png", dpi=90)


def main():
    with ProcessPoolExecutor(6) as pool:
        nip = {n: pool.submit(nips, n) for n in LINKS}
        before, sheet, strip = pool.submit(gaps), pool.submit(back_sheet), pool.submit(index_lining)
        pads = outlines(pool)
        foam = solids(pads)
        after = pool.submit(gaps, tm.util.concatenate(list(foam.values())))
        nip = {n: j.result() for n, j in nip.items()}
        before, back, strip, after = (j.result() for j in (before, sheet, strip, after))
    ring = lambda g: [np.array(q.exterior.coords)[:-1].round(3).tolist() for q in pieces(g)]  # noqa: E731
    (HERE / "pads.json").write_text(json.dumps({
        "units": "mm, hand frame", "sheet_mm": SHEET, "z_mm": {n: [round(z, 3) for z in slab(n)] for n in pads},
        "holes_xy": HOLES, "outlines_xy": {n: ring(g) for n, g in pads.items()},
        "back": {"thickness_mm": BACK, "plan_xy": ring(back["plan"])[0], "flat_xy": ring(back["flat"])[0]}}) + "\n")
    tm.util.concatenate(list(foam.values())).export(HERE / "pads.stl")
    draw(layout(pads, back))
    preview(pads, back)
    files = [CAD / "hardware/assembly/hand_10.json", CAD / "hardware/assembly/stl/palm_10.stl",
             *(BUILD / f"skin_{p}.npz" for p in POSES)]
    vol = sum(g.area for g in pads.values()) * SHEET / 1000
    vol_back = back["flat"].area * BACK / 1000
    room = back["room"]
    report = {"units": "mm", "inputs_sha256": {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in files},
              "palm_gap_bare": before, "palm_gap_with_pad": after, "cloth_sag_to_joint_nip": nip,
              "palm_pad": {"cm3": vol, "layer_cm2": {n: g.area / 100 for n, g in pads.items()}},
              "back_sheet": {"cm3": vol_back, "cm2": back["flat"].area / 100, "rail_to_skin_min": room.min(),
                             "rail_to_skin_median": float(np.median(room))},
              "grams_at_0.1_g_per_cm3": {"palm_pad": vol * 0.1, "back_sheet": vol_back * 0.1},
              "index_strip_1p5_below_skin": strip}
    (HERE / "report.json").write_text(json.dumps(plain(report), indent=1) + "\n")
    print(json.dumps(plain({k: v for k, v in report.items() if k != "inputs_sha256"})))


if __name__ == "__main__":
    main()
