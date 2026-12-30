"""Size the glove and find where a thin film stretches, hangs loose, gets nipped or meets a sharp edge.

    python fit.py [--thickness 0.12] [--glove my_glove.json] [--pad other_pad.stl] [--cache DIR]

About 25 s on two processes. Writes report.json. The hand is the released CAD. Rubber numbers are ranges.
"""
import twocores  # noqa: F401  isort: skip
import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import trimesh as tm
from scipy.spatial import ConvexHull

import film
from geometry import (CARRIER, CAD, HERE, JOINT_LIMITS, KIN, LINKS, MANIFEST, NAMES, TARGET, bodies, check_cache, cut,
                      fingerprint, girth, in_link, lines, link, part, plain, poses, signed)

SIZES = json.loads((HERE / "sizes.json").read_text())
EXPOSED = json.loads((CAD / "glove/hand_input.json").read_text())["fingers"]
JOINT = {n: ["MCP", "IP"] if n == "thumb" else ["MCP", "PIP", "DIP"] for n in NAMES}
SHOWN = ("straight", "rest", "bottle", "folded", "fist")
STRETCH_LIMIT = 0.20    # everyday wear stretch around a finger, working value
FOLD_LIMIT = 2.5        # spare film pinched flat, working value
CUFF_PULL = 6.0         # mm the glove is drawn towards the wrist before the band goes on
EDGE_DEG = 35           # a convex edge this sharp can nick film
TOUCH = 0.25            # mm from the taut surface counts as touching


def glove(size, measured=None):
    if measured:
        g = dict(measured)
        g["source"] = "measured"
        return g
    e, i = SIZES["estimate"], list(SIZES["palm_flat_width"]).index(size)
    w = SIZES["palm_flat_width"][size]
    mid = {n: w * s for n, s in e["width_share"].items()}
    return {"size": size, "palm_flat_width": w, "length": SIZES["length"], "cuff_flat_width": w * SIZES["cuff_flat_width_share"],
            "finger_flat_width_mid": mid, "finger_flat_width_tip": {n: v * e["tip_share"] for n, v in mid.items()},
            "finger_length": {n: v + e["length_step"] * (i - 1) for n, v in e["length_at_S"].items()},
            "source": "palm and length: maker's sheet. fingers: estimate"}


def fillers():
    p = HERE / "changes.json"
    if not p.exists():
        return {}
    rows = json.loads(p.read_text())
    return {n: (r["bone"], tm.load_mesh(HERE / r["stl"])) for n, r in rows.items() if r["op"] == "add"}


def stations(with_filler):
    """Girth of each bare or wrapped digit link, square to the bone."""
    extra, out = fillers() if with_filler else {}, {}
    for n, ids in LINKS.items():
        for j, b in enumerate(ids):
            m = [link(b)] + [in_link(f, b) for k, f in extra.values() if k == b]
            length = KIN.specs[n].lengths[j]
            for name, u in (("a", 0.35), ("mid", 0.5), ("b", 0.65)):
                pts = np.concatenate([cut(x, u * length) for x in m])
                out.setdefault(n, {}).setdefault(["proximal", "middle", "distal"][j if n != "thumb" else 2 * j], {})[name] = girth(pts)
    return out


def palm_girths():
    """Tape girth of everything across the palm at several heights, with and without the thumb."""
    out = {}
    for name, q in poses().items():
        T = KIN.transforms(q)
        placed = {b: m.copy().apply_transform(T[b]) for b, m in bodies().items()}
        rows = {}
        for y in np.arange(4, 100, 6.0):
            f = np.concatenate([cut(m, y) for b, m in placed.items() if b not in (13, 14, 15)])
            t = np.concatenate([cut(m, y) for m in placed.values()])
            rows[float(y)] = (girth(f), girth(t))
        out[name] = rows
    return out


def slabs(meshes, step=4.0, axis=1):
    """Taut film sections. Each point set comes with its 2D hull so depth below the film is easy to read."""
    v = np.concatenate([m.vertices for m in meshes])
    lo, hi = v[:, axis].min(), v[:, axis].max()
    keep = [i for i in range(3) if i != axis]
    for a in np.arange(lo, hi, step):
        w = v[(v[:, axis] >= a - 1) & (v[:, axis] <= a + step + 1)][:, keep]
        if len(w) > 3 and np.ptp(w, axis=0).min() > 0.5:
            yield a, a + step, ConvexHull(w), keep


def depth(p2, hull):
    return -(hull.equations[:, :-1] @ p2.T + hull.equations[:, -1:]).max(0)


def sharp_edges(mesh):
    """Midpoints, lengths and angles of convex sharp edges."""
    ang = np.degrees(mesh.face_adjacency_angles)
    k = mesh.face_adjacency_convex & (ang > EDGE_DEG)
    e = mesh.vertices[mesh.face_adjacency_edges[k]]
    return e.mean(1), np.linalg.norm(e[:, 1] - e[:, 0], axis=1), ang[k]


def snags(with_filler=True):
    """Length of sharp edge that a taut film actually rests on, part by part, in the rest pose."""
    extra = fillers() if with_filler else {}
    regions = {f"{n}{j}": [b] for n, ids in LINKS.items() for j, b in enumerate(ids)}
    regions |= {"palm": [0, 16, 17, 18, 19], "thumb base": [13]}
    rows = {}
    for region, ids in regions.items():
        bone = ids[0] if len(ids) == 1 else None
        fr = (lambda m, b=bone: in_link(m, b)) if bone not in (None, 13) else (lambda m: m)  # noqa: E731
        axis = 1
        if region == "thumb base":  # the metacarpal's own axis
            z = KIN.neutral_inv[13]
            fr = lambda m, z=z: m.copy().apply_transform(z)  # noqa: E731
        soft = [fr(f) for b, f in extra.values() if b in ids]
        names = [n for n, p in MANIFEST["parts"].items() if p["bone"] in ids]
        ms = {n: fr(part(n)) for n in names}
        sections = list(slabs(list(ms.values()) + soft, axis=axis))
        for n, m in ms.items():
            p, length, _ = sharp_edges(m)
            hit = np.zeros(len(p), bool)
            for a, b, h, keep in sections:
                s = (p[:, axis] >= a) & (p[:, axis] < b)
                hit[s] |= depth(p[s][:, keep], h) < TOUCH
            if length[hit].sum() > 0.5:
                rows[n] = {"region": region, "metal": MANIFEST["parts"][n]["group"] in ("steel", "pin"),
                           "sharp_mm_on_film": length[hit].sum(),
                           "where_mm": p[hit][np.argmax(length[hit])]}
    return dict(sorted(rows.items(), key=lambda r: (-r[1]["metal"], -r[1]["sharp_mm_on_film"])))


def nips(job):
    """Each closing joint gap: how far below the taut film it starts, pose by pose."""
    digit, thickness = job
    chain, P = [CARRIER[digit]] + LINKS[digit], {k: poses()[k] for k in SHOWN}
    T = {k: KIN.transforms(q) for k, q in P.items()}
    out = {}
    for joint, a, b in zip(JOINT[digit], chain, chain[1:]):
        A, B = bodies()[a], bodies()[b]
        hinge = KIN.neutral[b][:3, 3]
        near = lambda m: m.vertices[np.linalg.norm(m.vertices - hinge, axis=1) < 16]  # noqa: E731
        p = B.sample(24000, seed=1)
        p = p[np.linalg.norm(p - hinge, axis=1) < 14]
        gap = {k: signed(tm.transform_points(p, np.linalg.inv(T[k][a]) @ T[k][b]), A) for k in P}
        opens = np.max(list(gap.values()), 0) > 2.0
        out[joint] = {}
        for k in P:
            w = opens & (gap[k] < 2 * thickness + 0.3)
            if w.sum() < 6:
                out[joint][k] = None
                continue
            hull = ConvexHull(np.concatenate([tm.transform_points(near(A), T[k][a]), tm.transform_points(near(B), T[k][b])]))
            out[joint][k] = max(0.0, float(np.percentile(depth(tm.transform_points(p[w], T[k][b]), hull), 5)))
    return digit, out


def radii(n):
    """Mean distance of the back and palm surface from the joint axis line, all links."""
    z = [cut(link(b), 0.5 * KIN.specs[n].lengths[j])[:, 1] for j, b in enumerate(LINKS[n])]
    return float(np.mean([v.max() for v in z])), float(np.mean([-v.min() for v in z]))


def web(n):
    """Hinge-to-web distance and film-covered bone lengths."""
    length = list(KIN.specs[n].lengths)
    shown = EXPOSED[n]["exposed_length"] if n != "thumb" else sum(length)
    return sum(length) - shown, length


def axial(g, thickness):
    """Along each finger: stretch on the back, film to spare on the palm side, and the glove's push to open.

    web_seated: the glove's crotches are pulled home, so the short finger tube does all the stretching. Upper bound.
    web_floating: film slides freely down to the wrist band, set CUFF_PULL mm short with the hand straight. Lower bound.
    """
    out, cuff_pull = {}, CUFF_PULL
    for n in NAMES:
        rb, rp = radii(n)
        back0, lengths = web(n)
        lengths = [lengths[0] - back0, *lengths[1:]]
        reach = float(KIN.points(poses()["straight"])[n][0][1]) - 6  # wrist band to knuckle
        whole = [reach + back0 + lengths[0], *lengths[1:]]
        L0, half = g["finger_length"][n], g["finger_flat_width_mid"][n]
        rows = {}
        for k in SHOWN:
            q = poses()[k][n][1:].copy()
            # the web moves with the finger base, so only joints beyond it bend the finger tube
            inner = q.copy()
            inner[0] *= 0.5 if n != "thumb" else 1.0  # half of the knuckle bend happens inside the finger tube
            row = {}
            for how, ls, free in (("web_seated", lengths, L0), ("web_floating", whole, sum(whole) - cuff_pull)):
                b, p = film.finger_paths(ls, inner, rb, rp)
                m = {e: film.closing_moment(ls, inner, rb, rp, free, half, thickness, v)[0] for e, v in film.E_MPA.items()}
                row[how] = {"back_stretch": b / free - 1, "palm_spare_mm": free - p, "opening_moment_Nmm": m}
            rows[k] = row
        out[n] = {"film_free_length": L0, "straight_length_to_cover": sum(lengths), "poses": rows}
    return out


def flexor_arm(n):
    """mm of bend line per radian at the bottle pose, joint by joint."""
    q0, out = poses()["bottle"], []
    for j in range(1, len(q0[n])):
        lo, hi = ({k: v.copy() for k, v in q0.items()} for _ in range(2))
        lo[n][j] -= 0.5
        hi[n][j] += 0.5
        out.append((KIN.pulls(hi)[n + "_flex"] - KIN.pulls(lo)[n + "_flex"]) / np.radians(1))
    return out


def palm_voids(pad):
    """The rails sit at the back, so film bridges heel to knuckles. How far behind it are the finger lines and the frame?

    line_below_section: film shrunk onto each cross section, the worst case. Below zero it lies on the lines.
    line_below_bridge: film stretched straight from heel to knuckles, the best case.
    """
    ms = [bodies()[b] for b in (0, 16, 17, 18, 19)] + ([pad] if pad is not None else [])
    solid = tm.util.concatenate(ms)
    runs = [np.concatenate([np.linspace(a, b, 24) for a, b in zip(v[:-1], v[1:])])
            for k, v in lines(KIN.rest).items() if "thumb" not in k]
    runs = np.concatenate(runs)
    runs = runs[(runs[:, 1] > 13) & (runs[:, 1] < 70)]
    near = solid.vertices[solid.vertices[:, 1] < 92]
    bridge = ConvexHull(near)
    section = np.inf
    for y in np.arange(14, 70, 4.0):
        h = ConvexHull(np.concatenate([cut(m, y) for m in ms]))
        w = runs[np.abs(runs[:, 1] - y) < 2]
        section = min(section, depth(w[:, [0, 2]], h).min())
    face = tm.Trimesh(near, bridge.simplices, process=False)
    p, i = tm.sample.sample_surface(face, 6000, seed=3)
    n = bridge.equations[i, :3]
    k = (n[:, 2] < -0.5) & (p[:, 1] > 8) & (p[:, 1] < 74)
    hollow = np.abs(signed(p[k], solid))
    return {"line_below_section_mm": section, "line_below_bridge_mm": depth(runs, bridge).min(),
            "hollow_median_mm": np.median(hollow), "hollow_deepest_mm": hollow.max()}


def pick(core, g, wrapped):
    """Every digit and palm check for one size."""
    rows, bad = {}, []
    for n in NAMES:
        r = {}
        for lk, w in (("proximal", g["finger_flat_width_mid"][n]), ("distal", g["finger_flat_width_tip"][n])):
            r[lk] = film.hoop((wrapped if lk == "proximal" else core)[n][lk]["mid"], 2 * w)
            if r[lk]["strain"] > STRETCH_LIMIT:
                bad.append(f"{n} {lk} tight")
            if r[lk]["fold_mm"] > FOLD_LIMIT:
                bad.append(f"{n} {lk} loose")
        rows[n] = r
    return rows, bad


def half(job):
    kind, arg = job
    if kind == "nips":
        return [nips((n, t)) for n, t in arg]
    if kind == "still":
        return snags(), palm_girths(), sum(v["sharp_mm_on_film"] for v in snags(False).values() if v["metal"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--thickness", type=float)
    ap.add_argument("--glove")
    ap.add_argument("--pad", default=str(CAD / "hardware/liner/pads.stl"))
    ap.add_argument("--cache")
    ap.add_argument("--out", default=str(HERE / "report.json"))
    a = ap.parse_args()
    measured = json.loads(open(a.glove).read()) if a.glove else None
    t = a.thickness if a.thickness is not None else (measured or {}).get("thickness", 0.12)
    if not 0.05 <= t <= 0.5:
        raise SystemExit("Film thickness must be 0.05 to 0.5 mm, one wall")
    check_cache()
    with ProcessPoolExecutor(2) as pool:
        one = pool.submit(half, ("nips", [(n, t) for n in ("index", "middle", "ring")]))
        two = pool.submit(half, ("still", None))
        three = pool.submit(half, ("nips", [(n, t) for n in ("little", "thumb")]))
        nip = dict(one.result() + three.result())
        snag, palm, bare_metal = two.result()
    core, wrapped = stations(False), stations(True)
    # Around the knuckles is the glove's own palm width line. Donning uses the easiest pose.
    knuckle = max(palm["rest"][y][0] for y in palm["rest"] if 60 <= y <= 84)
    thumb_in = {k: max(r[y][1] for y in r if y < 84) for k, r in palm.items()}
    ease = min(thumb_in, key=thumb_in.get)
    sizes = {}
    for s in ([measured["size"]] if measured else SIZES["palm_flat_width"]):
        g = glove(s, measured)
        rows, bad = pick(core, g, wrapped)
        bare, bare_bad = pick(core, g, core)
        full = 2 * g["palm_flat_width"]
        sizes[s] = {"glove": g, "knuckle_stretch": knuckle / full - 1, "palm_with_thumb_stretch": thumb_in["rest"] / full - 1,
                    "donning_stretch": thumb_in[ease] / full - 1, "digits": rows, "digits_unwrapped": bare,
                    "misfits": bad, "misfits_unwrapped": bare_bad, "along": axial(g, t),
                    "squeeze_kPa": {n: {e: film.squeeze(wrapped[n]["proximal"]["mid"], 2 * g["finger_flat_width_mid"][n], t, v)
                                        for e, v in film.E_MPA.items()} for n in NAMES}}
    ok = [s for s, r in sizes.items() if 0 <= r["knuckle_stretch"] <= 0.15]
    best = min(ok or sizes, key=lambda s: (len(sizes[s]["misfits"]), abs(sizes[s]["knuckle_stretch"] - 0.06)))
    pinch = {}
    for n, js in nip.items():
        for j, by in js.items():
            for k, d in by.items():
                if d is None or k not in ("rest", "bottle", "folded", "fist"):
                    continue
                spare = {h: v["palm_spare_mm"] for h, v in sizes[best]["along"][n]["poses"][k].items()}
                hits = [h for h, v in spare.items() if v > 0 and v / 2 > d]
                pinch.setdefault(f"{n} {j}", {})[k] = {"gap_below_film_mm": d, "palm_spare_mm": spare,
                                                       "can_reach": ["no", "if film gathers", "yes"][len(hits)]}
    arm = {n: flexor_arm(n) for n in NAMES}
    along = sizes[best]["along"]
    drag = {h: {n: {e: max(along[n]["poses"]["bottle"][h]["opening_moment_Nmm"][e] / x for x in arm[n]) for e in film.E_MPA}
                for n in NAMES} for h in ("web_floating", "web_seated")}
    window = {n: {"flat_width_mid_finger": [wrapped[n]["proximal"]["mid"] / 2 / (1 + STRETCH_LIMIT), wrapped[n]["proximal"]["mid"] / 2 + FOLD_LIMIT],
                  "flat_width_tip": [core[n]["distal"]["mid"] / 2 / (1 + STRETCH_LIMIT), core[n]["distal"]["mid"] / 2 + FOLD_LIMIT],
                  "shortest_finger_mm": film.finger_paths([web(n)[1][0] - web(n)[0], *web(n)[1][1:]],
                                                          poses()["bottle"][n][1:], *radii(n))[0] / (1 + 2 * STRETCH_LIMIT)}
              for n in NAMES}
    pad = tm.load_mesh(a.pad) if a.pad and a.pad != "none" else None
    heel = girth(cut(bodies()[0], 4.0))
    report = {"units": "mm, N, kPa", "status": "Calculated from CAD. No glove has been fitted.",
              "film_thickness": t, "rubber_E_MPa": film.E_MPA, "hand_sha256": fingerprint(),
              "limits": {"stretch_around_finger": STRETCH_LIMIT, "flat_fold_mm": FOLD_LIMIT, "sharp_edge_deg": EDGE_DEG},
              "hand_girth": {"knuckles_no_thumb": knuckle, "palm_with_thumb_rest": thumb_in["rest"],
                             "easiest_donning_pose": ease, "donning": thumb_in[ease], "wrist_heel": heel},
              "digit_girth_bare": core, "digit_girth_wrapped": wrapped, "suggested_size": best, "measure_on_glove": window,
              "sizes": sizes, "pinch": pinch, "extra_line_pull_at_bottle_N": drag, "flexor_arm_mm": arm,
              "metal_edge_on_film_mm": {"bare": bare_metal, "with_fillers": sum(v["sharp_mm_on_film"] for v in snag.values() if v["metal"])},
              "snag_edges": snag, "palm_open": palm_voids(None), "palm_with_pad": palm_voids(pad) if pad is not None else None,
              "bottle": TARGET["diameter_mm"]}
    open(a.out, "w").write(json.dumps(plain(report), indent=1) + "\n")
    r = plain(report)
    print("girth", r["hand_girth"])
    for s, v in r["sizes"].items():
        print(s, "knuckle", v["knuckle_stretch"], "donning", v["donning_stretch"], "misfits", v["misfits"], "| bare:", v["misfits_unwrapped"])
    print("suggested", best, "\nwindow", json.dumps(r["measure_on_glove"]))
    print("pinch", json.dumps({k: {q: c["can_reach"] for q, c in v.items() if c["can_reach"] != "no"} for k, v in r["pinch"].items()}))
    print("line pull N", r["extra_line_pull_at_bottle_N"], "\nopen palm", r["palm_open"], "\nwith pad", r["palm_with_pad"])
    print("bottle back stretch", {n: {h: v["back_stretch"] for h, v in r["sizes"][best]["along"][n]["poses"]["bottle"].items()} for n in NAMES})
    print("metal edge", r["metal_edge_on_film_mm"])
    print("snags", *[f"{n}: {v['sharp_mm_on_film']} {'METAL' if v['metal'] else ''} {v['where_mm']}" for n, v in list(r["snag_edges"].items())[:20]], sep="\n  ")


if __name__ == "__main__":
    main()
