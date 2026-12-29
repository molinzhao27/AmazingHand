#!/usr/bin/env python3
"""Stage 2 (no photos needed): observations.json + landmarks.json -> measurements.json.

  python measure.py            # write
  python measure.py --check    # recompute and compare with the committed file
"""
import argparse, json, pathlib
import numpy as np

HERE = pathlib.Path(__file__).parent
O = json.loads((HERE / "observations.json").read_text()); L = json.loads((HERE / "landmarks.json").read_text())
C = np.array(O["principal_point_px"]); DIG = ("index", "middle", "ring", "pinky"); DORSAL = ("6876", "6877", "6878")
N = 400
# 1-sigma assumptions that the photos cannot settle
SCALE_SD = .012                      # AR ruler scale (tick pitch vs rounded labels disagree by about this)
PX = {"mcp": 8., "default": 2.5}     # landmark reading, px
PALM_Z = {"tip": (13, 4), "dip": (15, 4), "pip": (18, 4), "base_crease": (23, 5), "ip": (20, 7), "web": (14, 5), "wrist": (30, 12)}


def rmat(r):
    th = np.linalg.norm(r); k = r / th; K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


class View:
    def __init__(s, f, cam, scale):
        s.R, s.t, s.f, s.k = rmat(np.array(cam[:3])), np.array(cam[3:]), f, scale; s.o = -s.R.T @ s.t
    def at(s, p, z):
        """Pixel -> scaled table xyz on the plane of true height z (mm)."""
        d = np.r_[(np.asarray(p, float) - C) / s.f, 1] @ s.R; q = s.o + d * ((z / s.k - s.o[2]) / d[2]); return q * s.k
    def on(s, p, surf, frac=1.):
        z = 15.
        for _ in range(5): z = frac * surf(s.at(p, z)[:2])     # contracts by >5x per step
        return s.at(p, z)


def tick_scale(v):
    """mm per solver unit from the half-inch ticks; also the un-rounded ruler length in inches."""
    a, b = map(np.array, L["ruler_dots"]["6877"]); u = (b - a) / np.linalg.norm(b - a)
    T = {int(k): x for k, x in L["tick_px_from_top_dot_6877"].items()}; base = v.at(a + u * T[0], 0); idx = np.array(sorted(T))
    s = np.array([np.linalg.norm(v.at(a + u * T[i], 0) - base) for i in idx]); m, c = np.polyfit(idx, s, 1)
    return 12.7 / m, (np.linalg.norm(v.at(a, 0) - base) - c) / m / 2


def surface(grid, scale, rng=None):
    """Smoothed dorsal height field: robust local-linear fit of the triangulated bins."""
    g = np.array(grid); xy = g[:, :2] * scale; z = g[:, 2] * scale; sg = np.hypot(g[:, 3], 2.) * scale
    if rng is not None: z = z + rng.normal(0, sg)
    def h(p, bw=15.):
        d = xy - p; w0 = np.exp(-(d ** 2).sum(1) / 2 / bw ** 2) / sg ** 2; w = w0.copy(); A = np.c_[np.ones(len(d)), d / bw]
        for _ in range(5):
            B = (A * w[:, None]).T; c = np.linalg.solve(B @ A + np.diag([1e-9, .05, .05]), B @ z)
            w = w0 / (1 + ((z - A @ c) / 6) ** 2)
        return float(np.clip(c[0], 5, 75))
    return h


def run(fk, rng=None):
    S = O["solutions"][fk]; f = float(fk); cams = dict(zip(O["views"], S["cameras_rvec_t_mm"]))
    k, inch = tick_scale(View(f, cams["6877"], 1.))
    if rng is not None: k *= 1 + rng.normal(0, SCALE_SD)
    V = {q: View(f, c, k) for q, c in cams.items()}; surf = surface(S["height_grid_x_y_z_sigma_n"], k, rng)
    def j(p, kind="default"): return np.array(p, float) if rng is None else np.array(p) + rng.normal(0, PX.get(kind, PX["default"]), 2)
    frac = lambda m, sd=.12: m if rng is None else rng.normal(m, sd)
    R = {}; per = {}
    # wrist and frame, averaged over the dorsal views
    W = {s: np.mean([V[q].on(j(L["dorsal"][q]["wrist"][s]), surf, frac(.55)) for q in DORSAL], 0) for s in ("radial", "ulnar")}
    P = {d: {} for d in DIG + ("thumb",)}
    for d in P:
        for q in DORSAL:
            for n, p in L["dorsal"][q].get(d, {}).items():
                per.setdefault((d, n), []).append(V[q].on(j(p, n), surf, .55 if n == "tip" else 1.))
    for (d, n), v in per.items(): P[d][n] = np.mean(v, 0)
    web = {w: np.mean([V[q].on(j(L["dorsal"][q]["web"][w]), surf, .55) for q in DORSAL], 0) for w in L["dorsal"]["6876"]["web"]}
    org = (W["radial"] + W["ulnar"]) / 2; y = (P["middle"]["mcp"] - org)[:2]; y /= np.linalg.norm(y)
    x = np.array([y[1], -y[0]]); x = x if x @ (W["ulnar"] - org)[:2] > 0 else -x
    T = lambda p: np.array([(p - org)[:2] @ x, (p - org)[:2] @ y, p[2]])
    for d in P:
        for n, p in P[d].items(): R[f"position.{d}.{n}"] = T(p)
    for w, p in web.items(): R[f"position.web.{w}"] = T(p)
    for s, p in W.items(): R[f"position.wrist.{s}"] = T(p)
    E = {e: np.mean([V[q].on(j(L["dorsal"][q]["palm_edges"][e]), surf, frac(.5)) for q in DORSAL], 0) for e in L["dorsal"]["6876"]["palm_edges"]}
    for e, p in E.items(): R[f"position.palm_edge.{e}"] = T(p)
    dist = lambda a, b: np.linalg.norm(a - b)
    for d in DIG:
        p = P[d]; R[f"length.{d}.proximal"] = dist(p["mcp"], p["pip"]); R[f"length.{d}.middle"] = dist(p["pip"], p["dip"])
        # tip mark is the silhouette at mid-height, so use plan distance for the distal segment
        R[f"length.{d}.distal"] = dist(p["dip"][:2], p["tip"][:2])
        R[f"length.{d}.mcp_to_tip"] = sum(R[f"length.{d}.{s}"] for s in ("proximal", "middle", "distal"))
        v = T(p["pip"]) - T(p["mcp"]); R[f"angle.{d}.splay_deg"] = np.degrees(np.arctan2(v[0], v[1]))
        for n in ("pad", "dip", "pip", "proximal"):
            w = []
            for q in DORSAL:
                c = O["chords"][q].get(d, {}).get(n)
                if c:
                    z = frac(.5) * surf(V[q].on(np.mean(c, 0), surf)[:2]); w.append(dist(V[q].at(c[0], z), V[q].at(c[1], z)))
            R[f"width.{d}.{n}"] = np.mean(w) + (0 if rng is None else rng.normal(0, .35))
    R["palm.breadth_mcp_with_soft_tissue"] = dist(E["mcp_radial"], E["mcp_ulnar"]); R["palm.wrist_breadth_dorsal_view"] = dist(W["radial"], W["ulnar"])
    R["palm.mcp_center_span_index_pinky"] = dist(P["index"]["mcp"], P["pinky"]["mcp"])
    for a, b in zip(DIG, DIG[1:]): R[f"palm.mcp_pitch_{a}_{b}"] = dist(P[a]["mcp"], P[b]["mcp"])
    R["palm.wrist_to_middle_mcp"] = T(P["middle"]["mcp"])[1]; R["palm.wrist_to_middle_tip"] = T(P["middle"]["tip"])[1]
    # palm-up view: heights are assumed, so this is a cross-check
    D = L["palm_6880"]; v = V["6880"]; z = {n: (m if rng is None else rng.normal(m, s)) for n, (m, s) in PALM_Z.items()}
    for d in DIG + ("thumb",):
        q = {n: v.at(j(p), z[n]) for n, p in D[d].items()}
        for nm, a, b in (("distal", "tip", "dip" if d != "thumb" else "ip"), ("middle", "dip", "pip"), ("pip_to_base_crease", "pip", "base_crease")):
            if a in q and b in q: R[f"palm_view.{d}.{nm}"] = dist(q[a][:2], q[b][:2])
        for n, c in O["chords"]["6880"].get(d, {}).items(): R[f"palm_view.{d}.width_{n}"] = dist(v.at(c[0], z["tip"] * .6), v.at(c[1], z["tip"] * .6))
    c = {n: v.at(j(p), z["wrist"]) for n, p in D["wrist_crease"].items()}
    R["palm_view.wrist_crease_breadth"] = dist(c["ulnar"], c["radial"]); R["palm_view.wrist_crease_to_middle_tip"] = dist(c["center"][:2], v.at(j(D["middle"]["tip"]), z["tip"])[:2])
    R["palm_view.breadth_mcp"] = dist(*(v.at(j(p), 13) for p in D["palm_edges"].values()))
    # side views: height of the radial border over the table is assumed
    zs = 72 if rng is None else rng.normal(72, 14)
    side = lambda q, p, a, b: dist(V[q].at(j(p[a]), zs), V[q].at(j(p[b]), zs)); th = {q: L["side"][q]["thumb"] for q in ("6879", "6881")}
    R["side_view.thumb.distal"] = np.mean([side(q, t, "tip", "ip") for q, t in th.items()]); R["side_view.thumb.proximal"] = np.mean([side(q, t, "ip", "mcp") for q, t in th.items()])
    R["side_view.thumb.width_ip"] = np.mean([side(q, L["side"][q]["thumb_width_ip"], 0, 1) for q in th])
    R["side_view.index.depth_pip"] = side("6881", L["side"]["6881"]["index_depth_pip"], 0, 1); R["side_view.hand_depth_mcp_oblique_upper_bound"] = side("6881", L["side"]["6881"]["hand_depth_mcp"], 0, 1)
    # what a naive reading on the table ruler would give
    n = lambda a, b: dist(V["6877"].at(a, 0), V["6877"].at(b, 0)); q = L["dorsal"]["6877"]; mid = np.mean([q["wrist"]["radial"], q["wrist"]["ulnar"]], 0)
    R["bias.uncorrected_wrist_to_middle_tip"] = n(mid, q["middle"]["tip"]); R["bias.uncorrected_wrist_breadth"] = n(q["wrist"]["radial"], q["wrist"]["ulnar"])
    R["bias.uncorrected_palm_breadth"] = n(q["palm_edges"]["mcp_radial"], q["palm_edges"]["mcp_ulnar"])
    dots = {q: [V[q].at(p, 0) for p in d] for q, d in L["ruler_dots"].items()}
    R["ruler.long_in"] = np.mean([dist(d[0], d[-1]) for d in dots.values()]) / 25.4; R["ruler.short_in"] = np.mean([dist(d[0], d[1]) for d in dots.values() if len(d) == 3]) / 25.4
    R["ruler.tick_length_in"] = inch; R["ruler.scale_mm_per_solver_unit"] = k
    spread = {f"{d}.{n}": float(np.sqrt(np.mean(np.sum((np.array([T(p) for p in v])[:, :2] - np.mean([T(p)[:2] for p in v], 0)) ** 2, 1)))) for (d, n), v in per.items() if len(v) > 1}
    return R, spread


def compute():
    R0, spread = run("1500"); rng = np.random.default_rng(7); keys = list(O["solutions"]); acc = {k: [] for k in R0}
    for i in range(N):
        r, _ = run(keys[i % 3], rng)
        for k in acc: acc[k].append(r[k])
    r1 = lambda v: np.round(np.asarray(v, float), 1).tolist(); r2 = lambda v: np.round(np.asarray(v, float), 3).tolist(); out = {}
    for k, v in R0.items():
        rr = r2 if k.startswith("ruler") else r1; node = out; *h, t = k.split(".")
        for q in h: node = node.setdefault(q, {})
        node[t] = {"value": rr(v), "u95": rr(1.96 * np.std(acc[k], 0))}
    return {"schema": "open-hand-photo-fit/1", "hand": "right", "units": "mm unless the key says deg or in",
            "frame": "origin at wrist-crease centre; +x to pinky, +y distal through the middle MCP, +z dorsal; z = 0 is the table (volar contact) plane, not the crease height",
            "point_meaning": "mcp/pip/dip/thumb joints are dorsal skin points over the joint, tip/web/edge points are silhouettes at about half thickness",
            "u95": "95% half-width from Monte Carlo (focal length, ruler scale, heights, landmark reading)", **out,
            "dorsal_view_to_view_rms_mm": {k: round(v, 1) for k, v in spread.items()}}


def close(a, b):
    if isinstance(a, dict): return isinstance(b, dict) and a.keys() == b.keys() and all(close(a[k], b[k]) for k in a)
    if isinstance(a, str): return a == b
    return np.allclose(a, b, atol=.11)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--check", action="store_true"); a = ap.parse_args(); m = compute(); F = HERE / "measurements.json"
    if a.check: ok = close(json.loads(F.read_text()), json.loads(json.dumps(m))); print("match" if ok else "MISMATCH"); raise SystemExit(not ok)
    F.write_text(json.dumps(m, indent=1) + "\n")
    def show(n, p=""):
        for k, v in n.items():
            if isinstance(v, dict): print(f"{p}{k:36s}", v["value"], "+-", v["u95"]) if "value" in v else show(v, p + k + ".")
            else: print(p + k, v)
    show(m)
