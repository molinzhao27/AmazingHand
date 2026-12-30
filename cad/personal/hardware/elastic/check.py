"""python check.py   (about 20 s). Geometry against the hand's own STLs, slicer results, and the fit on invented materials.

The invented materials only test the arithmetic: hidden curve -> noisy readings -> design -> is the hidden force right?
"""

import json
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import trimesh

import strand as S
import tune

sys.path.insert(0, str(S.HERE.parent / "dynamics"))


def readings(curve, pieces, rng, area, read, loads=np.arange(50, 901, 50), lost=0.12):
    """Up and down on hanging weights, gaps read to `read` mm (1 sigma), `lost` of the force missing on the way down."""
    gap0 = sum(l for l, _ in pieces)
    f = np.r_[loads, loads[::-1]] * tune.G
    up = np.r_[np.ones(len(loads), bool), np.zeros(len(loads), bool)]
    gap = np.array([curve.stretched(v * (1 + lost / 2 * (-1 if u else 1)), pieces) + rng.normal(0, read) for v, u in zip(f, up)])
    keep = gap < 1.45 * gap0
    return dict(area=area, gap0=gap0 + rng.normal(0, read), gap=gap[keep], f=f[keep], up=up[keep])


def round_trip(case):
    """Coupons, design, then hang the designed strand in the hidden material and compare with the targets."""
    label, digit, E, c, dead, seed, read = case
    rng, truth = np.random.default_rng(seed), S.Curve(E, c, dead)
    from slicing import COUPONS

    data = {(i, ""): readings(truth, [(100.0, S.area(w, n) * (1 + rng.normal(0, 0.03)))], rng, S.area(w, n), read) for i, (n, w) in enumerate(COUPONS)}
    curve, rms, _ = tune.fit(data)
    rows = tune.plan(digit, curve, samples=[tune.fit(data, rng)[0] for _ in range(20)])
    A = [S.area(r["width_mm"], r["layers"]) for r in rows]
    real = 100 * tune.errors(S.spans(digit), tune.achieved(S.spans(digit), [r["mark_gap_mm"] for r in rows], A, truth))
    # hang the strand itself
    hung = {("s", r["span"]): readings(truth, S.pieces(r["mark_gap_mm"], A[i], A[i - 1] if i else None, A[i + 1] if i + 1 < len(A) else None), rng, A[i], read)
            for i, r in enumerate(rows)}
    seen = [v["error_pct"] for v in tune.verify(digit, hung, 1.0)]
    band = max(b[1] - b[0] for r in rows for b in r["band_90_pct"]) / 2
    return label, digit, float(abs(real).max()), float(np.nanmax(abs(np.array(seen, float) - real))), round(rms, 3), band


def pockets():
    """Where the knot pocket really ends on the hand's printed bases, and the open bore ahead of it."""
    import model as M  # ../dynamics
    from hardware.frames import ASM

    geo = M.build(M.side.REAL).geo
    parts, out = json.loads((ASM / "hand_10.json").read_text())["parts"], {}
    for n in ("index", "middle", "ring", "little"):
        p, g = parts[n + "_base"], geo[n]
        m = trimesh.load(S.PERSONAL / p["stl"])
        m.apply_transform(np.linalg.inv(np.array(g.frame)) @ np.array(p["print_to_hand"]))
        y, r = np.arange(-9.5, -4.5, 0.05), g.dims.line_r[0]
        wall = m.contains(np.c_[np.full(len(y), 1.3), y, np.full(len(y), r)])
        a = S.anchor(n)
        assert abs(g.clamps[0][0] - a) < 1e-6, (n, "model anchor")
        ring = np.array([[0.8 * np.cos(t), a + 1.0, r + 0.8 * np.sin(t)] for t in np.linspace(0, 6.2, 12)])
        head = np.array([[x, a - v, r - 0.7 + z] for x in (-1.6, 0, 1.6) for v in (0.05, 2.35) for z in (0, 2.0)])
        out[n] = dict(wall_y=round(float(y[wall][0]), 2), used=round(a, 2), bore_open=bool(not m.contains(ring).any()), head_fits=bool(not m.contains(head).any()))
    return out


def main():
    ok, note = {}, {}
    cases = [(l, d, *m, s) for l, m in {"straight": (50, np.inf, 0.0), "softening": (62, 0.8, 0.0), "thin skin": (56, 2.0, 0.03)}.items()
             for d in ("index", "ring") for s in (1, 2, 3, 4)]
    cases = [(*c, 0.1) for c in cases] + [(*c, 0.25) for c in cases]  # caliper, then ruler
    with ProcessPoolExecutor(6) as pool:
        trips, hand = pool.map(round_trip, cases), pool.submit(pockets)
        trips, hand = list(trips), hand.result()
    note["pockets"] = hand
    ok["head_position_matches_the_hand"] = all(abs(v["wall_y"] - v["used"]) < 0.11 and v["bore_open"] and v["head_fits"] for v in hand.values())
    rep = json.loads((S.HERE / "slicing.json").read_text())
    off, beads = S.laid_limits()
    ok["laid_section_formula_matches_slicer"] = off < 0.002 and beads == {2.0}
    plates = rep["plates"]
    ok["settings_taken_and_projects_clean"] = all(p["project_clean"] and not p["settings_not_taken"] for p in plates.values())
    q = [s for p in plates.values() for s in p["strands"].values()]
    note["worst_constant_section_error_pct"] = max(s["constant_sections"]["worst_error_pct"] for s in q)
    note["weakest_transition_vs_thinner_side"] = min(s["weakest_vs_thinner_side"] or 1 for s in q)
    ok["constant_sections_within_5pct"] = note["worst_constant_section_error_pct"] < 5
    ok["no_weak_spot_at_transitions"] = note["weakest_transition_vs_thinner_side"] > 0.95
    diag = max(np.hypot(w, n * S.LAYER) for n in S.LAYERS for w in S.WIDTH)
    note["widest_corner_to_corner_mm"] = round(float(diag), 2)
    ok["fits_1p7_bore"] = diag < 1.5
    stl = {f.stem: trimesh.load(f) for f in (S.HERE / "out").glob("*.stl")}
    ok["strands_watertight_one_body"] = len(stl) >= 5 and all(m.is_watertight and m.body_count == 1 for m in stl.values())
    half = len(trips) // 2
    for tool, t in (("caliper_0p1mm", trips[:half]), ("ruler_0p25mm", trips[half:])):
        note[tool] = dict(true_error_pct=dict(median=round(float(np.median([v[2] for v in t])), 1), worst=round(max(v[2] for v in t), 1)),
                          verify_misreads_by_pct=dict(median=round(float(np.median([v[3] for v in t])), 1), worst=round(max(v[3] for v in t), 1)),
                          half_band_pct=round(float(np.median([v[5] for v in t])), 1), runs=len(t))
    ok["caliper_design_within_10pct"] = note["caliper_0p1mm"]["true_error_pct"]["worst"] < 10
    ok["caliper_verify_within_8pct"] = note["caliper_0p1mm"]["verify_misreads_by_pct"]["worst"] < 8
    ok = {k: bool(v) for k, v in ok.items()}
    print(json.dumps(note, indent=1))
    print(json.dumps(ok, indent=1), "ALL PASS" if all(ok.values()) else "FAILED")
    (S.HERE / "check.json").write_text(json.dumps(dict(checks=ok, **note), indent=1) + "\n")
    return not all(ok.values())


if __name__ == "__main__":
    raise SystemExit(main())
