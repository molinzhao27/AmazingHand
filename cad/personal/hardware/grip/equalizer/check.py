"""Clearance, force and travel checks through the whole motion. Writes report.json. A few seconds on two cores.

    python check.py
"""

import json
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations, product
from math import degrees

import cadquery as cq
import equalizer as e
import balance as m
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

POSES = {                                          # desk-side tendon travel, mm (assist, main)
    "open": (0.0, 0.0), "bottle_low": (2.6, 6.0), "bottle_high": (4.2, 11.0), "bottle_loaded": (8.1, 14.0),
    "fist_low": (9.0, 21.0), "fist_high": (10.0, 27.0), "fist_loaded_middle": (13.9, 29.6),
}
MISMATCH = {                                       # one tendon ahead, stopped, or broken, to the end of the work travel
    "assist_3mm_ahead": (13.0, 23.0), "main_3mm_ahead": (6.0, 28.0),
    "assist_jammed_at_0": (0.0, m.X_WORK / (1 - m.SPLIT)), "main_jammed_at_0": (m.X_WORK / m.SPLIT, 0.0),
    "assist_jammed_at_bottle": (4.2, (m.X_WORK - m.SPLIT * 4.2) / (1 - m.SPLIT)),
    "main_jammed_at_bottle": ((m.X_WORK - (1 - m.SPLIT) * 11) / m.SPLIT, 11.0),
}


def gap(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    return d.Value()


def overlap(a, b):
    v = a.intersect(b)
    return v.Volume() if v.Solids() else 0.0


def motion_rows():
    rows = {}
    for name, (assist, main) in (POSES | MISMATCH).items():
        s = m.solve(assist, main)
        w = m.wraps(s)
        rows[name] = dict(assist_mm=assist, main_mm=main, carriage_mm=s["x"], drum_mm=s["drum"], output_pulley_deg=s["out"],
                          wraps_deg=w, wraps_ok=all(m.ANCHOR_WRAP - 0.01 <= v < 350 for v in w.values()),
                          carriage_ok=m.X_HOME <= s["x"] <= m.X_WORK + 1e-6)
    for name, out in (("main_broken", m.X_END / m.R_ASSIST), ("assist_broken", -m.X_END / m.R_MAIN)):
        # The pulley unwinds the sound tendon at zero pull until the rear stop. Broken main: the assist stays, x - r * angle = 0.
        w = {"assist": m.HOME_WRAP["assist"] - degrees(out)} if name == "main_broken" else {"main": m.HOME_WRAP["main"] + degrees(out)}
        rows[name] = dict(carriage_mm=m.X_END, output_pulley_deg=-degrees(out), wraps_deg=w,
                          wraps_ok=all(v >= m.ANCHOR_WRAP - 0.01 for v in w.values()), carriage_ok=True)
    return rows


ALLOWED = {frozenset(p) for p in (("tray", "pin_input"), ("tray", "pin_output"), ("tray", "cap"), ("base", "lid"))}
ALLOWED |= {frozenset((f"{a}_link_{b}", f"{a}_lead")) for a in ("assist", "main") for b in ("drive", "hand")}


def loop_link():
    """The alternate link: clearances between its halves and to the body at both ends of the stroke."""
    out = []
    for x in (m.X_HOME, m.X_END):
        p = e.place(x, loops=True)
        out += [gap(p[f"{k}_link_{h}"], p[b]) for k in ("assist", "main") for h in ("drive", "hand") for b in ("base", "lid")]
        out += [gap(p[f"{k}_link_drive"], p[f"{k}_link_hand"]) for k in ("assist", "main")]
    return min(out)


XS = (m.X_HOME, 0, 4, 8, 12, 16, 20, m.X_WORK, m.X_END)


def position(i):
    """All pairs of solids, and every straight line against every solid, at one carriage position and pulley angle."""
    x = XS[i]
    parts, near, lines, bad = e.place(x, out=-37.0 * i), {}, {}, []
    for a, b in combinations(parts, 2):
        g = gap(parts[a], parts[b])
        near[f"{a} / {b}"] = (round(g, 3), x)
        if g < 1e-6 and (v := overlap(parts[a], parts[b])) > 1e-3:
            bad.append((f"{a} / {b}", x, round(v, 4)))
    for ln, s in e.lines(x).items():
        for n, p in parts.items():
            own = (n == "input_pulley") == (ln in ("input", "ground"))
            if n.endswith("pulley") and own or "_l" in n and n.startswith(ln):
                continue                           # a line lies on its own pulley and ends in its own link
            lines[f"{ln} / {n}"] = (round(gap(s, p), 3), x)
    return near, lines, bad


def clearance():
    near, lines, bad = {}, {}, []
    with ProcessPoolExecutor(2) as pool:
        for a, b, c in pool.map(position, range(len(XS))):
            for total, part in ((near, a), (lines, b)):
                for k, v in part.items():
                    total[k] = min(total.get(k, (99.0, 0)), v)
            bad += c
    return near, lines, bad


def link_travel():
    """Break links in their lanes, with the finished knots up to 1.5 mm off position."""
    need = {k: max(r[f"desk_{k}_mm"] for r in m.table()) for k in ("assist", "main")}
    rear = e.LK_HOME - e.LANE0
    return {k: dict(largest_travel_mm=v, spare_at_fist_mm=rear - v, spare_at_straight_mm=e.LANE1 - e.LK_HOME - e.LK_L,
                    ok=rear - v >= 1.5) for k, v in need.items()}


def pins():
    """Break pins: allowed band as drawn and for the worst printed unit, and the tongue width to start with."""
    out = {}
    for k in ("assist", "main"):
        drawn = max(m.pin_floor(side=s)[k] for s in (-1, 1))
        worst = max(m.pin_floor(mu, d, s)[k] for mu in (0.1, 0.2, 0.35) for d in product((-0.15, 0.15), repeat=2) for s in (-1, 1))
        out[k] = dict(target_N=m.PIN_TARGET[k], floor_as_drawn_N=drawn, floor_worst_unit_N=worst, ceiling_N=m.CAP,
                      band_as_drawn_pct=100 * (m.CAP - drawn) / (m.CAP + drawn), band_worst_unit_pct=100 * (m.CAP - worst) / (m.CAP + worst),
                      tongue_mm={n: m.tongue_for(m.PIN_TARGET[k], s) for n, s in m.LEAD_MPA.items()})
    out["0.2 mm wider tongue near 10 N, pct"] = 100 * (m.pin_break(2.0, 220) / m.pin_break(1.8, 220) - 1)
    out["0.05 mm print error near 10 N, pct"] = 100 * (m.pin_break(1.85, 220) / m.pin_break(1.8, 220) - 1)
    return out


def tolerance():
    """Corners of groove radius (+-0.15: print 0.10, line 0.05), axle friction and drag. Drum pull at target and tendon pull at trip."""
    lo = dict(drum=99.0, ratio=9.0)
    hi = dict(drum=0.0, assist=0.0, main=0.0, assist_share=0.0, ratio=0.0)
    share_lo, by_mu = 1.0, {}
    for mu in (0.1, 0.2, 0.35):
        worst, least = 0.0, (99.0,)
        for d in product((-0.15, 0.15), repeat=4):
            rm, ra, ri, rg = m.R_MAIN + d[0], m.R_ASSIST + d[1], m.R_IN + d[2], m.R_GROUND + d[3]
            f = sum(m.TARGET.values()) + m.DRAG
            split = rm / (rm + ra)
            # The bend servo must bring both tendons to target, so the worse supplied one sets the pull.
            j = mu * m.AXLE_R / (rm + ra)
            f = max(m.TARGET["assist"] / (split - j), m.TARGET["main"] / (1 - split - j)) + m.DRAG
            t = f * (rg + mu * m.AXLE_R) / (ri + rg)
            back = m.CAP * (ri + rg) / (rg - mu * m.AXLE_R)   # finger forced open against a drum pull of 12 N
            hi["drum"], lo["drum"] = max(hi["drum"], t), min(lo["drum"], t)
            hi["assist"] = max(hi["assist"], back * (split + j))
            hi["main"] = max(hi["main"], back * (1 - split + j))
            hi["assist_share"], share_lo = max(hi["assist_share"], split + j), min(share_lo, split - j)
            hi["ratio"], lo["ratio"] = max(hi["ratio"], 1 + ri / rg), min(lo["ratio"], 1 + ri / rg)
            worst = max(worst, t)
            # window of this very unit, once its own pulls are measured
            floor, ceiling = m.TRIP_FACTOR * t, m.CAP * min(1.0, m.CAP / (back * (split + j)))
            least = min(least, (100 * (ceiling - floor) / (ceiling + floor), floor, ceiling))
        t = m.pull(*m.TARGET.values(), mu=mu)
        back = m.bar(m.CAP, mu)
        floor, ceiling = m.TRIP_FACTOR * t, m.CAP * min(1.0, m.CAP / m.shares(back, mu)[1])
        by_mu[str(mu)] = dict(as_drawn=dict(drum_N=t, floor_N=floor, ceiling_N=ceiling, scatter_pct=100 * (ceiling - floor) / (ceiling + floor)),
                              worst_unit=dict(floor_N=least[1], ceiling_N=least[2], scatter_pct=least[0]))
    return dict(drum_pull_for_target_N=[lo["drum"], hi["drum"]], pull_ratio_no_friction=[lo["ratio"], hi["ratio"]],
                assist_share=[share_lo, hi["assist_share"]],
                at_12N_drum_pull={"assist_max_N": hi["assist"], "main_max_N": hi["main"]}, drum_release_window_if_used=by_mu)


def fist():
    """Free fist: the split also fixes how much main pull is left under the release window."""
    t = m.CAP / m.TRIP_FACTOR
    f = m.bar(t, m.MU["nominal"], resisting=False) - m.DRAG
    old = {r["channel"].removesuffix("_flex"): r["force_N"] for r in m.motion.calculate()[0]
           if r["case"] == "nominal" and r["channel"].removesuffix("_flex") in m.FINGERS}
    return dict(highest_working_drum_N=t, main_then_N=f * (1 - m.SPLIT), assist_then_N=f * m.SPLIT, single_tendon_fist_needed_N=old)


def least(d):
    """Pairs closer than 5 mm, nearest first, with the carriage position."""
    return {k: v for k, v in sorted(d.items(), key=lambda kv: kv[1][0]) if v[0] < 5}


def failures():
    """Single faults with the drum line at the 12 N release ceiling."""
    f = m.CAP * m.RATIO
    return {"drum release only: output pulley seized, one tendon takes all": f, "drum trip that would keep that below 12 N": m.CAP / m.RATIO,
            "with pins that all break in band: most pull in either tendon": m.CAP, "one pin broken, pull on the other tendon until the link meets its lane end": 0.0,
            "drum pull when a 12 N assist pin breaks": m.pull(m.CAP, m.CAP * (1 - m.SPLIT) / m.SPLIT)}


def rounded(v):
    if isinstance(v, float):
        return round(v, 3)
    if isinstance(v, dict):
        return {k: rounded(w) for k, w in v.items()}
    return [rounded(w) for w in v] if isinstance(v, (list, tuple)) else v


def main():
    links, pin = link_travel(), pins()
    rows, (near, lines, bad) = motion_rows(), clearance()
    moving = {k: v for k, v in near.items() if frozenset(k.split(" / ")) not in ALLOWED}
    tol = tolerance()
    table = m.write_tables()
    screws = [gap(e.cyl(x, y, 0, 25, 1.5), s) for x, y in e.SCREWS for s in (e.place(0)["tray"], *e.lines(0).values())]
    checks = {
        "no_overlap_in_motion": not bad,
        "lines_clear_plastic_by_0.25": min(v[0] for v in lines.values()) >= 0.25,
        "tray_side_gap_0.35": e.HALF - e.WALL - e.CAR_HALF >= 0.35,
        "slack_line_cannot_pass_flange": e.SHROUD < e.LINE,
        "wraps_and_travel_in_every_pose": all(r["wraps_ok"] and r["carriage_ok"] for r in rows.values()),
        "screws_clear_tray_and_lines_by_1": min(screws) >= 1.0,
        "assist_below_12N_at_12N_drum_as_drawn": m.shares(m.bar(m.CAP, 0.35), 0.35)[1] <= m.CAP,
        "optional_drum_release_window_open": all(w["worst_unit"]["scatter_pct"] > 0 for w in tol["drum_release_window_if_used"].values()),
        "loop_link_fits_same_lanes": loop_link() >= 0.35,
        "lead_cannot_enter_sheath": 1.0 - e.LINE < m.LEAD_D,
        "links_stay_in_their_lanes": all(v["ok"] for v in links.values()),
        "pin_band_open_for_every_unit": min(pin[k]["band_worst_unit_pct"] for k in ("assist", "main")) > 5,
        "bottle_target_ok_at_desk_in_all_cases": all(r["ok"] for r in table if r["pose"] == "bottle" and r["forces_at"] == "desk"),
        "fist_ok_at_nominal_and_full_wrap": all(r["ok"] for r in table if r["pose"] == "fist" and r["case"] != "adverse"),
        "fourteen_tubes_1mm_apart": m.tubes()[1][0] >= 1.0,
    }
    out = {"status": "Calculated and checked in CAD. Nothing printed, loaded or powered.", "checks": checks, "poses": rows,
           "least_gap_between_parts_mm": least(moving),
           "least_gap_line_to_plastic_mm": least(lines), "overlaps": bad,
           "tolerance": tol, "free_fist": fist(), "break_links": links, "break_pins": pin, "single_faults_N": failures(), "ratios_compared": m.ratios(),
           "failing_travel_rows": [r for r in table if not r["ok"]], "tube_gap": m.tubes()[1]}
    (e.HERE / "report.json").write_text(json.dumps(rounded(out), indent=1, default=str) + "\n")
    return out


if __name__ == "__main__":
    r = rounded(main())
    for k in ("checks", "poses", "least_gap_between_parts_mm", "least_gap_line_to_plastic_mm", "overlaps", "tolerance", "free_fist", "break_links", "break_pins", "single_faults_N", "failing_travel_rows"):
        print(k)
        for a in (r[k].items() if isinstance(r[k], dict) else r[k]):
            print("  ", a)
