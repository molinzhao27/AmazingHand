"""Does a spring fit the short-lane spread cartridge? Calculation only, nothing measured here.

    python screen.py                 # catalog candidates, and what an unrated 0.7 x 9 mm pack must show. Writes report.json
    python screen.py --hold 715 --at5 1010 --ring 4 --od 9 --wire 0.7 --coils 8.5

Second form, for a spring in the printed cartridge with weights hung from the drum line (../short_lanes, build step 3):
--hold   grams at which the puller just starts to move
--at5    grams at which it reaches the 5 mm notch
--ring   ring stack fitted, mm.   --od --wire --coils   caliper sizes and total coil count

Geometry comes from ../short_lanes/spread.py and travel from ../short_lanes/travel.py. No existing part changes.
"""

import argparse
import ast
import json
import re
import sys
from math import pi
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "short_lanes"))
import travel as tr  # noqa: E402


def constants():
    """Plain numbers from spread.py without starting CadQuery."""
    want, ns = ("SPRING", "PRELOAD", "PRELOAD_OK", "RING_NOMINAL", "TAKE_UP", "BORE", "SET"), {"__builtins__": {}, "dict": dict, "round": round}
    for n in ast.parse((HERE.parent / "short_lanes/spread.py").read_text()).body:
        names = {t.id for t in ast.walk(n) if isinstance(t, ast.Name) and isinstance(t.ctx, ast.Store)} if isinstance(n, ast.Assign) else set()
        if names & set(want):
            exec(compile(ast.Module([n], []), "spread.py", "exec"), ns)
    return {k: ns[k] for k in want}


C = constants()
ROOM = C["SET"] + C["RING_NOMINAL"]        # spring room at rest with no ring, mm
TAKE_UP, PRELOAD, OK = C["TAKE_UP"], C["PRELOAD"], C["PRELOAD_OK"]
TUBE_OD, CEILING, NORMAL = 6.6, 12.0, 1.5  # puller tube, line limit N, normal take-up mm
G = {"spring steel": 79300.0, "stainless": 69000.0}  # textbook shear modulus, MPa
GRAM = 9.80665e-3


def coil_rate(wire, od, total_coils, material):
    """Textbook rate, N/mm. Closed ends: two coils do no work."""
    return G[material] * wire**4 / (8 * (od - wire) ** 3 * (total_coils - 2))


def stress(force, wire, od):
    c = (od - wire) / wire
    return (4 * c - 1) / (4 * c - 4) * 8 * force * (od - wire) / (pi * wire**3) + 0.615 / c * 8 * force * (od - wire) / (pi * wire**3)


def spreads(rate, preload=PRELOAD):
    old = tr.RATE, tr.PRELOAD
    tr.RATE, tr.PRELOAD = rate, preload
    try:
        return [q for q in tr.rows() if not q["line"].startswith("thumb")]
    finally:
        tr.RATE, tr.PRELOAD = old


def screen(free, rate, wire, od, solid, min_len=None, max_load=None, tol=0.0, preload=PRELOAD):
    """tol is the rate tolerance: 0.10 for a catalog value, 0 for a spring you measured."""
    ring = ROOM - (free - preload / rate)  # printed ring stack that sets the preload
    rows, soft = spreads(rate, preload), spreads(rate * (1 - tol), preload)
    bad = min(rows, key=lambda q: q["spare_150_mm"])
    good = min((q for q in rows if q["case"] != "adverse"), key=lambda q: q["spare_120_mm"])
    rest, stop = ROOM - ring, ROOM - ring - TAKE_UP
    need = {"working": preload + NORMAL * rate, "stop": preload + TAKE_UP * rate, "stiff_stop": OK[1] + TAKE_UP * rate * (1 + tol)}
    checks = {
        "fits the trough and slides over the tube": od + 0.2 <= 2 * C["BORE"] and od - 2 * wire >= TUBE_OD + 0.4,
        "preload reachable with printed rings": 0 <= ring <= 10,
        "2 mm or more from solid at the hard stop": stop - solid >= 2,
        "stiffest spring under 12 N at the hard stop": need["stiff_stop"] < CEILING,
        "2 mm take-up left in the worst case": TAKE_UP - bad["take_up_mm"] >= 2,
        "1 mm travel left, 120 degree servo, normal": good["spare_120_mm"] >= 1,
        "1 mm travel left, 150 degree servo, worst": bad["spare_150_mm"] >= 1,
    }
    if min_len is not None:
        checks["maker's shortest length kept in normal use"] = rest - NORMAL >= min_len
        checks["maker's shortest length kept at the hard stop"] = stop >= min_len
        checks["maker's load kept at the hard stop"] = need["stop"] <= max_load
    return dict(rate=round(rate, 3), ring_mm=round(ring, 2), length_rest_mm=round(rest, 2), length_stop_mm=round(stop, 2), solid_mm=round(solid, 2),
                force_normal_N=round(need["working"], 2), force_stop_N=round(need["stop"], 2), force_stop_stiffest_N=round(need["stiff_stop"], 2),
                stress_stop_MPa=round(stress(need["stop"], wire, od)), worst_lane=f"{bad['line']}, {bad['case']}", worst_pull_N=bad["pull_N"],
                worst_take_up_mm=bad["take_up_mm"], worst_spare_150_mm=bad["spare_150_mm"],
                worst_spare_150_softest_mm=min(q["spare_150_mm"] for q in soft), normal_spare_120_mm=good["spare_120_mm"],
                failed=[k for k, v in checks.items() if not v])


CATALOG = {  # free, rate, wire, od, solid, maker's shortest length, maker's load. Lee gives only the load when solid
    "Lee LC 026E 12 M (now)": (38.10, 0.473, 0.66, 9.14, 6.07, None, None),
    "Century 71041CS": (38.10, 0.49, 0.66, 9.14, 5.59, 38.1 - 25.4, 12.45),
    "SPEC C0360-026-1500-M": (38.10, 0.49, 0.66, 9.14, 6.15, 14.33, 11.65),
    "SPEC C0360-026-1500-S": (38.10, 0.41, 0.66, 9.14, 6.15, 20.54, 7.17),
    "Lee LC 026E 12 S": (38.10, 0.385, 0.66, 9.14, 6.07, None, None),
}


def window(free, material, wire=0.7, od=9.0):
    """Total coils that pass for a pack with no published rate."""
    ok = [n / 4 for n in range(20, 64) if not screen(free, coil_rate(wire, od, n / 4, material), wire, od, n / 4 * wire)["failed"]]
    return dict(coils=[ok[0], ok[-1]], rate=[round(coil_rate(wire, od, n, material), 3) for n in (ok[-1], ok[0])]) if ok else None


def rate_window(free=35.0, wire=0.7, od=9.0, coils=8.5):
    ok = [k / 1000 for k in range(300, 900) if not screen(free, k / 1000, wire, od, coils * wire)["failed"]]
    return dict(rate_N_per_mm=[ok[0], ok[-1]], extra_grams_from_hold_to_5_mm=[round(5 * k / GRAM) for k in (ok[0], ok[-1])],
                ring_mm=[screen(free, k, wire, od, coils * wire)["ring_mm"] for k in (ok[0], ok[-1])],
                grams_at_7_mm=[round((PRELOAD + 7 * k) / GRAM) for k in (ok[0], ok[-1])],
                stress_at_7_mm_MPa=[screen(free, k, wire, od, coils * wire)["stress_stop_MPa"] for k in (ok[0], ok[-1])])


def measured(hold, at5, ring, od, wire, coils):
    f0, rate = hold * GRAM, (at5 - hold) * GRAM / 5
    r = screen(ROOM - ring + f0 / rate, rate, wire, od, coils * wire, preload=f0)
    if not OK[0] <= f0 <= OK[1]:
        r["failed"].append(f"held at {f0:.2f} N, wanted {OK[0]} to {OK[1]}. For {PRELOAD} N change the rings by {(PRELOAD - f0) / rate:+.1f} mm")
    return r


def main():
    p = argparse.ArgumentParser(description="Screen a spring for the spread cartridge")
    for a in ("hold", "at5", "ring", "od", "wire", "coils"):
        p.add_argument(f"--{a}", type=float)
    a = vars(p.parse_args())
    if any(v is not None for v in a.values()):
        if any(v is None or v < 0 for v in a.values()) or not (0 < a["hold"] < a["at5"] and 0 < 2 * a["wire"] < a["od"] and a["coils"] > 2):
            p.error("give all six numbers, with --at5 above --hold")
        r = measured(**a)
        print(json.dumps(r, indent=1))
        print("FAIL: " + "; ".join(r["failed"]) if r["failed"] else "PASS on these numbers. The overnight set check still decides")
        return 1 if r["failed"] else 0
    rep = dict(status="Calculation from published numbers. No spring was bought, measured or fitted.", spring_room_mm=ROOM,
               catalog={k: screen(*v, tol=0.10) for k, v in CATALOG.items()},
               unrated_0p7x9_total_coils={m: {f"{f} mm long": window(f, m) for f in (30, 35, 40)} for m in G},
               unrated_0p7x9x35_must_measure=rate_window())
    text = json.dumps(rep, indent=1)
    (HERE / "report.json").write_text(re.sub(r"\[\s+([^\[\]{}]*?)\s+\]", lambda m: "[" + re.sub(r"\s+", " ", m[1]) + "]", text) + "\n")
    for k, v in rep["catalog"].items():
        print(f"{k:24} rate {v['rate']:.3f} ring {v['ring_mm']:4.2f} normal {v['force_normal_N']:5.2f} stop {v['force_stop_N']:5.2f} N  worst spare {v['worst_spare_150_mm']:5.2f} mm  {v['failed'] or 'pass'}")
    print(json.dumps({k: rep[k] for k in list(rep)[-2:]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
