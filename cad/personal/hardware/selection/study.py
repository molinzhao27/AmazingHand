"""Offline servo sizing for the desk-mounted drive rack. Writes results.json, prints the tables.

Flexor travel and arms come from ../../digits/digit.py and ../../assembly/hardware.json.
Splay and opposition are not in the CAD yet, so they are swept. Everything in NOMINAL and RANGE is an
assumption unless DECISION.md gives a source. Quasi-static: no inertia, gravity or skin stiffness.
"""

import json
import sys
from math import cos, degrees, exp, pi, radians, sin
from pathlib import Path

HERE = Path(__file__).parent
PERSONAL = HERE.parents[1]
sys.path.insert(0, str(PERSONAL / "digits"))
import digit as dg  # noqa: E402

KGCM = 98.0665  # N mm
# rated / stall kg cm, no-load s per 60 deg, deg per count, one-turn command range (sources: DECISION.md)
SERVOS = {
    "SCS0009 @6V": dict(rated=0.75, stall=2.3, s60=0.100, step=300 / 1024, turn=300),
    "STS3032 @6V": dict(rated=1.5, stall=4.5, s60=0.090, step=360 / 4096, turn=360),
    "STS3215-C001 @6V": dict(rated=4.0, stall=16.5, s60=0.238, step=360 / 4096, turn=360),
    "STS3215-C001 @7.4V": dict(rated=5.0, stall=19.5, s60=0.192, step=360 / 4096, turn=360),
}
NOMINAL = dict(
    mu=0.12,  # line on sheath, kinetic
    bend=180.0,  # total sheath bend, deg (length alone adds no Coulomb friction)
    spring=1.5,  # return elastic stiffness / digit.py's stability minimum
    tip=1.0,  # N on the distal pad
    radius=6.0,  # effective spool radius, mm
    length=1250.0,  # line, mm
    ea=8000.0,  # line axial stiffness, N. Not measured
)
RANGE = dict(mu=(0.04, 0.21), bend=(90, 360), spring=(1.0, 3.0), tip=(0.0, 2.0),
             radius=(5.0, 8.0), length=(1000, 1500), ea=(3000, 15000))
PRELOAD = 2.0  # N at the finger, same value as hardware.json
BACKLASH = 0.5  # deg, the published upper bound for every Feetech model here
OFFSET = (1.0 - 0.5) / 2  # mm the line sits off the sheath axis: 1.0 bore, 0.5 line
ARM_MOVE = 90.0  # deg the total sheath bend may change when the Talon arm moves
RESERVE = 1.0  # mm of travel kept for zeroing and slack

DIGITS = json.loads((PERSONAL / "assembly/hardware.json").read_text())["digits"]


def friction(p):
    return exp(p["mu"] * radians(p["bend"]))


def tension(v, angles, p, tip):
    """Flexor tension at the finger that holds `angles` against the elastics and a pad force."""
    d = dg.Dims(v["lengths_mm"], v["width_inputs_mm"])
    y = z = a = 0.0
    piv = []
    for th, ln in zip(angles, v["lengths_mm"]):
        piv.append((y, z))
        a += radians(th)
        reach = ln if len(piv) < d.n else 0.6 * ln
        y, z = y + reach * cos(a), z - reach * sin(a)
    need = []
    for j, row in enumerate(v["tendon_model_at_2N"]):
        stretch, arm_e = dg.elastic_at(d, j, angles[j])
        stretch -= dg.elastic_at(d, j, v["rest_deg"][j])[0]
        elastic = max(0, row["elastic_n_at_rest"] + p["spring"] * row["k_min_n_per_mm"] * stretch)
        lever = max(0, (y - piv[j][0]) * cos(a) - (z - piv[j][1]) * sin(a))
        need.append((elastic * arm_e + tip * lever) / dg.flexor_at(d, j, angles[j])[1])
    return max(need)  # the worst joint; the stops really share some of it


def flexor(name, p):
    v = DIGITS[name]
    travel = sum(r["flexor_travel_full_mm"] for r in v["tendon_model_at_2N"])
    full = [r["flex_max_deg"] for r in v["tendon_model_at_2N"]]
    close = tension(v, full, p, 0) * friction(p)
    grip0, grip = (tension(v, v["curl_deg"], p, f) * friction(p) for f in (0, p["tip"]))
    stretch = close * p["length"] / p["ea"]
    line = travel + stretch + OFFSET * radians(ARM_MOVE) + RESERVE
    return dict(travel_mm=travel, line_mm=line, turn_deg=degrees(line / p["radius"]),
                close_n=close, grip_n=grip, close_kgcm=close * p["radius"] / KGCM,
                grip_kgcm=grip * p["radius"] / KGCM, grip_empty_n=grip0)


def tip_at_rated(name, servo, p):
    """Pad force the rated torque holds in the curled pose, N."""
    v, budget = DIGITS[name], SERVOS[servo]["rated"] * KGCM / p["radius"] / friction(p)
    lo, hi = 0.0, 50.0
    if tension(v, v["curl_deg"], p, 0) > budget:
        return 0.0
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if tension(v, v["curl_deg"], p, mid) <= budget else (lo, mid)
    return lo


def splay(travel, radius, servo, p, sweep=20.0, side=0.5, reach=96.0):
    """Single-pull splay with spring return: `sweep` deg total, `side` N at the tip, `reach` mm out."""
    s, arm = SERVOS[servo], travel / radians(sweep)
    pull = (2 * PRELOAD + side * reach / arm) * friction(p)  # spring assumed to double over the sweep
    deg = lambda mm: mm / travel * sweep
    hyst = 2 * PRELOAD * (friction(p) - 1 / friction(p)) * p["length"] / 2 / p["ea"]
    return dict(arm_mm=arm, turn_deg=degrees(travel / radius), pull_n=pull,
                rated_use=pull * radius / KGCM / s["rated"],
                count_deg=deg(radians(s["step"]) * radius), backlash_deg=deg(radians(BACKLASH) * radius),
                friction_deg=deg(hyst), arm_move_deg=deg(OFFSET * radians(ARM_MOVE)))


def rounded(x):
    if isinstance(x, dict):
        return {k: rounded(v) for k, v in x.items()}
    return round(x, 3) if isinstance(x, float) else x


def main():
    p = NOMINAL
    out = dict(nominal=p, range=RANGE, friction_factor=friction(p))
    out["flexors"] = {n: flexor(n, p) for n in DIGITS}
    print("flexor    travel  line  turn@6  close  1N-pad   [mm mm deg | kg cm at the spool]")
    for n, r in out["flexors"].items():
        print(f"{n:8s} {r['travel_mm']:6.1f} {r['line_mm']:6.1f} {r['turn_deg']:6.0f} "
              f"{r['close_kgcm']:6.2f} {r['grip_kgcm']:6.2f}")

    out["pad_force_at_rated_n"] = {s: {n: tip_at_rated(n, s, p) for n in DIGITS} for s in SERVOS}
    print("\npad force held at rated torque, N, and no-load time for the index stroke")
    for s, row in out["pad_force_at_rated_n"].items():
        t = out["flexors"]["index"]["turn_deg"] / 60 * SERVOS[s]["s60"]
        print(f"{s:19s}", *(f"{n} {f:4.2f}" for n, f in row.items()), f"  {t:.2f} s")

    # one input at a time, worst flexor of the five
    worst = lambda q, k: max(flexor(n, q)[k] for n in DIGITS)
    out["sensitivity"] = {}
    print("\nsensitivity, worst digit: free close / 1N-pad kg cm, turn deg")
    for k, ends in RANGE.items():
        rows = {str(e): {m: worst({**p, k: e}, m) for m in ("close_kgcm", "grip_kgcm", "turn_deg")} for e in ends}
        out["sensitivity"][k] = rows
        print(f"{k:7s}", "  |  ".join(f"{e:>6s}: {r['close_kgcm']:5.2f} {r['grip_kgcm']:5.2f} {r['turn_deg']:4.0f}"
                                     for e, r in rows.items()))
    bad = {**p, "mu": 0.21, "bend": 360, "spring": 3.0}
    out["bad_corner"] = {m: worst(bad, m) for m in ("close_kgcm", "grip_kgcm", "turn_deg")}
    print("bad corner (mu .21, 360 deg, 3x spring):", rounded(out["bad_corner"]))

    out["splay"] = {}
    print("\nsplay, 20 deg total, 0.5 N at the tip: rated use | deg of finger per count, backlash, friction, arm move")
    for mm in (1, 2, 3, 5):
        for rad in (3.0, 6.0):
            for s in ("SCS0009 @6V", "STS3032 @6V", "STS3215-C001 @6V"):
                r = out["splay"][f"{mm} mm, r{rad:g}, {s}"] = splay(mm, rad, s, p)
                print(f"{mm} mm r{rad:g} {s:17s} {r['rated_use']:5.0%} | {r['count_deg']:.2f} {r['backlash_deg']:.2f} "
                      f"{r['friction_deg']:.2f} {r['arm_move_deg']:.2f}   spool {r['turn_deg']:.0f} deg")

    # checks: units and the hand calculation behind the headline numbers
    assert abs(6 * radians(240) - 25.13) < 0.01
    assert abs(SERVOS["SCS0009 @6V"]["rated"] * KGCM / 6 - 12.26) < 0.01
    assert abs(exp(0.12 * pi) - out["friction_factor"]) < 1e-9
    for n, v in DIGITS.items():  # at rest digit.py's own balance must come back: 2 N
        assert abs(tension(v, v["rest_deg"], p, 0) - PRELOAD) < 0.02, n
    (HERE / "results.json").write_text(json.dumps(rounded(out), indent=1) + "\n")


if __name__ == "__main__":
    main()
