"""Stroke and force budget for the ten desk-driven lines. Quasi-static, offline, no servo access.

Geometry is read from the committed hand, rack and bench JSON. Everything in CASES and LOADS is an
assumption until readings.csv replaces it. Forces are line tension in N, never servo duty or PWM.

  python budget.py                      table, writes budget.json
  python budget.py --check              verify inputs and that budget.json is current, writes nothing
  python budget.py --case high --set mu=0.15 --set release_mm=3     what-if, writes nothing
  python budget.py --readings readings.csv                          use bench readings, writes nothing
"""

import argparse
import csv
import json
import sys
from math import atan, degrees, exp, hypot, log, pi, radians, sin
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
HARDWARE = HERE.parent
sys.path.insert(0, str(HARDWARE.parent / "digits"))
import digit  # noqa: E402

KGCM = 98.0665  # N mm
COUNTS = 4096  # STS3215 counts per turn of the output shaft
WINDOW = 1300  # counts either side of centre, desk/README.md
MAX_TURN = 280.0  # deg: 340 deg single wrap less 60 deg of dead wrap, desk/check_rack.py
BACKLASH = 0.5  # deg, published upper bound
WORK_N = 15.0  # starting line limit used by desk/README.md and dynamics/model.py
SHEATH_END_N = 20.0  # bare PTFE end reaches about 10 MPa, desk/README.md
MARGIN = 1.25  # D: normal peak to release trip, and trip scatter to the sheath limit
HAND_AXIS_Z = 131.0  # mm above the desk, bench/README.md
HAND_REAR_Y = 20.0  # mm of adapter behind the wrist face, bench/README.md

# Tension at the finger, frictionless, N. Supplied estimates, not measurements.
LOADS = {
    "index_flex": (2.0, 4.8), "middle_flex": (2.0, 4.8), "ring_flex": (2.0, 4.6),
    "little_flex": (2.0, 4.0), "thumb_flex": (1.2, 2.65),  # (rest, fist)
}
# mu and ea: ranges from selection/study.py. run: straight gap from the adapter to the rack ports.
# finger_share: part of the wrap inside the finger that the tension has to overcome.
CASES = {
    "low": dict(mu=0.04, run_mm=600.0, extra_turn_deg=0.0, extra_sheath_mm=0.0, ea_n=15000.0,
                finger_share=0.0, moved_turn_deg=0.0, side_n=3.0),
    "nominal": dict(mu=0.12, run_mm=400.0, extra_turn_deg=0.0, extra_sheath_mm=0.0, ea_n=8000.0,
                    finger_share=0.5, moved_turn_deg=0.0, side_n=4.5),
    "high": dict(mu=0.21, run_mm=300.0, extra_turn_deg=90.0, extra_sheath_mm=600.0, ea_n=3000.0,
                 finger_share=1.0, moved_turn_deg=90.0, side_n=6.0),
}
# Same in every case. release_mm and seat_mm_per_n are open: 0 means "not included", not "none".
COMMON = dict(reserve_mm=1.0, release_mm=0.0, seat_mm_per_n=0.0, deadband_counts=1.0)


def load(path):
    return json.loads((HARDWARE / path).read_text())


def capstan(a):
    """Mean over peak-to-end tension along a sheath, (e^a - 1) / a."""
    return (exp(a) - 1) / a if abs(a) > 1e-9 else 1.0


class Hand:
    def __init__(self):
        self.poses = load("assembly/postures.json")
        self.hand = load("assembly/hand_10.json")
        self.rack = load("desk/rack.json")
        self.sides = load("interfaces.json")
        self.servos = load("electrical/design.json")["servos"]
        self.study = load("selection/results.json")
        self.digits = json.loads((HARDWARE.parent / "assembly/hardware.json").read_text())["digits"]
        self.channels = list(self.rack["ports"])

    def pull(self, c):
        return {p: v["pull_from_rest_mm"][c] for p, v in self.poses.items()}

    def in_hand_wrap(self, c, pose):
        """Finger lines turn by about the sum of the joint angles, side lines by the splay angle."""
        name, kind = c.split("_")
        a = self.poses[pose]["angles_deg"][name]
        return sum(a[1:]) if kind == "flex" else a[0]

    def desk(self, c, p):
        """Two equal arcs joining parallel ends. Palm-down hand, centred in front of the rack."""
        x, z = self.hand["wrist_ports_xz_mm"][c]
        port = self.rack["ports"][c]["xyz"]
        d, run = hypot(x - port[0], HAND_AXIS_Z + z - port[2]), p["run_mm"]
        arc = 2 * atan(d / run)
        radius = run / (2 * sin(arc))
        return dict(offset_mm=d, turn_deg=2 * degrees(arc), radius_mm=radius, length_mm=2 * radius * arc)

    def arms(self, c):
        """Smallest and largest line leverage over the eight poses, mm."""
        name, kind = c.split("_")
        if kind == "side":
            t = np.array(self.sides[name]["pull_mm"])
            g = np.gradient(t[:, 1], np.radians(t[:, 0]))
            return {"splay": (float(g.min()), float(g.max()))}
        v = self.digits[name]
        d, out = digit.Dims(v["lengths_mm"], v["width_inputs_mm"]), {}
        for j, joint in enumerate(("mcp", "ip") if name == "thumb" else ("mcp", "pip", "dip")):
            q = [p["angles_deg"][name][j + 1] for p in self.poses.values()]
            a = [digit.flexor_at(d, j, x)[1] for x in np.linspace(min(q), max(q), 60)]
            out[joint] = (min(a), max(a))
        return out


def channel(h, c, p, seen=None):
    seen = seen or {}
    name, kind = c.split("_")
    flex, r, pull = kind == "flex", h.rack["ports"][c]["radius"], h.pull(c)
    desk = h.desk(c, p)
    palm = h.hand["approach"]["guides"][c]["turn_deg"][0]
    far = max(pull, key=pull.get)
    peak_pose = "fist" if flex else far
    rest_n, peak_n = LOADS[c] if flex else (0.0, p["side_n"])

    a_out = seen.get("a", p["mu"] * radians(desk["turn_deg"] + p["extra_turn_deg"] + palm))
    a_in = lambda pose: p["mu"] * p["finger_share"] * radians(h.in_hand_wrap(c, pose))
    bare = h.rack["ports"][c]["xyz"][1] + HAND_REAR_Y
    sheath = desk["length_mm"] + p["extra_sheath_mm"]

    def line(tension, pose):
        """Drum tension, stretch, and drum travel lost when the pull reverses."""
        port = tension * exp(a_in(pose))
        drum = port * exp(a_out)
        free = h.poses[pose]["free_path_mm"][c]
        if "mm_per_n" in seen:
            stretch = seen["mm_per_n"] * drum
        else:
            stretch = (port * capstan(a_out) * sheath + drum * bare
                       + tension * capstan(a_in(pose)) * free) / p["ea_n"]
        stretch += drum * p["seat_mm_per_n"]
        lost = (port * (capstan(a_out) - capstan(-a_out)) * sheath
                + tension * (capstan(a_in(pose)) - capstan(-a_in(pose))) * free) / p["ea_n"]
        return drum, stretch, seen.get("lost_per_n", lost / tension if tension else 0) * tension

    drum_n, stretch, lost = line(peak_n, peak_pose)
    rest_drum, rest_stretch, _ = line(rest_n, "rest")
    shift = 0.25 * radians(p["moved_turn_deg"])  # line sits 0.25 mm off the sheath axis
    low, high = min(pull.values()), max(pull.values())
    # A paid-out line may be slack, so all stretch is taken up from zero tension.
    need = high - low + stretch + shift + p["reserve_mm"]
    window = 2 * WINDOW * 2 * pi * r / COUNTS
    turn_limit = radians(MAX_TURN) * r
    limit = min(window, turn_limit)
    take = high + stretch - rest_stretch + shift  # from rest to the closed end
    centred = window / 2 - take - p["reserve_mm"] / 2
    count = 2 * pi * r / COUNTS
    arms = h.arms(c)
    weakest = min(a for a, _ in arms.values())
    to_deg = lambda mm: degrees(mm / weakest)
    torque = drum_n * r

    out = dict(
        drum_radius_mm=r, pull_min_mm=low, pull_max_mm=high, geometric_mm=high - low, furthest_pose=far,
        desk_turn_deg=desk["turn_deg"] + p["extra_turn_deg"], desk_radius_mm=desk["radius_mm"],
        palm_turn_deg=palm, in_hand_turn_deg=h.in_hand_wrap(c, peak_pose), sheath_mm=sheath,
        friction_factor=drum_n / peak_n, finger_n=peak_n, drum_n=drum_n, rest_drum_n=rest_drum,
        stretch_mm=stretch, series_n_per_mm=drum_n / stretch, sheath_shift_mm=shift, lost_on_reversal_mm=lost,
        need_mm=need, need_turn_deg=degrees(need / r), window_mm=window, left_before_release_mm=limit - need,
        left_mm=limit - need - p["release_mm"], left_closing_if_rest_centred_mm=centred,
        rest_from_centre_mm=-(take + low) / 2 if flex else -(take + 0.0) / 2,
        count_mm=count, deadband_mm=count * p["deadband_counts"], gear_play_mm=radians(BACKLASH) * r,
        leverage_mm={j: list(a) for j, a in arms.items()},
        leverage_ratio=max(b / a for a, b in arms.values()),
        worst_joint_deg_per=dict(count=to_deg(count), gear_play=to_deg(radians(BACKLASH) * r),
                                 lost_on_reversal=to_deg(lost), stretch_per_n=to_deg(stretch / peak_n)),
        torque_nmm=torque, max_friction_factor=WORK_N / MARGIN / peak_n,
        release_window_n=[drum_n * MARGIN, SHEATH_END_N / MARGIN],
    )
    if flex:
        out["hard_stop_mm"] = h.study["flexors"][name]["travel_mm"]
        out["pad_1n_drum_n"] = (h.study["flexors"][name]["grip_n"] / h.study["friction_factor"]
                                * exp(a_out + a_in("curl")))
    else:
        out["lost_share_of_stroke"] = lost / (high - low)
        out["stretch_share_of_stroke"] = stretch / (high - low)
    return out


def servos(h, rows):
    """Same drums, 6 V sheet values. Adds STS3032 from the selection study."""
    data = {n: (s["rated_kgcm"], s["stall_kgcm"], 300 / 1024 if n == "SCS0009" else 360 / 4096)
            for n, s in h.servos.items()}
    data["STS3032-C001"] = (1.5, 4.5, 360 / 4096)
    out, radius = {}, {k: h.rack["ports"][f"index_{k}"]["radius"] for k in ("flex", "side")}
    pads = {c: r["pad_1n_drum_n"] * r["drum_radius_mm"] for c, r in rows.items() if "pad_1n_drum_n" in r}
    for n, (rated, stall, step) in data.items():
        out[n] = dict(
            step_mm={k: radians(step) * r for k, r in radius.items()},
            rated_pull_n={k: rated * KGCM / r for k, r in radius.items()},
            stall_pull_n={k: stall * KGCM / r for k, r in radius.items()},
            worst_pose_share_of_rated=max(r["torque_nmm"] for r in rows.values()) / (rated * KGCM),
            worst_1n_pad_share_of_rated=max(pads.values()) / (rated * KGCM))
    return out


def readings(path, channels):
    """Friction: a = ln(pull/payout)/2, so the scale offset of the hung load drops out."""
    found = {}
    for i, row in enumerate(csv.DictReader(path.open()), 2):
        kind, c = row["test"].strip(), row["channel"].strip()
        if kind not in ("friction", "stretch", "lost") or c not in channels:
            raise SystemExit(f"{path.name} line {i}: unknown test or channel")
        cells = {"friction": ("load_n", "pull_n", "payout_n")}.get(kind, ("load_n", "drum_mm"))
        try:
            values = [float(row[k]) for k in cells]
        except (TypeError, ValueError):
            raise SystemExit(f"{path.name} line {i}: {kind} needs {', '.join(cells)}") from None
        if min(values) < 0 or (kind != "stretch" and values[0] <= 0):
            raise SystemExit(f"{path.name} line {i}: values must be positive")
        if kind == "friction" and not values[1] >= values[2] > 0:
            raise SystemExit(f"{path.name} line {i}: pull_n must be at least payout_n")
        found.setdefault(c, {}).setdefault(kind, []).append(values)
    out = {}
    for c, tests in found.items():
        out[c] = {}
        if "friction" in tests:
            t = np.array(tests["friction"])
            out[c]["a"] = float(np.mean(np.log(t[:, 1] / t[:, 2]) / 2))
            bias = float(np.max(np.abs(np.sqrt(t[:, 1] * t[:, 2]) / t[:, 0] - 1)))
            if bias > 0.1:
                raise SystemExit(f"{c}: scale and hung load disagree by {bias:.0%}. Repeat before using")
        if "stretch" in tests:
            t = np.array(tests["stretch"])
            if len(set(t[:, 0])) < 3:
                raise SystemExit(f"{c}: stretch needs three different loads")
            out[c]["mm_per_n"] = float(np.polyfit(t[:, 0], t[:, 1], 1)[0])
            if out[c]["mm_per_n"] <= 0:
                raise SystemExit(f"{c}: stretch must grow with load")
        if "lost" in tests:
            t = np.array(tests["lost"])
            out[c]["lost_per_n"] = float(np.mean(t[:, 1] / t[:, 0]))
    return out


def rounded(x):
    if isinstance(x, dict):
        return {k: rounded(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [rounded(v) for v in x]
    return round(x, 4) if isinstance(x, float) else x


def build(h):
    cases = {n: {c: channel(h, c, {**COMMON, **p}) for c in h.channels} for n, p in CASES.items()}
    return rounded(dict(
        status="calculated from CAD and assumptions, nothing measured",
        loads_n={c: dict(zip(("rest", "fist"), v)) for c, v in LOADS.items()}, cases=CASES, common=COMMON,
        limits=dict(work_n=WORK_N, sheath_end_n=SHEATH_END_N, margin=MARGIN, window_counts=WINDOW),
        channels=cases, servos_nominal=servos(h, cases["nominal"]), servos_high=servos(h, cases["high"])))


def verify(h, data):
    assert len(h.channels) == 10 and len(h.poses) == 8
    for pose, v in h.poses.items():
        for c in h.channels:
            name, kind = c.split("_")
            assert abs(v["pull_from_rest_mm"][c] - (h.poses["rest"]["free_path_mm"][c] - v["free_path_mm"][c])) < 2e-3, (pose, c)
            t, q = np.array(h.sides[name]["pull_mm"]), v["angles_deg"][name]
            want = float(np.interp(q[0], t[:, 0], t[:, 1 if kind == "side" else 2]))
            if kind == "flex":  # independent path: joint geometry plus splay coupling
                d = digit.Dims(h.digits[name]["lengths_mm"], h.digits[name]["width_inputs_mm"])
                rest = h.poses["rest"]["angles_deg"][name]
                want += sum(digit.flexor_at(d, j, a)[0] - digit.flexor_at(d, j, b)[0] for j, (a, b) in enumerate(zip(rest[1:], q[1:])))
            assert abs(want - v["pull_from_rest_mm"][c]) < 0.03, (pose, c, want)
    # hand calculations
    p = {**COMMON, **CASES["nominal"], "mu": 0.0, "side_n": 4.0}
    r = channel(h, "ring_side", p)
    assert abs(r["drum_n"] - 4) < 1e-9 and abs(r["lost_on_reversal_mm"]) < 1e-9
    length = r["sheath_mm"] + 58.5 + h.poses["spread"]["free_path_mm"]["ring_side"]
    assert abs(r["stretch_mm"] - 4 * length / 8000) < 1e-9
    assert abs(radians(r["need_turn_deg"]) * 3.25 - r["need_mm"]) < 1e-9
    a = channel(h, "ring_side", p, dict(a=log(2)))
    assert abs(a["drum_n"] - 8) < 1e-9  # pull/payout ratio of 4 doubles the tension
    for c, row in data["channels"]["low"].items():
        n, w = data["channels"]["nominal"][c], data["channels"]["high"][c]
        assert row["need_mm"] < n["need_mm"] < w["need_mm"] and row["drum_n"] < n["drum_n"] < w["drum_n"]
        assert w["desk_radius_mm"] >= 40  # bench/README.md


def show(rows):
    print("channel       geom stretch  need  left | finger  drum  xfric  %rated | closing travel left  lost on   deg per")
    print("                mm      mm    mm    mm |      N     N            | if rest is centred  reversal    count")
    for c, r in rows.items():
        print(f"{c:12s} {r['geometric_mm']:5.2f} {r['stretch_mm']:7.2f} {r['need_mm']:5.1f} {r['left_mm']:5.1f} |"
              f" {r['finger_n']:6.2f} {r['drum_n']:5.1f} {r['friction_factor']:6.2f} {r['torque_nmm'] / 4 / KGCM:6.0%}  |"
              f" {r['left_closing_if_rest_centred_mm']:12.1f} mm {r['lost_on_reversal_mm']:9.3f} mm {r['worst_joint_deg_per']['count']:8.3f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--case", choices=CASES)
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE")
    ap.add_argument("--readings", type=Path)
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    h = Hand()
    data = build(h)
    verify(h, data)
    if a.check:
        assert json.loads((HERE / "budget.json").read_text()) == data, "budget.json is stale: run python budget.py"
        print("inputs, hand calculations and budget.json agree")
        return
    if a.case or a.set or a.readings:
        p = {**COMMON, **CASES[a.case or "nominal"]}
        for item in a.set:
            k, _, v = item.partition("=")
            if k not in p:
                ap.error(f"unknown name {k}. Use one of {', '.join(p)}")
            p[k] = float(v)
            if not np.isfinite(p[k]) or p[k] < 0 or (k in ("ea_n", "run_mm") and p[k] == 0):
                ap.error(f"{k} must be positive")
        seen = readings(a.readings, h.channels) if a.readings else {}
        show({c: channel(h, c, p, seen.get(c)) for c in h.channels})
        print("measured channels:", ", ".join(seen) or "none, all values are assumed")
        return
    (HERE / "budget.json").write_text(json.dumps(data, indent=1) + "\n")
    for n in CASES:
        print("\n" + n)
        show(data["channels"][n])


if __name__ == "__main__":
    main()
