"""Statics, travel and slack of the two-tendon equalizer. No controller commands. Units mm, N, degrees.

Two stepped pulleys turn freely on one sliding carriage. x is carriage travel away from the hand.
  input pulley : drum line on a small groove, fixed ground line on a large one -> pull ratio 1 + r_in/r_ground
  output pulley: assist tendon on a small groove, main tendon on a large one   -> split r_main : r_assist
"""

import csv
import json
import sys
from functools import cache
from itertools import product
from math import atan, degrees, exp, hypot, pi, radians
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
HW = HERE.parents[1]
sys.path.insert(0, str(HW.parent))
from shopping.budget import motion  # noqa: E402

# ---- pitch radii, to the centre of a 0.5 mm line
R_MAIN = R_GROUND = 11.4
R_ASSIST, R_IN = 7.6, 5.7
SPLIT = R_MAIN / (R_MAIN + R_ASSIST)              # assist share, 0.6
RATIO = 1 + R_IN / R_GROUND                       # 1.5: carriage pull / drum pull, and drum travel / carriage travel
AXLE_R = 1.5
MU = {"nominal": 0.20, "high": 0.35}              # PETG on a steel dowel, assumed
DRAG = 0.2                                        # carriage weight, rubbing and rubber strand, assumed

# ---- carriage travel. x = 0 is the finger straight with every line just taut
X_HOME, X_WORK, X_END = -1.5, 21.5, 22.5          # front stop, end of working range, rear stop
TRAVEL = X_END - X_HOME
ANCHOR_WRAP = 45.0                                # wrap always left before a line pulls on its knot

# ---- limits carried over from ../../START.md, ../../release and the budget study
CAP, TRIP_FACTOR = 12.0, 1.25
TARGET = {"assist": 7.0, "main": 4.7}
FINGERS = ("index", "middle", "ring", "little")
MIRRORED = ("index",)                             # main tendon on the thumb side, assist inboard
ARM = dict(zip(FINGERS, (5.9, 6.7, 6.3, 5.6)))    # MCP assist moment arm, from the hand-side routing
ASSIST_WRIST = dict(zip(FINGERS, ((-6.1, -3.75), (-2.7, -3.75), (2.7, -3.75), (6.1, -3.75))))
ASSIST_EXTRA = 11.2                               # assist sheath stops at y = +8.7, the main ones at -2.5
MAIN_Z = 3.3                                      # main line above the assist and drum lines
BRIEF = {"bottle": {"main": (6, 11), "assist": (2.6, 4.2)}, "fist": {"main": (21, 27), "assist": (9, 10)}}


# ---- break pin in each tendon link: 0.7 mm pencil lead across a clevis, pulled by a tongue
LEAD_D, CLEVIS = 0.70, 4.4
LEAD_MPA = {"ISO 9177-3 minimum, HB": 160.0, "middle guess": 220.0, "strong lead": 320.0}
PIN_TARGET = {"assist": 10.4, "main": 8.5}        # middle of the ten test breaks


def pin_break(tongue, mpa, d=LEAD_D):
    """Breaking pull with the load at the tongue edges and the support at the clevis edges."""
    return 4 * pi * d**3 / 32 * mpa / (CLEVIS - tongue)


def tongue_for(newton, mpa, d=LEAD_D):
    return CLEVIS - 4 * pi * d**3 / 32 * mpa / newton


def pin_floor(mu=MU["nominal"], dr=(0.0, 0.0), side=1):
    """1.25 x the pull in each tendon once BOTH have reached target, with groove radius errors dr and friction one way."""
    rm, ra = R_MAIN + dr[0], R_ASSIST + dr[1]
    share = rm / (rm + ra) + side * mu * AXLE_R / (rm + ra)
    f = max(TARGET["assist"] / share, TARGET["main"] / (1 - share))
    return {"assist": TRIP_FACTOR * f * share, "main": TRIP_FACTOR * f * (1 - share)}


# ------------------------------------------------------------------ statics
def pull(assist, main, mu=MU["nominal"], drag=DRAG, closing=True):
    """Drum pull that balances the two tendon tensions while the carriage closes or pays out."""
    s = 1 if closing else -1
    f = assist + main + s * drag
    return f * (R_GROUND + s * mu * AXLE_R) / (R_IN + R_GROUND)


def bar(t, mu=0.0, resisting=True):
    """Largest carriage force for a drum pull t. resisting: the finger is forced open, friction adds."""
    return t * (R_IN + R_GROUND) / (R_GROUND - (mu * AXLE_R if resisting else -mu * AXLE_R))


def shares(f, mu=0.0):
    """Lowest and highest assist share for carriage force f. The rest goes to the main tendon."""
    d = mu * AXLE_R / (R_MAIN + R_ASSIST)
    return f * (SPLIT - d), f * (SPLIT + d)


# --------------------------------------------------------------- kinematics
def solve(assist, main):
    """Carriage travel, output pulley turn (+ winds the assist), input pulley turn (+ winds the ground), drum travel."""
    x = SPLIT * assist + (1 - SPLIT) * main
    return dict(x=x, out=degrees((x - main) / R_MAIN), inp=degrees(x / R_GROUND), drum=RATIO * x)


HOME_WRAP = {                                     # degrees on each groove at x = 0
    "assist": ANCHOR_WRAP + degrees(X_END / R_ASSIST),    # main broken: the assist unwinds by the whole travel
    "main": ANCHOR_WRAP + degrees(X_END / R_MAIN),
    "ground": 75.0,                               # 45 is enough, 75 keeps its knot clear of the other pocket
    "input": ANCHOR_WRAP + degrees(X_END / R_GROUND),
}


def wraps(s):
    return {"assist": HOME_WRAP["assist"] + s["out"], "main": HOME_WRAP["main"] - s["out"],
            "ground": HOME_WRAP["ground"] + s["inp"], "input": HOME_WRAP["input"] - s["inp"]}


# ------------------------------------------------------------ sheath routing
@cache
def tubes():
    """Cubic 300 mm fan as in shopping/budget/motion.py, now with fourteen tubes. Returns paths and the least gap."""
    t = np.linspace(0, 1, 1201)
    s = t * t * (3 - 2 * t)
    wrist, out, pts = motion.ports(), {}, {}
    ends = {}
    for i, ch in enumerate(motion.ORDER):
        x = (i - 4.5) * motion.PITCH
        name = ch.removesuffix("_flex")
        if ch.endswith("_flex") and name in FINGERS:
            m = -1 if name in MIRRORED else 1
            ends[name, "main"] = (x + m * (R_IN + R_MAIN), MAIN_Z, *wrist[ch], 0)
            ends[name, "assist"] = (x + m * (R_IN - R_ASSIST), 0, *ASSIST_WRIST[name], ASSIST_EXTRA)
        else:
            ends[ch, ""] = (x, 0, *wrist[ch], 0)
    for k, (x, z, wx, wz, extra) in ends.items():
        p = np.c_[x + s * (wx - x), t * motion.BEND, z + s * (wz - z)]
        r = hypot(wx - x, wz - z)
        out[k] = dict(length=float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) + motion.ENDS + motion.EMBED + extra,
                      wrap=degrees(2 * atan(1.5 * r / motion.BEND)), bend_radius=motion.BEND**2 / (6 * r),
                      exit=(x, z), wrist=(wx, wz))
        pts[k] = p
    trees = {k: cKDTree(p) for k, p in pts.items()}
    keys = list(pts)
    gap = min((float(min(trees[a].query(pts[b])[0])) - motion.OD - 0.25 * 1.4, a, b)
              for i, a in enumerate(keys) for b in keys[i + 1:])
    return out, gap


def strokes(finger, pose):
    """Hand-side tendon strokes. Fist: main from the fitted hand, assist 10 mm, the top of the brief (arm times
    knuckle angle gives less). Bottle: top of the brief."""
    b = motion.data("layout/budget.json")["channels"]["nominal"][finger + "_flex"]
    top = BRIEF[pose]
    if pose == "fist":
        poses = motion.data("assembly/postures.json")
        mcp = max(a for p in poses.values() for a in [_mcp(p, finger)] if a is not None)
        return dict(main=max(b["geometric_mm"], 21), assist=top["assist"][1], mcp_deg=mcp, assist_arm_mm=ARM[finger] * radians(mcp))
    return dict(main=top["main"][1], assist=top["assist"][1], mcp_deg=None)


def _mcp(pose, finger):
    a = pose.get("angles_deg", {}).get(finger)
    return None if a is None else a[1]


def channel(finger, pose, case, assist_N, main_N, at="desk"):
    """Drum travel and pull. at='hand': tensions are wanted at the wrist end of the sheaths, sheath friction is added."""
    p = motion.data("layout/budget.json")["assumptions"][case]
    base = motion.data("layout/budget.json")["channels"][case][finger + "_flex"]
    free = max(q["free_path_mm"][finger + "_flex"] for q in motion.data("assembly/postures.json").values())
    st, tension, desk = strokes(finger, pose), {"assist": assist_N, "main": main_N}, {}
    for k in tension:
        tube = tubes()[0][finger, k]
        f = tension[k] * (exp(p["mu"] * radians(tube["wrap"])) if at == "hand" else 1)
        tension[k] = f
        stretch = f * ((motion.BARE + free + tube["length"]) / p["EA_N"] + tube["length"] / (motion.AREA * p["PTFE_MPa"]))
        desk[k] = st[k] + base["slack_mm"] + base["play_mm"] + stretch
    s = solve(**desk)
    t = pull(**tension, mu=MU["high" if case == "adverse" else "nominal"])
    need = s["drum"] + motion.LINK_RESERVE + t * motion.BARE / p["EA_N"]
    radius, sweep, _ = motion.MOTORS["MG996R"]
    cap = motion.capacity(radius, sweep)
    return dict(finger=finger, pose=pose, case=case, forces_at=at, hand_main_mm=st["main"], hand_assist_mm=st["assist"],
                desk_main_mm=desk["main"], desk_assist_mm=desk["assist"], carriage_mm=s["x"], pulley_deg=s["out"],
                desk_assist_N=tension["assist"], desk_main_N=tension["main"], drum_N=t, assist_pin_floor_N=TRIP_FACTOR * tension["assist"],
                drum_mm=need, spare_mm=cap - need, carriage_spare_mm=X_WORK - s["x"],
                ok=cap - need >= motion.SPARE and TRIP_FACTOR * tension["assist"] <= PIN_TARGET["assist"] and s["x"] <= X_WORK)


def table():
    """Fist closes in free air at the pulls the old study needed there. The grip load applies at the bottle, and at the
    fist only as a deliberate worst case."""
    rows = []
    for f, case in product(FINGERS, ("nominal", "full_wrap", "adverse")):
        rows.append(channel(f, "bottle", case, **{k + "_N": v for k, v in TARGET.items()}))
        rows.append(channel(f, "bottle", case, **{k + "_N": v for k, v in TARGET.items()}, at="hand"))
        rows.append(channel(f, "fist", case, **{k + "_N": v for k, v in TARGET.items()}))
    return rows


def ratios():
    """Why 1.5: the alternatives, worst finger, target load at the fist. Judged with a 12 N release in the drum line,
    so that the drum line itself also stays within the old cap."""
    radius, sweep, _ = motion.MOTORS["MG996R"]
    cap = motion.capacity(radius, sweep)
    x = max(channel(f, "fist", "full_wrap", 7.0, 4.7)["carriage_mm"] for f in FINGERS)
    out = []
    for k in (1.0, 1.25, 1.5, 1.6, 1.75, 2.0):
        t = (sum(TARGET.values()) + DRAG) / k * (1.0 if k == 1 else 1 + MU["nominal"] * AXLE_R / R_GROUND)
        drum = k * x + motion.LINK_RESERVE + t * motion.BARE / 8000
        out.append(dict(ratio=k, drum_N=t, trip_min_N=1.25 * t, assist_at_12N_trip=k * SPLIT * CAP, drum_mm=drum,
                        spare_mm=cap - drum, ok=1.25 * t <= CAP and k * SPLIT <= 1 and cap - drum >= motion.SPARE))
    return out


def write_tables():
    rows = [{k: round(v, 3) if isinstance(v, float) else v for k, v in r.items()} for r in table()]
    with (HERE / "travel.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    return rows


if __name__ == "__main__":
    for r in write_tables():
        print(" ".join(f"{v:7.2f}" if isinstance(v, float) else f"{v!s:>9}" for v in r.values()))
    for r in ratios():
        print({k: round(v, 2) for k, v in r.items()})
    print("wraps at home", {k: round(v) for k, v in HOME_WRAP.items()}, "tube gap", tubes()[1])
    for k, v in tubes()[0].items():
        print(k, {a: (round(b, 1) if isinstance(b, float) else b) for a, b in v.items()})
