"""Fourteen bare 2 x 1 mm PTFE tubes from the rack exits to the wrist. Millimetres, newtons, degrees. No motor commands.

    python route.py                          table for inputs.json
    python route.py --inputs other.json      the same for changed coordinates

Hand frame. Every tube leaves the rack straight along +Y, crosses a cubic fan and is straight again before the wrist.
"""

import argparse
import copy
import json
from itertools import combinations
from math import atan, cos, degrees, exp, hypot, pi, radians, sin
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
OD, ID, LINE = 2.0, 1.0, 0.5
AREA = pi * (OD**2 - ID**2) / 4
REAR = -20.0  # rear face of hardware/bench/sheath_adapter
CASES = {"nominal": (0.12, 600.0), "adverse": (0.21, 400.0)}  # friction, PTFE MPa, as in layout/budget.json
LOAD = {"assist": 7.0, "flex": 4.7, "side": 5.0}  # screening pull at the desk per tube, not a rating


def load(path=HERE / "inputs.json"):
    c = json.loads(Path(path).read_text())
    if len(c["lines"]) != 14 or len({v["command"] for v in c["lines"].values()}) != 10:
        raise ValueError("Expected fourteen tubes on ten commands")
    f = [0, *c["combs"]["at"].values(), 1]
    if sorted(set(f)) != f:
        raise ValueError("Comb positions are fractions of the fan, in order from the rack to the wrist")
    return c


def changed(c, **edits):
    """Copy with dotted edits, for example changed(c, **{"rack.x_offset": 10})."""
    c = copy.deepcopy(c)
    for key, value in edits.items():
        *head, last = key.split(".")
        d = c
        for k in head:
            d = d[k]
        d[last] = value
    return c


def stations(c):
    """Y of the tube exits at the rack, both ends of the fan, and the deck combs."""
    end = REAR - c["fan"]["straight_at_wrist"]
    start = end - c["fan"]["length"]
    s = {"rack": start - c["fan"]["straight_at_rack"], "fan_start": start, "fan_end": end}
    return s | {k: start + f * c["fan"]["length"] for k, f in c["combs"]["at"].items()}


def deck_z(c):
    return -c["rack"]["line_below_hand_axis"] - c["rack"]["mount_below_line"]


def ends(c, name):
    """(x, z) at the rack and at the wrist, with the hand turned on its stand."""
    row, r, t = c["lines"][name], c["rack"], radians(c["turn_deg"])
    x, z = row["wrist_xz"]
    a = np.array([row["rack_xz"][0] + r["x_offset"], row["rack_xz"][1] - r["line_below_hand_axis"]])
    return a, np.array([x * cos(t) + z * sin(t), z * cos(t) - x * sin(t)])


def at(c, name, y):
    """Centreline points at the given y, between the rack exit and the wrist."""
    a, b = ends(c, name)
    p, y = stations(c), np.asarray(y, float)
    t = np.clip((y - p["fan_start"]) / c["fan"]["length"], 0, 1)
    s = t * t * (3 - 2 * t)
    return np.stack([a[0] + s * (b[0] - a[0]), y, a[1] + s * (b[1] - a[1])], -1)


def slope(c, name, y):
    q = at(c, name, [y - 0.01, y + 0.01])
    return (q[1] - q[0]) / (q[1, 1] - q[0, 1])


def path(c, name, step=0.25):
    """From the stop at the rack to the stop at the hand."""
    lo, hi = stations(c)["rack"] - c["rack"]["socket_depth"], c["lines"][name]["stop_y"]
    return at(c, name, np.linspace(lo, hi, round((hi - lo) / step) + 1))


def cut(c, name):
    return float(np.linalg.norm(np.diff(path(c, name), axis=0), axis=1).sum())


def kind(name):
    return name.split("_")[1]


def table(c):
    out = {}
    for i, name in enumerate(sorted(c["lines"], key=lambda n: c["lines"][n]["rack_xz"][0]), 1):
        a, b = ends(c, name)
        r, L = hypot(*(b - a)), c["fan"]["length"]
        wrap = degrees(2 * atan(1.5 * r / L))
        length, pull = cut(c, name), LOAD[kind(name)]
        row = {"order": i, "command": c["lines"][name]["command"], "rack_xz": a.round(3).tolist(),
               "wrist_xz": (b.round(3) + 0.0).tolist(), "stop_y": c["lines"][name]["stop_y"], "tube_mm": length,
               "bends": 2 if r > 1e-6 else 0, "wrap_deg": wrap, "min_radius_mm": L**2 / (6 * max(r, 1e-9))}
        for case, (mu, E) in CASES.items():
            row[f"hand_share_{case}"] = exp(-mu * radians(wrap))
            row[f"squash_mm_{case}"] = pull * length / (AREA * E)
        out[name] = {k: round(v, 3) if isinstance(v, float) else v for k, v in row.items()}
    return out


def gaps(c, paths=None):
    """Free space between every pair of tubes, smallest first. Half a sample is taken off, so it is a lower bound."""
    first = stations(c)["rack"]
    q = paths or {n: path(c, n) for n in c["lines"]}
    q = {n: p[(p[:, 1] >= first) & (p[:, 1] <= 0)] for n, p in q.items()}  # inside the palm the bores hold them
    trees = {n: cKDTree(p) for n, p in q.items()}
    step = max(np.linalg.norm(np.diff(p, axis=0), axis=1).max() for p in q.values())
    out = []
    for m, n in combinations(q, 2):
        d, _ = trees[m].query(q[n])
        i = int(d.argmin())
        out.append((round(float(d[i] - OD - step / 2), 3), m, n, round(float(q[n][i, 1]), 1)))
    return sorted(out)


def crossings(c):
    """Pairs that swap left and right on the way. The upper one is given first."""
    y = np.linspace(*(stations(c)[k] for k in ("fan_start", "fan_end")), 3001)
    q, out = {n: at(c, n, y) for n in c["lines"]}, []
    for m, n in combinations(q, 2):
        d = q[m][:, 0] - q[n][:, 0]
        if d[0] * d[-1] < 0:
            i = int(abs(d).argmin())
            dz = q[m][i, 2] - q[n][i, 2]
            top, low = (m, n) if dz > 0 else (n, m)
            out.append({"above": top, "below": low, "y": round(float(y[i]), 1), "free_height_mm": round(abs(float(dz)) - OD, 2)})
    return sorted(out, key=lambda r: r["y"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--inputs", type=Path, default=HERE / "inputs.json")
    c = load(ap.parse_args().inputs)
    print({k: round(v, 1) for k, v in stations(c).items()}, "deck z", deck_z(c))
    for n, r in table(c).items():
        print(f"{r['order']:2d} {n:14s} {r['rack_xz']!s:>16} -> {r['wrist_xz']!s:>14}  tube {r['tube_mm']:6.1f}  wrap {r['wrap_deg']:5.1f}"
              f"  R {r['min_radius_mm']:6.0f}  reaches hand {r['hand_share_nominal']:.2f}/{r['hand_share_adverse']:.2f}"
              f"  squash {r['squash_mm_nominal']:.2f}/{r['squash_mm_adverse']:.2f}")
    print("total tube", round(sum(r["tube_mm"] for r in table(c).values())), "mm")
    print("closest", *gaps(c)[:5], sep="\n  ")
    print("crossings", *crossings(c), sep="\n  ")


if __name__ == "__main__":
    main()
