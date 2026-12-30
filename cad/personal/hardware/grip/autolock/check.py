"""Lock, release, return, fit and full-hand checks on the files in changes.json. Rigid nominal CAD, no loads.

    cd cad/personal && export HAND_OUT=/path/to/out ASSIST=/path/to/hardware/assist
    python -m hardware.grip.autolock.check     # four processes, writes report.json
"""

import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from time import time

for v in ("OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "OMP_NUM_THREADS", "IGL_NUM_THREADS"):
    os.environ[v] = "1"

import manifold3d as mf
import numpy as np
import trimesh as tm

from . import design as ds
from . import hand

EPS = 1e-3
km = ds.km
RETURN_N = 2.5  # least return-cord pull set in ../../knuckles/ASSEMBLY.md
SPRING = {"outside_mm": 3.0, "free_mm": 5.0, "rate_N_per_mm": 0.5, "solid_max_mm": 2.5}
FRICTION = 0.3


class Finger:
    """One knuckle with the palm cut down to its surroundings."""

    def __init__(self, n):
        self.n, self.k, self.g, self.F = n, km.build(n), ds.geometry(n), ds.frame(n)
        parts = hand.modified()
        near = mf.Manifold.cube((60, 60, 60), True).translate(tuple(self.k["pivot"]))
        self.palm = hand.manifold(parts["palm_10"][2]) ^ near
        self.get = lambda s: hand.manifold(parts[f"{n}_{s}"][2])
        self.base, self.pin, self.strut = self.get("base"), self.get("strut_pin"), self.get("strut")
        self.steel = {s: self.get(s) for s in ("pivot_pin", "play_screw", "return_clamp")}
        self.hinge = self.world(ds.HV, ds.HZ)
        self.lo, self.hi = self.k["limits"]

    def world(self, v, z, u=0.0):
        return (self.F @ [self.g.s * u, self.g.y(v), z, 1])[:3]

    def lift(self, deg):
        from hardware.knuckles.check import about

        return about(-self.F[:3, 0], self.hinge, deg)

    def turn(self, q):
        from hardware.knuckles.check import about

        return about(self.k["axis"], self.k["pivot"], q)

    def at(self, q, deg, strut=None):
        return (strut or self.strut).transform((self.turn(q) @ self.lift(deg))[:3])


def first(f, a, b, tol=2e-3):
    """Edge between f(a) clear and f(b) touching."""
    if f(a) > EPS or f(b) <= EPS:
        return None
    while abs(b - a) > tol:
        c = (a + b) / 2
        a, b = (a, c) if f(c) > EPS else (c, b)
    return round((a + b) / 2, 3)


def motion(n):
    """The strut alone: does it hold, does it let go, does it fall back, can it stick."""
    from hardware.knuckles.check import gap, hit, man, rod

    f, fail = Finger(n), []
    need = lambda ok, msg: fail.append(f"{n}: {msg}") if not ok else None
    stop = first(lambda q: hit(f.base.transform(f.turn(q)[:3]), f.palm), 0.0, -2.0)
    end = first(lambda q: hit(f.base.transform(f.turn(q)[:3]), f.palm), f.hi, f.hi + 2)
    need(stop is not None and end is not None, "a travel stop is gone")
    rest = stop + 0.02
    out = {"stops_deg": [stop, end]}

    # Set: the wall stops the nose. Every strut length.
    out["opens_to_deg_when_set"] = {}
    for e in ds.SIZES:
        s = f.strut if e == 0 else man(ds.strut(n, e))
        falls = max(hit(f.at(rest, d, s), f.palm) for d in np.linspace(0, ds.LIFT, 9)) < EPS
        play = first(lambda q: hit(f.at(q, 0, s), f.palm), rest, rest + 4) if falls else None
        out["opens_to_deg_when_set"][f"{e:+.1f}"] = play if falls else "too long to fall in"
        if e == 0:
            need(falls and play is not None and play - stop < 1.2, f"set strut lets the finger reach {play}")
            # Half-set struts must still hold, or let go cleanly. Find where holding ends.
            holds = [d for d in np.arange(0, ds.LIFT + 0.1, 1) if hit(f.at(play + 0.3, d), f.palm) > EPS]
            out["still_holds_when_raised_deg"] = float(max(holds))

    # Raised: free over the whole range and a little beyond, against the clevis, base and steel.
    qs = np.linspace(stop + 0.02, end - 0.02, 14)
    out["raised_air_to_clevis_mm"] = round(min(gap(f.at(q, ds.LIFT), f.palm) for q in qs), 3)
    need(out["raised_air_to_clevis_mm"] > 0.1, "raised strut drags on the clevis")
    free = [d for d in np.arange(0, ds.LIFT + 0.1, 0.5) if max(hit(f.at(q, d), f.palm) for q in qs) < EPS]
    out["free_from_deg"] = float(min(free))
    need(out["free_from_deg"] <= ds.LIFT - 1.5, "too little spare lift")
    over = first(lambda d: hit(f.strut.transform(f.lift(d)[:3]), f.base), 1.0, ds.LIFT + 3)
    under = first(lambda d: hit(f.strut.transform(f.lift(d)[:3]), f.base), 1.0, -2.0)
    out["strut_travel_deg"] = [under, over]
    need(over is not None and ds.LIFT - 0.1 < over < ds.LIFT + 1.5, f"up stop at {over}")
    need(under is not None and -1 < under <= 0.01, f"down stop at {under}")

    # Return: at each angle the spring lowers the strut until it rests on the wall's edge. It must sink
    # steadily on the way home, so nothing catches, and be fully down at the rest stop.
    ride = []
    for q in np.linspace(end - 0.02, rest, 26):
        d = ds.LIFT
        while d > 0 and hit(f.at(q, max(d - 0.5, 0)), f.palm) < EPS:
            d = max(d - 0.5, 0)
        ride.append(d)
    out["ride_deg_from_spread_to_rest"] = ride[::5] + [ride[-1]]
    need(ride[-1] == 0, "strut does not fall home at rest")
    # Moving one step home at the ridden height never meets the wall end-on.
    qs = np.linspace(end - 0.02, rest, 26)
    need(all(hit(f.at(b, d), f.palm) < EPS for d, b in zip(ride, qs[1:])), "strut catches on the way home")

    # Other parts
    for d in np.linspace(0, ds.LIFT, 9):
        s = f.strut.transform(f.lift(d)[:3])
        need(hit(s, f.base) < EPS and hit(s, f.pin) < EPS, f"strut meets its lug at {d:g} deg")
    for q in (rest, 0, f.hi):
        moving = f.base.transform(f.turn(q)[:3]), f.pin.transform(f.turn(q)[:3]), f.at(q, 0 if q <= 0 else ds.LIFT)
        for m in moving:
            need(all(hit(m, s) < EPS for s in f.steel.values()) and hit(m, f.palm) < EPS, f"overlap at {q:g} deg")
    need(hit(f.base, f.pin) < EPS, "hinge pin overlaps the lug")

    # Assembly: base with strut and pin slides in from the front.
    y = f.F[:3, 1]
    group = f.base + f.pin + f.strut
    slide = max(hit(f.palm, group.translate(tuple(y * s))) for s in np.arange(0, 22, 0.5))
    need(slide < EPS, f"does not slide in, {slide:.3f} mm3")

    # Spread line: wall, lug bore, strut arm, knot. The knot seat gives the extra stroke.
    a, r, w = f.g.k.arm, f.g.r, km.WALL_V
    knot = lambda d: ds.swing(ds.ARM[1], -r, d)
    line = lambda q, d: [f.world(w, -r, a), *[(f.turn(q) @ np.r_[f.world(*p, a), 1])[:3] for p in ((-0.6, -r), knot(d))]]
    size = lambda p: float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())
    p = line(0, 0)
    for i in (0, 1):
        t = rod(p[i], p[i + 1], 0.5)
        need(hit(t, f.palm) + hit(t, f.base) + hit(t, f.strut) < EPS, "spread line cuts plastic when set")
    out["spread_line_mm"] = {"to_raise_strut": round(size(line(0, 0)) - size(line(0, ds.LIFT)), 2),
                             "finger_stroke_after": round(size(line(0, ds.LIFT)) - size(line(f.hi, ds.LIFT)), 2)}

    # Force order. The cord holds the finger on its stop, so the strut carries nothing while it lifts.
    h, reach = r + ds.HZ, ds.HV - ds.SPRING_V
    length = lambda d: ds.SPRING_TOP - ds.swing(ds.SPRING_V, ds.Z1, d)[1]
    push = lambda d: SPRING["rate_N_per_mm"] * (SPRING["free_mm"] - length(d))
    lever = ds.centre(f.g)
    raise_n = push(ds.LIFT) * reach / h
    out["forces"] = {
        "spring_length_set_raised_mm": [round(length(0), 2), round(length(ds.LIFT), 2)],
        "spring_push_set_raised_N": [round(push(0), 2), round(push(ds.LIFT), 2)],
        "line_pull_to_raise_N": round(raise_n, 2),
        "line_pull_that_starts_the_finger_N": RETURN_N,
        "line_must_drop_below_to_set_N": round(push(0) * reach / h, 2),
        "strut_force_at_100_Nmm_N": round(100 / lever, 1),
    }
    need(raise_n * 1.5 < RETURN_N, f"strut needs {raise_n:.2f} N to lift")
    # Under load: friction at the nose against the line's moment. Pull that would drag it free at 100 Nmm.
    grip = FRICTION * (ds.HV - ds.nose_v(f.g)) + ds.HZ - ds.CZ
    extra = 100 / a - RETURN_N
    out["forces"]["line_pull_to_free_it_against_100_Nmm_N"] = (
        round((push(ds.LIFT) * reach + extra * grip) / (h - grip), 1) if h > grip else "none, stays locked")
    return out, fail


def loads(n):
    """Hand calculation of the small contacts at 100 N mm. Not a strength claim."""
    g = ds.geometry(n)
    F = 100 / ds.centre(g)
    E = 1800 / (1 - 0.38**2) / 2
    rho, width = ds.HV - ds.nose_v(g), 2 * ds.HALF
    half = np.sqrt(4 * F / width * rho / np.pi / E)
    outer = g.half - ds.centre(g) - ds.HALF - ds.SIDE - 0.2
    inner = ds.PIN_L - outer - 2 * (ds.HALF + ds.SIDE)
    walls = {"outer_cheek": outer + 0.2, "eye": ds.EYE - ds.PIN_RUN / 2, "inner_pin_bite": inner,
             "land_above_nose_contact": ds.LAND - ds.CZ}
    return {"strut_N": round(F, 1), "nose_contact_width_mm": round(2 * half, 2),
            "nose_peak_MPa": round(2 * F / width / np.pi / half, 1),
            "strut_squash_MPa": round(F / width / (ds.Z1 - ds.Z0), 1),
            "pin_on_cheeks_MPa": round(F / ds.PIN_D / (outer + inner), 1),
            "pin_in_eye_MPa": round(F / ds.PIN_D / width, 1),
            "walls_mm": {k: round(v, 2) for k, v in walls.items()}}, (
        [f"{n}: thin {walls}"] if min(walls.values()) < 0.45 or half > walls["land_above_nose_contact"] else [])


def fit():
    from scipy.spatial import cKDTree

    from hardware.knuckles.check import skin_margin

    fail, out = [], {"assist_lines_included": hand.ASSIST.joinpath("changes.json").exists()}
    new = hand.modified()
    if len(hand.manifold(new["palm_10"][2]).decompose()) != 1:
        fail.append("palm is not one body")
    for label in ("rest", "spread"):
        skin = tm.load(hand.PERSONAL / f"models/{label}.stl")
        tree = cKDTree(skin.vertices)
        for n in ds.NAMES:
            f = Finger(n)
            q, d = (0, 0) if label == "rest" else (f.hi, ds.LIFT)
            for part, m in (("base", f.base.transform(f.turn(q)[:3])), ("strut", f.at(q, d))):
                a = skin_margin(hand.mesh(m), skin, tree)
                out.setdefault(f"{n}_{part}_skin_mm", {})[label] = round(a, 2)
                if a < 0.8:
                    fail.append(f"{n} {part} {a:.2f} mm inside the {label} skin")
    out["loads_at_100_Nmm"] = {}
    for n in ds.NAMES:
        out["loads_at_100_Nmm"][n], bad = loads(n)
        fail += bad
    return out, fail


def poses(h):
    """Which strut is up follows from the spread command: any finger with q > 0."""
    from hardware.frames import interpolate
    from hardware.poses import presets

    p = {**presets(h), "grip": hand.target_pose()}
    legs = {"bottle": [("rest", "grip"), ("straight", "grip")], "fist": [("clear", "folded"), ("folded", "fist")],
            "open": [("rest", "straight"), ("straight", "spread")]}
    out = {k: [(f"{a}-{b}@{t:.2f}", interpolate(p[a], p[b], t)) for a, b in v for t in np.linspace(0, 1, 7)]
           for k, v in legs.items()}
    out["single"] = []
    for n in ds.NAMES:  # one spread command at a time, straight, at rest and with the bottle bend
        for at in ("straight", "rest", "grip"):
            q = {k: v.copy() for k, v in p[at].items()}
            q[n][0] = h.interfaces[n]["limits"][1]
            out["single"].append((f"{n} spread at {at}", q))
    return out


def whole(label):
    """hardware.check on the changed hand, each strut set or raised with its own finger."""
    from hardware import check
    from hardware.cords import routes
    from hardware.frames import CARRIER, Kinematics

    h = Kinematics(hand.cached())
    f = {n: Finger(n) for n in ds.NAMES}
    parts = [(n, *p) for n, p in hand.modified().items()]
    extra = {n: 20 + i for i, n in enumerate(ds.NAMES)}
    parts = [(p[0], p[1], extra[p[0][:-6]], p[3]) if p[0].endswith("_strut") else p for p in parts]
    check.mesh_items = lambda: parts
    test = check.Interference()
    test.digits = [d if d in check.NAMES else "palm" for d in test.digits]
    test.digits = ["palm" if "_assist_" in n else d for n, d in zip(test.names, test.digits)]
    assist = None
    if hand.ASSIST.joinpath("changes.json").exists():
        sys.path_importer_cache.clear()
        import importlib.util

        spec = importlib.util.spec_from_file_location("assist_geometry", hand.ASSIST / "geometry.py")
        mod = importlib.util.module_from_spec(spec)
        sys.modules["assist_geometry"] = mod
        spec.loader.exec_module(mod)
        assist = mod.Assist(h)
    trees = {n: tm.proximity.ProximityQuery(hand.modified()[f"{n}_strut"][2]) for n in ds.NAMES}
    near = 99.0
    for key, pose in poses(h)[label]:
        T = h.transforms(pose)
        up = [T[CARRIER[n]] @ f[n].lift(ds.LIFT if pose[n][0] > 0 else 0) for n in ds.NAMES]
        test.place(np.concatenate([T, up]))
        test.rigid(key, None)
        lines = routes(h, h.interfaces, pose)
        # The strut's own line is tested in motion(); here it would run through the arm at the old knot.
        test.passages(key, {k: v for k, v in lines.items() if not k.endswith("_side") or k == "thumb_side"})
        if assist:
            for name, pts in assist.routes(pose).items():
                n = name.split("_")[0]
                dense = np.concatenate([np.linspace(a, b, 12) for a, b in zip(pts, pts[1:])])
                M = np.linalg.inv(test.T[extra[n]])
                near = min(near, float(np.abs(trees[n].signed_distance(dense @ M[:3, :3].T + M[:3, 3])).min()) - 0.25)
    new = {f"{n}_{s}" for n in ds.NAMES for s in ("base", "strut", "strut_pin")}
    out = {"poses": test.count["poses"], "between_digits_min_mm": {k: v["mm"] for k, v in test.closest.items()},
           "lines_nearest_new_parts_mm": {k: [v["part"], v["sample_air_mm"]] for k, v in test.worst_line.items()
                                          if v["part"] in new}}
    if assist:
        out["assist_line_to_strut_mm"] = round(near, 2)
    return out, [f"{k}: {v}" for k, v in test.errors.items()]


def run(name):
    t = time()
    out, fail = motion(name) if name in ds.NAMES else fit() if name == "fit" else whole(name)
    print(f"{name}: {time() - t:.0f} s", "; ".join(fail) or "clear", flush=True)
    return out, fail


def main():
    from hardware.knuckles.check import compact

    names = sys.argv[1:] or ["single", "bottle", "fist", "open", *ds.NAMES, "fit"]
    with ProcessPoolExecutor(4) as pool:
        done = dict(zip(names, pool.map(run, names)))
    fail = [f"{k}: {x}" for k, (_, xs) in done.items() for x in xs]
    result = {"status": "fail" if fail else "pass", "failures": fail,
              "scope": "Rigid nominal CAD and hand calculation. Nothing printed, loaded or cycled.",
              "spring_assumed": SPRING, "friction_assumed": FRICTION, **{k: v for k, (v, _) in done.items()}}
    if len(sys.argv) == 1:
        (ds.HERE / "report.json").write_text(compact(result) + "\n")
    else:
        print(compact(result))
    return not fail


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
