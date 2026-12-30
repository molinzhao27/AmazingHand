"""Fit, travel, access and lock checks on the files in changes.json. Rigid nominal CAD, no loads.

    cd cad/personal && HAND_OUT=/path/to/out python -m hardware.grip.knuckles.check     # about 90 s in two processes, writes report.json
"""

import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from time import time

for v in ("OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[v] = "1"

import numpy as np
import trimesh as tm

from . import design as ds
from . import hand

EPS = 1e-3
SWEEPS = {  # each leg is sampled at `steps` intervals
    "sweep_open": [("rest", "straight", "spread")],
    "sweep_curl": [("rest", "curl"), ("clear", "point")],
    "sweep_fist": [("clear", "folded", "fist")],
    "sweep_grip": [("rest", "clear", "grip")],
}


def fit():
    """Solids, bonds and distance to the skin."""
    from scipy.spatial import cKDTree

    from hardware.knuckles.check import skin_margin

    old, new = hand.original(), hand.modified()
    fail, out = [], {}
    palm, palm0 = hand.manifold(new["palm_10"][2]), hand.manifold(old["palm_10"][2])
    if len(palm.decompose()) != 1 or not new["palm_10"][2].is_volume:
        fail.append("palm is not one closed body")
    out["palm_added_cm3"] = round((palm - palm0).volume() / 1000, 3)
    out["palm_removed_cm3"] = round((palm0 - palm).volume() / 1000, 3)
    load = lambda n: tm.load_mesh(hand.HERE / hand.CHANGES[n]["stl"])
    out["tie_bond_mm3"] = {}
    for k in ds.TIES:
        t = hand.manifold(load(f"palm_tie_{k}"))
        ends = sorted((p.volume() for p in (t ^ palm0).decompose()), reverse=True)
        out["tie_bond_mm3"][k] = [round(v, 1) for v in ends[:2]]
        if len(ends) < 2 or ends[1] < 8:
            fail.append(f"{k} tie is not bonded at both ends")
    for n in ds.NAMES:
        a, b = hand.manifold(old[f"{n}_base"][2]), hand.manifold(new[f"{n}_base"][2])
        out.setdefault("base_removed_mm3", {})[n] = round((a - b).volume(), 2)
        if (b - a).volume() > 0.5:  # tessellation noise only
            fail.append(f"{n} base grew")
        # plastic left round the thread and the pocket, measured on the solids
        g, (u, v) = ds.geometry(n), ds.lock_uv(n)
        mouth, near = ds.TIP_R + ds.DEPTH + ds.SPARE, min(0, v + ds.SPARE + ds.RELIEF)
        walls = {"thread_to_plate_edge": g.tongue + u - ds.PILOT / 2,
                 "thread_to_dowel_hole": ds.lever(n) - ds.PILOT / 2 - ds.km.dg.PIN_PRESS_D / 2,
                 "pocket_to_tongue_edge": g.tongue + u - mouth,
                 "pocket_to_dowel_hole": np.hypot(u, near) - mouth - ds.km.dg.PIN_RUN_D / 2,
                 "tongue_under_pocket": g.R - g.zt - ds.DEPTH - ds.SPARE}
        out.setdefault("walls_mm", {})[n] = {k: round(w, 2) for k, w in walls.items()}
        if min(walls.values()) < 1.2:
            fail.append(f"{n} thin wall {walls}")
    out["skin_margin_mm"] = {}
    for label in ("rest", "spread", "curl"):
        skin = tm.load(hand.PERSONAL / f"models/{label}.stl")
        tree = cKDTree(skin.vertices)
        for name, c in hand.CHANGES.items():
            if c["bone"] == 0 and c["op"] in ("union", "add"):
                d = skin_margin(load(name), skin, tree)
                out["skin_margin_mm"].setdefault(name, {})[label] = round(d, 2)
                if d < 1.0:
                    fail.append(f"{name} is {d:.2f} mm inside the {label} skin")
    return out, fail


def lock():
    """What the seated screw allows, what the backed-out screw allows, and how much print error it takes up."""
    from hardware.knuckles.check import about, gap, hit

    fail, out = [], {}
    new = hand.modified()
    palm = hand.manifold(new["palm_10"][2])
    for n in ds.NAMES:
        k = ds.km.build(n)
        base, z = hand.manifold(new[f"{n}_base"][2]), hand.world_z(n)
        turn = lambda q: base.transform(about(k["axis"], k["pivot"], q)[:3])
        free = hand.manifold(new[f"{n}_splay_lock"][2])
        seated = hand.manifold(tm.load_mesh(hand.HERE / f"stl/{n}_splay_lock_seated.stl"))
        down = lambda s: seated.translate(tuple(-z * s))  # s mm further in than nominal
        lo, hi = k["limits"]

        def first(f, a, b, tol=1e-3):
            """f is clear at a and touching at b."""
            if f(a) > EPS or f(b) <= EPS:
                return None
            while abs(b - a) > tol:
                c = (a + b) / 2
                a, b = (a, c) if f(c) > EPS else (c, b)
            return (a + b) / 2

        stop = first(lambda q: hit(turn(q), palm), 0, -2)
        # Free: every spread angle, and the finger lifted by the whole thrust gap.
        gaps = [gap(free, turn(q)) for q in np.linspace(lo, hi, 9)]
        lifted = max(hit(free, turn(q).translate(tuple(z * ds.km.GAP))) for q in np.linspace(lo, hi, 9))
        # Locked: turn the screw in until the finger is held on its stop, then try to open it.
        depth = first(lambda s: hit(turn(stop + 0.01), down(s)), -1.3, 0.6)
        opens = first(lambda q: hit(turn(q), down(depth - 0.002)), stop + 0.01, 3)
        take = {}
        for e in (-0.25, -0.15, 0.15, 0.3):  # flank printed e mm toward (+) or away from (-) the screw
            q = stop + np.degrees(e / ds.lever(n))
            take[f"{e:+.2f}"] = first(lambda s: hit(turn(q), down(s)), -1.3, 0.6)
        row = {"rest_stop_deg": round(stop, 2), "opens_to_deg_when_locked": round(opens, 2),
               "play_when_locked_deg": round(opens - stop, 2),
               "seated_depth_error_mm": round(depth, 3),
               "screw_depth_change_mm_for_flank_error_mm": {a: None if b is None else round(b, 2) for a, b in take.items()},
               "backed_out_air_mm": round(min(gaps), 3), "lever_mm": round(ds.lever(n), 2)}
        out[n] = row
        if opens - stop > 0.15:
            fail.append(f"{n} lock leaves {opens - stop:.2f} deg")
        if min(gaps) < 0.1 or lifted > EPS:
            fail.append(f"{n} backed-out screw touches the finger")
        if None in take.values() or any(abs(b + float(a)) > 0.06 for a, b in take.items()):
            fail.append(f"{n} lock does not follow the flank: {take}")
        # The screw stays under the back of the plate in both positions, on its own axis.
        top = ds.geometry(n).top(ds.LOCK_V) - ds.geometry(n).R + ds.DEPTH - ds.SCREW_L
        row["recess_mm"] = {"locked": round(top, 2), "backed_out": round(top - ds.FREE_TURNS * ds.PITCH, 2)}
        if row["recess_mm"]["backed_out"] < 0:
            fail.append(f"{n} screw stands proud when backed out")
        # Straight 1.5 mm hex driver from the back of the hand, everything else fitted.
        key = hand.driver(n, 0.9, 45, seated)
        for other, (_, _, m) in new.items():
            if not other.endswith("splay_lock") and hit(key, hand.manifold(m)) > EPS:
                fail.append(f"{other} blocks the {n} lock driver")
        handle = next((d for d in (12, 10, 8, 6, 4) if all(
            hit(hand.driver(n, d / 2, 45, seated, 6), hand.manifold(m)) < EPS
            for o, (_, _, m) in new.items())), 0)
        row["driver_handle_6mm_up_max_d"] = handle
    return out, fail


def sweep(paths, steps=8):
    """hardware.check on the changed hand: every close pair of rigid parts and all ten lines."""
    from hardware import check
    from hardware.cords import routes
    from hardware.frames import Kinematics, interpolate
    from hardware.poses import presets

    interfaces = hand.cached()
    parts = hand.modified()
    check.mesh_items = lambda: ((n, *p) for n, p in parts.items())
    h, test = Kinematics(interfaces), check.Interference()
    poses = {**presets(h), "grip": hand.target_pose()}
    for path in paths:
        for a, b in zip(path, path[1:]):
            for t in np.linspace(0, 1, steps + 1):
                pose, key = interpolate(poses[a], poses[b], t), f"{a}-{b}@{t:.3f}"
                test.place(h.transforms(pose))
                test.rigid(key, None)
                test.passages(key, routes(h, h.interfaces, pose))
    changed = {n for n in hand.CHANGES if n in parts} | {"palm_10"}
    near = {k: v["mm"] for k, v in test.closest.items()}
    out = {"legs": [" - ".join(p) for p in paths], "poses": test.count["poses"], "between_digits_min_mm": near,
           "tightest_line_mm": min(((v["sample_air_mm"], k, v["part"]) for k, v in test.worst_line.items()), default=None),
           "lines_nearest_changed_parts": {k: [v["part"], v["sample_air_mm"]] for k, v in test.worst_line.items()
                                           if v["part"] in changed}}
    return out, [f"{k}: {v}" for k, v in test.errors.items()]


def access():
    """The repository's own assembly audit, with the changed solids in place."""
    from hardware.access import parts_cache

    parts_cache.ready = lambda: True  # the part cache is replaced below
    from hardware.access import probes

    parts = hand.modified()
    for name, c in hand.CHANGES.items():
        if c["op"] == "add":
            probes.META[name] = {"group": "steel", "bone": c["bone"]}
    solids = {n: hand.manifold(p[2]) for n, p in parts.items()}
    probes.solid = solids.__getitem__
    from hardware.access import audit

    for f in (audit.controls, audit.dowels, audit.screws, audit.inserts, audit.lines, audit.tools):
        f()
    rows = [r for r in audit.ROWS if r["kind"] == "check"]
    bad = [f"{r['group']} | {r['name']} | {r['detail']}" for r in rows if not r["ok"]]
    before = json.loads((hand.PERSONAL / "hardware/access/audit.json").read_text())
    notes = {(r["group"], r["name"]) for r in audit.ROWS if r["kind"] != "check" and not r["ok"]}
    known = {(r["group"], r["name"]) for r in before["rows"] if r["kind"] != "check" and not r["ok"]}
    return {"checks": len(rows), "passed": len(rows) - len(bad), "checks_before": before["checks"],
            "new_notes": sorted(" | ".join(n) for n in notes - known)}, bad


def run(name):
    t = time()
    job = {"fit": fit, "lock": lock, "access": access}.get(name)
    out, fail = job() if job else sweep(SWEEPS[name])
    print(f"{name}: {time() - t:.0f} s", "; ".join(fail) or "clear", flush=True)
    return out, fail


def main():
    names = sys.argv[1:] or [*SWEEPS, "access", "lock", "fit"]
    with ProcessPoolExecutor(2) as pool:
        done = dict(zip(names, pool.map(run, names)))
    fail = [f"{k}: {f}" for k, (_, fs) in done.items() for f in fs]
    result = {"status": "fail" if fail else "pass", "failures": fail,
              "scope": "Rigid nominal CAD. Nothing printed, loaded or cycled.",
              **{k: v for k, (v, _) in done.items()}}
    if len(sys.argv) == 1:
        from hardware.knuckles.check import compact

        (hand.HERE / "report.json").write_text(compact(result) + "\n")
    else:
        print(json.dumps(result, indent=1, default=str))
    return not fail


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
