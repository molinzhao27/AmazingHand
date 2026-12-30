"""Optional thicker palm core for the off-motor upright study.

python -m hardware.grip.study.saddle --cad --slice --sweep --replay
No change to the outside of the hand, film grade, linkages or foam pattern.
This is an experimental insert. Do not print both cores for one hand.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import tempfile
from zipfile import ZipFile

import numpy as np

from ...frames import write
from .vertical import run, setup, trial, HERE

OUT = HERE / "saddle"
LIFT = 1.6
# Derived by a search on simulated slip. These are trial settings, not a
# loading card. The heel rig has ten independent lines, not five actuators.
TUNED = {
    "index_flex": 345,
    "middle_flex": 335,
    "ring_flex": 670,
    "little_flex": 685,
    "thumb_flex": 340,
    "index_assist": 450,
    "middle_assist": 450,
    "ring_assist": 455,
    "little_assist": 445,
    "thumb_side": 625,
}
NEAR_STOP = {**TUNED, "middle_flex": 235}


def cases():
    for name, weights in (("balanced", TUNED), ("at stop", NEAR_STOP)):
        for drag in ("nominal", "adverse"):
            for mu in (0.6, 0.8, 0.9, 1.0, 1.1, 1.2):
                yield (
                    name,
                    weights,
                    drag,
                    dict(mu=mu, palm_backing_mm=LIFT, axial_backing=True),
                    30.0,
                )
    for name, settings in [
        ("stock core", dict(palm_backing_mm=0.0)),
        ("small bottle", dict(diameter_error_mm=-1.0)),
        ("large bottle", dict(diameter_error_mm=1.0)),
        ("lower centre", dict(offset_mm=15.0)),
        ("higher centre", dict(offset_mm=-15.0)),
        ("soft pad", dict(foam="middle")),
        ("thin film", dict(film_mm=0.07)),
        ("earlier stops", dict(stop_inset_deg=0.1)),
        ("short transfer", dict(transfer_s=0.35)),
        ("long transfer", dict(transfer_s=2.0)),
        ("finer timestep", dict(dt=0.000125)),
        ("half impedance ratio", dict(impratio=1000.0)),
        ("double mass", dict(mass=1.06)),
        ("10 percent light", {}),
    ]:
        weights = (
            TUNED
            if name != "10 percent light"
            else {k: v * 0.9 for k, v in TUNED.items()}
        )
        yield (
            name,
            weights,
            "nominal",
            dict(mu=1.2, palm_backing_mm=LIFT, axial_backing=True) | settings,
            30.0,
        )


def sweep():
    with ProcessPoolExecutor(max_workers=3) as pool:
        rows = list(pool.map(run, cases()))
    write(OUT / "trials.json", rows)
    for row in rows:
        print(
            row["name"],
            row["friction"],
            row["settings"]["mu"],
            round(row["max_travel_mm"], 3),
            round(row["minimum_catch_clearance_bound_mm"], 3),
            row["clear_and_held"],
        )


def generate():
    import cadquery as cq
    from ..pad import build

    shapes, meta = build.build(build.palm_mesh(), LIFT)
    for n, s in shapes.items():
        m = build.mesh(s)
        assert m.is_volume and len(m.split()) == 1
        m.export(OUT / (n + ".stl"))
        if n == "palm_core":
            cq.exporters.export(cq.Workplane(obj=s), str(OUT / "palm_core.step"))
            reload = (
                cq.importers.importStep(str(OUT / "palm_core.step")).solids().vals()
            )
            if (
                len(reload) != 1
                or not reload[0].isValid()
                or abs(reload[0].Volume() - s.Volume()) > 1.0
            ):
                raise ValueError("invalid STEP")
            m.apply_transform(
                build.tm.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])
            )
            m.apply_translation(-np.r_[m.bounds.mean(0)[:2], m.bounds[0, 2]])
            m.export(OUT / "palm_core_plus_print.stl")
    return dict(
        offset_mm=LIFT,
        face_mm=build.P["face_mm"],
        petg_solid_g=shapes["palm_core"].Volume() * 0.00127,
        **meta,
    )


def reslice():
    from printing import check_slicing as slicer

    name = "palm_core_plus"
    previous = slicer.SETTINGS.copy()
    try:
        with tempfile.TemporaryDirectory() as t:
            slicer.SETTINGS["brim_width"] = "8"
            result = slicer.job(
                name, [OUT / "palm_core_plus_print.stl"], True, Path(t), False
            )
            path = Path(t) / name / "clean.3mf"
            with ZipFile(path) as z:
                if any(".gcode" in p.lower() for p in z.namelist()) or not all(
                    result["checks"].values()
                ):
                    raise ValueError(result["checks"])
            (OUT / (name + ".3mf")).write_bytes(path.read_bytes())
            (OUT / "slice.json").write_text(
                json.dumps(result, indent=2, default=str) + "\n"
            )
            print(result["time"], result["grams_total"])
    finally:
        slicer.SETTINGS.clear()
        slicer.SETTINGS.update(previous)


def assembled(locked):
    import trimesh
    from ..kit.assembly import make

    parts = make(locked)
    for n in ("palm_core", "palm_face"):
        g, b, _ = parts[n]
        assert b == 0
        parts[n] = g, b, trimesh.load_mesh(OUT / (n + ".stl"))
    return parts


def passage(parts, poses):
    """Distance to changed faces only. The old bore check still applies.

    Use a pitch/2 sampling allowance plus 0.21 mm for the greatest knot
    offset and threading adjustment in the installed kit. This extra margin
    is only an estimate for trajectories outside the old samples.
    """
    import igl
    from ..kit.routing import Assist, route, solve, cloud, PITCH, LINE_RADIUS

    h = route.kin()
    a = Assist(h)
    closest = {}
    trees = {}
    for n in ("palm_core", "palm_face"):
        m = parts[n][2]
        tree = igl.AABB()
        tree.init(m.vertices, m.faces)
        trees[n] = (m, tree)
    count = 0
    for key, q in poses:
        _, lines = solve(h, a, q)
        assert len(lines) == 14
        count += 1
        points = np.vstack([cloud(p) for p in lines.values()])
        for n, (m, t) in trees.items():
            dist2 = t.squared_distance(m.vertices, m.faces, points)[0]
            gap = float(np.sqrt(dist2.min())) - LINE_RADIUS - PITCH / 2 - 0.21
            if n not in closest or closest[n]["mm"] > gap:
                closest[n] = dict(mm=round(gap, 4), pose=str(key))
    return {"poses": count, "after_allowances": closest}


def validate(meta):
    from ..kit.routing import trajectory, pose_at
    from ..kit.assembly import geometry_check

    for locked, label in [(False, "free"), (True, "locked")]:
        parts = assembled(locked)
        report = geometry_check(parts, 8, locked)
        report["line_gaps"] = passage(
            parts, ((key, pose_at(q, locked)) for key, q in trajectory(8, locked))
        )
        print(label, report["intersections"], report["line_gaps"], flush=True)
        meta[label] = report
    write(OUT / "geometry.json", meta)


def replay():
    from ..kit.loaded import check

    parts = assembled(True)
    report = {}
    for name, w, drag, settings in [
        ("balanced", TUNED, "nominal", {}),
        ("at stop", NEAR_STOP, "nominal", {"mu": 0.8}),
        ("earlier stops", NEAR_STOP, "nominal", {"mu": 0.8, "stop_inset_deg": 0.1}),
        ("adverse", TUNED, "adverse", {}),
    ]:
        c, r, x, fit, _ = setup(
            w,
            drag,
            **(dict(palm_backing_mm=LIFT, axial_backing=True, mu=1.2) | settings),
        )
        raw = trial(c, r, x, fit=fit, duration=30.0, detail=True)
        v = check(raw, parts, c)
        v["line_gaps"] = passage(
            parts,
            (
                (k, {n: np.asarray(q) for n, q in angles.items()})
                for k, angles in v["angles_deg"].items()
            ),
        )
        v["screen"] = raw["screen"]
        v["travel_mm"] = raw["max_travel_mm"]
        v["min_catch_mm"] = raw["minimum_catch_clearance_bound_mm"]
        v["grams"] = w
        v["inputs"] = dict(mu=c.mu, drag=drag, stop_inset_deg=c.stop_inset_deg)
        print(
            name,
            v["line_gaps"],
            v["rigid_stop_replay"],
            v["min_mm"],
            min(v["foam_room_mm"].values()),
            flush=True,
        )
        report[name] = v
        write(OUT / "replay.json", report)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    for f in ("cad", "slice", "sweep", "replay"):
        p.add_argument("--" + f, action="store_true")
    args = p.parse_args()
    OUT.mkdir(exist_ok=True)
    if args.cad:
        validate(generate())
    if args.slice:
        reslice()
    if args.sweep:
        sweep()
    if args.replay:
        replay()
