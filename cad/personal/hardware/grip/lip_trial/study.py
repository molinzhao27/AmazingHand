"""Slice the wall versions and the sample plate offline, then see where the line's pull goes in the sliced beads.

    python -m hardware.grip.lip_trial.study walls &     # walls.json
    python -m hardware.grip.lip_trial.study pull        # pull.json, plate/samples.3mf

After build.py, on macOS with Anycubic Slicer Next. The two halves do not need each other. G-code stays in a temporary folder.
"""

import json
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import trimesh as tm

from hardware.assist.geometry import BORE, LINE, LINKS, Assist
from hardware.frames import write
from hardware.grip.first_print import build as first
from hardware.grip.kit import assembly as kit
from hardware.passage import check as passage
from hardware.passage import toolpath as tp
from printing import check_slicing as slicer

from . import beads, build, loads
from . import versions as v

HERE = build.HERE
WORK = 7.9  # N, asked of each assist line at the hand
MAIN = WORK * 0.4 / 0.6  # the equalizer's split
CELL, WORKERS, THREADS = 0.18, 4, 3
BENCH = 30.0  # deg, how far the bench test tilts the line towards the palm


def slice_version(ver, mesh, root, a, M):
    if ver.on_side:
        mesh = mesh.copy().apply_transform([[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 0, 1]])
        mesh.apply_translation([0, 0, -mesh.bounds[0, 2]])
    part, row = v.cut(ver, mesh, root)
    row |= {"what": ver.what}
    if ver.on_side:
        return row
    wall = beads.wall(part)
    full = [w for w in wall if w["length_mm"] >= 1.7 and w["z_mm"] > 1.2]  # where the wall runs the whole length
    row |= {"wall_drawn_min_mm": min(w["drawn_min_mm"] for w in wall),
            "layers_with_a_hole": sum(w["missing_slices"] > 0 for w in wall),
            "layers_where_the_beads_do_not_touch": sum(w["beads_min_mm"] < 0.9 * w["drawn_min_mm"] and not w["missing_slices"] for w in full),
            "plastic_laid_over_room": [min(w["plastic_laid_over_room"] for w in full), max(w["plastic_laid_over_room"] for w in full)],
            "passes_at_z_1.8": min(wall, key=lambda w: abs(w["z_mm"] - 1.8))["passes"][1],
            "narrowest_bond_between_full_layers_mm": min(b["narrowest_mm"] for b in beads.bond(part) if b["at_z_mm"] > 1.2),
            "lip_edges_turn_deg": edges(a, part, "index", M), "layers": wall}
    return row


def slice_samples(root):
    job = slicer.job("samples", [HERE / "stl" / f"{n}.stl" for n in build.SAMPLES], False, root, False)
    code, = (root / "samples/again").glob("plate_*.gcode")
    txt, meshes = code.read_text(errors="ignore"), passage.project_meshes(root / "samples/clean.3mf")
    parts = {n: beads.Part(txt, meshes[n], passage.on_bed(meshes[n], HERE / "stl" / f"{n}.stl")) for n in build.SAMPLES}
    return job, parts, (root / "samples/clean.3mf").read_bytes()


def gap(a, mesh, M):
    """Smallest room between the index braid's surface and the slot face of the wall, over the hand's poses."""
    c, nrm = mesh.triangles_center, mesh.face_normals
    k = a.at["index"]
    face = (k.side * c[:, 0] > 1.0) & (k.side * c[:, 0] < k.lip_u) & (c[:, 1] > 3.9) & (c[:, 1] < k.lip_y + 1.5) & (c[:, 2] < 2.9) & (k.side * nrm[:, 0] > 0.7)
    wall, out = mesh.submesh([np.nonzero(face)[0]], append=True), {}
    for name, pose in kit.POSES.items():
        T = np.linalg.inv(a.h.world(pose)[LINKS["index"][0]])
        line = loads.put(M @ a.h.neutral[LINKS["index"][0]] @ T, a._line("index", pose)[0][3:])
        dense = tp.polylines(line)[0]
        dense = dense[(dense[:, 1] > 3) & (dense[:, 1] < k.lip_y + 2)]
        out[name] = round(float(tm.proximity.closest_point(wall, dense)[1].min()) - LINE, 2)
    return out


def elastic(name, part, n, case, M):
    """Where one load case goes. Peaks are averaged over about one bead width; they rank places, nothing more."""
    import numba as nb

    from .solve import Block
    nb.set_num_threads(THREADS)
    a = Assist()
    k, height = a.at[n], loads.put(M @ a.h.neutral[LINKS[n][0]], [0, 0, 0])[2]
    pinned = case["held"] == "pin"
    far = k.knot[1] + 5
    wide = part.mesh.extents[0] / 2 + 0.3
    b = Block(part.plastic(top=99 if pinned else height + 2), (-wide, -k.R - 0.3), (wide, far), CELL)
    p, f, lip = loads.assist(a, n, case["bend"], case["assist"], M)
    F = b.spread(p, f)
    if case["main"]:
        F += b.spread(*loads.main_line(a, n, case["bend"], case["main"], M))
    end = b.points[:, 1] > far - 1.5 * CELL
    fixed = np.repeat(end[:, None], 3, 1)
    if pinned:  # the pin takes the pull, whatever the finger holds stops it turning
        bore = np.hypot(b.points[:, 1], b.points[:, 2] - height) < 1.35
        fixed = np.repeat(bore[:, None], 3, 1)
        fixed[end, 2] = True
    u = b.solve(F, fixed, tol=1e-3)
    s = b.smooth_all(b.stress(u))
    X, Y, Z = np.meshgrid(k.side * b.x, b.y, b.z.mean(1), indexing="ij")
    floor = height - k.lip_z - BORE
    calm = b.solid & (Y < far - 2) & (np.hypot(Y, Z - height) > 2.2)
    wall = calm & (X > 0.6) & (X < k.lip_u - 0.75) & (Y > k.lip_y - 2.5) & (Y < k.lip_y + 0.15) & (Z < floor + 0.3) & (Z > floor - 1.4)
    zones = {"slot wall": wall, "lip and tunnel": calm & ~wall & (X > 0) & (Y > k.lip_y - 0.2) & (Y < k.knot[1] - 1.5) & (Z < floor + 1.6)}
    zones["elsewhere"] = calm & ~wall & ~zones["lip and tunnel"]
    pull, slide = np.maximum(s[..., 2], 0), np.hypot(s[..., 4], s[..., 5])
    mid, dev = (s[..., 0] + s[..., 1]) / 2, np.hypot((s[..., 0] - s[..., 1]) / 2, s[..., 3])
    peaks = {}
    for z, where in zones.items():
        peaks[z] = {q: round(float(np.nanmax(w[where])), 2) for q, w in
                    (("layers_pulled_apart_MPa", pull), ("layers_slid_MPa", slide), ("along_the_beads_MPa", mid + dev))} if where.any() else None
    cut = np.argmin(abs(b.z[:, 1] - (floor - 0.4)))
    raw = b.stress(u)[:, :, cut, 2] * wall[:, :, cut]
    return {"sample": name, "case": case["name"], "assist_N": case["assist"], "main_N": round(case["main"], 1),
            "lip_force_N": np.round(f[:lip].sum(0), 2), "bricks": len(b.nodes), "loose_bricks": b.dropped, "steps": b.steps, "peaks": peaks,
            "pull_through_the_slot_wall_N": round(float(np.nansum(raw)) * CELL**2, 2)}


def edges(a, part, n, M):
    """A printed lip is a stair. Degrees that the tight line turns on each layer edge."""
    k = a.at[n]
    x, _, z = loads.put(M @ a.h.neutral[LINKS[n][0]], [k.side * k.lip_u, k.lip_y, -k.lip_z])
    return {f"{t}_deg": tp.lip_corners(part.plastic(), x, z, k.lip_y + 3.0, -1, t) for t in (30, 60)}


def frames():
    return {n: np.array(r["hand_to_bed"]) for n, r in json.loads((HERE / "manifest.json").read_text())["parts"].items()}


def walls():
    """walls.json: every version of the slot wall, as the slicer lays it."""
    a, M = Assist(), frames()["index"]  # the coupon and the index sample stand alike
    shapes = {d: build.version(a, d) for d in sorted({w.add for w in v.VERSIONS})}
    with tempfile.TemporaryDirectory(prefix="lip_walls_") as tmp, ProcessPoolExecutor(5) as pool:
        made = {w.name: pool.submit(slice_version, w, shapes[w.add], Path(tmp), a, M) for w in v.VERSIONS}
        gaps = {d: pool.submit(gap, a, m, M) for d, m in shapes.items()}
        made, gaps = ({k: j.result() for k, j in d.items()} for d in (made, gaps))
    for w in v.VERSIONS:
        if not w.on_side:
            made[w.name]["braid_to_wall_mm"] = {"least": min(gaps[w.add].values()), "bottle": gaps[w.add]["bottle"]}
    write(HERE / "walls.json", {"status": "Sliced only, nothing printed", "versions": made})
    for n, r in made.items():
        print(n, {k: r[k] for k in r if k not in ("layers", "what")})


CLAMPED = {"name": "clamped tail, 30 deg", "held": "tail", "bend": BENCH, "assist": WORK, "main": 0.0}
STEEP = CLAMPED | {"name": "clamped tail, 60 deg", "bend": 60.0}
BOTTLE = {"name": "in the finger, bottle pose, both lines", "held": "pin", "bend": float(kit.POSES["bottle"]["index"][1]), "assist": WORK, "main": MAIN}
RUNS = (("index", BOTTLE), ("index_no_wall", BOTTLE), ("index", STEEP), *((n, CLAMPED) for n in build.SAMPLES))


def pull():
    """pull.json and plate/samples.3mf: the sample plate, and where 7.9 N goes in its beads."""
    M = frames()
    with tempfile.TemporaryDirectory(prefix="lip_pull_") as tmp:
        job, sliced, project = slice_samples(Path(tmp))
    with ProcessPoolExecutor(WORKERS) as pool:
        runs = [pool.submit(elastic, n, sliced[n], n.split("_")[0], c, M[n]) for n, c in RUNS]
        runs = [r.result() for r in runs]
    (HERE / "plate").mkdir(exist_ok=True)
    (HERE / "plate/samples.3mf").write_bytes(project)
    ok = all(job["checks"].values())
    write(HERE / "pull.json", {
        "status": "Sliced and calculated only. Nothing printed or pulled. Stresses rank places in the part and are no strength.",
        "sample_plate_checks_pass": ok, "stl_sha256_16": {n: first.digest(HERE / "stl" / f"{n}.stl") for n in build.SAMPLES},
        "working_pull_N": WORK, "sample_plate": job, "elastic": runs})
    print(job["time"], job["grams_total"], job["checks"], job["overhangs_reaching_2mm_or_starting_in_air"])
    for r in runs:
        print(r["sample"], "|", r["case"], "|", r["lip_force_N"], r["steps"], r["pull_through_the_slot_wall_N"], r["peaks"])
    if not ok:
        raise SystemExit("SLICE CHECK FAILED")


if __name__ == "__main__":
    {"walls": walls, "pull": pull}[sys.argv[1]]()
