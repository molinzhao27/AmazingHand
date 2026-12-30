"""Clearance checks of the seat in the whole hand. Exits 1 on a failure.

    python -m hardware.grip.thumb.check                run all jobs, two at a time, write report.json
    python -m hardware.grip.thumb.check motion|cords|cover|build|palm|carrier|loads     one job

Rigid nominal CAD on sampled poses. No print error, cloth, wear or cord stiffness.
"""

import json
import os
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from subprocess import run as call

for v in ("IGL_NUM_THREADS", "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
    os.environ.setdefault(v, "1")

import igl  # noqa: E402
import numpy as np  # noqa: E402
import trimesh as tm  # noqa: E402

from check_assembly import solid  # noqa: E402
from hardware.cords import routes  # noqa: E402
from hardware.frames import PORTS  # noqa: E402
from hardware.poses import ROUTES, interpolate, route  # noqa: E402
from hardware.thumb import module as M  # noqa: E402
from rig import HERE, NAMES, apply  # noqa: E402

from . import seat as S  # noqa: E402
from .scene import PARTS, hand, mesh, out, shape, signed  # noqa: E402

FOLDER = Path(__file__).resolve().parent
NEW = {"thumb_carrier": "thumb_carrier", "palm_10": "palm_10_with_seat"}
STEPS = 10  # per leg of each motion
EPS = 1e-3  # mm3
JOBS = ("motion", "cords", "cover", "build", "loads", "palm", "carrier")


def poses(steps=STEPS):
    """The four published motions, and the way into the bottle grip."""
    p = hand()[2]
    for name in ROUTES:
        for a, b, t, pose in route(p, name, steps):
            yield f"{name} {a}-{b} {t:.2f}", pose
    for t in np.linspace(0, 1, steps + 1):
        yield f"grip clear-body {t:.2f}", interpolate(p["clear"], p["body"], t)


def solids():
    return {n: solid(shape(NEW[n]) if n in NEW else mesh(n)) for n in PARTS}


# ---------------------------------------------------------------- jobs
def motion():
    """Both changed parts against every other rigid part."""
    h, _, _ = hand()
    s, seen = solids(), {}
    fits = {}  # overlaps the present hand already has at rest, such as pins in their holes
    hits, near, count = {}, {}, 0
    box = {n: np.array(v.bounding_box()).reshape(2, 3) for n, v in s.items()}
    corners = {n: np.array(np.meshgrid(*b.T, indexing="ij")).reshape(3, -1).T for n, b in box.items()}
    for key, pose in poses():
        T = h.transforms(pose)
        count += 1
        lo = {n: apply(T[PARTS[n]["bone"]], c).min(0) for n, c in corners.items()}
        hi = {n: apply(T[PARTS[n]["bone"]], c).max(0) for n, c in corners.items()}
        for a in NEW:
            for b in s:
                if a == b or (b in NEW and a > b) or PARTS[a]["bone"] == PARTS[b]["bone"]:
                    continue
                if np.linalg.norm(np.maximum(0, np.maximum(lo[a] - hi[b], lo[b] - hi[a]))) > 4:
                    continue
                rel = np.linalg.inv(T[PARTS[a]["bone"]]) @ T[PARTS[b]["bone"]]
                tag = a, b, rel.round(6).tobytes()
                if tag not in seen:
                    moved = s[b].transform(rel[:3])
                    gap = s[a].min_gap(moved, 4.0)
                    seen[tag] = gap, (s[a] ^ moved).volume() if gap < 1e-5 else 0.0
                gap, v = seen[tag]
                pair = f"{a}/{b}"
                if v > EPS:
                    hits[pair] = max(hits.get(pair, (0, "")), (round(v, 4), key))
                if gap < near.get(pair, (4.0,))[0]:
                    near[pair] = round(gap, 3), key
    # Fine sweep of the hinge alone, and both stops
    joint = M.frames()[0]
    sweep = {}
    turn = lambda q: s["thumb_carrier"].transform(M.swing(q, joint)[:3])
    fine = [q for q in np.arange(0, 36.01, 0.5) if (turn(q) ^ s["palm_10"]).volume() > EPS]
    bite = {q: round((turn(q) ^ s["palm_10"]).volume(), 3) for q in (-1.0, 36.2, 36.3, 36.5, 37.0)}
    # The seat has to meet before the old 37 deg stop, and rest must be where it was
    old_rest = solid(mesh("palm_10")).min_gap(solid(mesh("thumb_carrier")), 2)
    sweep = {"overlap_at_deg": fine, "overlap_mm3_past_stops": bite, "gap_at_half_travel_mm": round(turn(18).min_gap(s["palm_10"], 2), 3),
             "rest_gap_mm": round(turn(0).min_gap(s["palm_10"], 2), 3), "rest_gap_before_mm": round(old_rest, 3)}
    for n in ("thumb_hinge_pin", "thumb_base", "thumb_bolt0", "thumb_bolt1", "thumb_nut0", "thumb_nut1", "thumb_clamp_screw"):
        v = (s[n] ^ s["palm_10" if PARTS[n]["bone"] == 0 else "thumb_carrier"]).volume()
        fits[n] = round(v, 4)
    ok = not hits and not fine and bite[36.3] > 0.1 and bite[-1.0] > 0.1 and bite[36.2] < EPS and max(fits.values()) < EPS
    ok &= abs(sweep["rest_gap_mm"] - sweep["rest_gap_before_mm"]) < 0.01
    return ok, {"poses": count, "overlaps": hits, "closest_mm": near, "hinge": sweep, "fitted_overlap_mm3": fits}


def cords():
    """Air around all ten lines, compared with the present parts by the same method."""
    h, data, _ = hand()
    new, old = ({n: (shape(NEW[n]) if fresh else mesh(n)) for n in NEW} for fresh in (True, False))
    trees = {}
    for k, group in (("new", new), ("old", old)):
        for n, m in group.items():
            t = igl.AABB()
            t.init(m.vertices, m.faces)
            trees[k, n] = t, m
    worst = {"new": {}, "old": {}}
    inside = {}
    seen = set()
    for key, pose in poses(6):
        tag = np.concatenate([np.round(pose[n], 4) for n in NAMES]).tobytes()
        if tag in seen:
            continue
        seen.add(tag)
        T = h.transforms(pose)
        lines = [k for k in PORTS if k.split("_")[0] in ("index", "middle", "thumb")]
        path = routes(h, data, pose)
        A, B, who = (np.concatenate(v) for v in zip(*((path[k][:-1], path[k][1:], np.full(len(path[k]) - 1, i)) for i, k in enumerate(lines))))
        use = (np.maximum(A[:, 1], B[:, 1]) > 11.4) & (np.minimum(A[:, 1], B[:, 1]) < 75)
        A, B, who = A[use], B[use], who[use]
        size = np.linalg.norm(B - A, axis=1)
        t = [np.linspace(0, 1, max(2, int(np.ceil(s / 0.8)) + 1)) for s in size]
        leg, t = np.repeat(np.arange(len(A)), [len(v) for v in t]), np.concatenate(t)
        spot = lambda g, u: A[g] + u[:, None] * (B[g] - A[g])
        for (k, n), (tree, m) in trees.items():
            back = np.linalg.inv(T[PARTS[n]["bone"]])
            away = lambda x: np.sqrt(tree.squared_distance(m.vertices, m.faces, x)[0]) - 0.25
            x = apply(back, spot(leg, t))
            near = np.all((x > m.bounds[0] - 3) & (x < m.bounds[1] + 3), axis=1)
            d = np.full(len(x), 9.0)
            d[near] = away(x[near])
            # Distance changes by no more than the step, so points further out need no second look
            limit = np.array([max(0.6, worst[k].get(f"{c}/{n}", (3,))[0]) for c in lines])[who[leg]]
            i = np.flatnonzero(d < limit + 0.45)
            if not len(i):
                continue
            g = np.repeat(leg[i], 9)
            u = np.clip(np.repeat(t[i], 9) + np.tile(np.arange(-4, 5) * 0.1, len(i)) / size[g], 0, 1)
            q = spot(g, u)
            ok = (q[:, 1] > 11.4) & (q[:, 1] < 75)
            q, g = q[ok], g[ok]
            x = apply(back, q)
            d = away(x)
            low = d < 0.6
            cut = np.zeros(len(d), bool)
            if k == "new" and low.any():
                cut[low] = signed(x[low], m) < 0
            for c in np.unique(who[g]):
                mine, pair = who[g] == c, f"{lines[c]}/{n}"
                if d[mine].min() < worst[k].get(pair, (3,))[0]:
                    worst[k][pair] = round(float(d[mine].min()), 3), key
                if cut[mine].any():
                    inside[pair] = key
    # Elastic: cords lie in their slot at rest and at full swing
    joint, r = M.frames()[0], M.CORD_Z
    cord = {"new": {}, "old": {}}
    for q in (0.0, 18.0, 36.0):
        turn = np.linspace(0, np.radians(q), 9)
        for e in (-1, 1):
            a = [[e * M.CORD_X, M.REAR + 1.2, r], [e * M.CORD_X, -5, r]] + [[e * M.CORD / 2, r * np.sin(t), r * np.cos(t)] for t in turn]
            a.append(np.array([e * M.CORD / 2, 0, 0]) + np.array([0, M.CLAMP_Y - 1.5, r]) @ M.swing(q, np.eye(4))[:3, :3].T)
            for u, v in zip(a[:-1], a[1:]):
                if np.linalg.norm(np.subtract(v, u)) < 1e-6:
                    continue
                tube = solid(tm.creation.cylinder(radius=M.CORD / 2 - 0.05, segment=[apply(joint, u), apply(joint, v)], sections=20))
                for k, group in (("new", new), ("old", old)):
                    for n, m in group.items():
                        v_ = (tube ^ solid(m).transform(M.swing(q, joint)[:3] if n == "thumb_carrier" else np.eye(4)[:3])).volume()
                        cord[k][f"{n} at {q:g}"] = round(cord[k].get(f"{n} at {q:g}", 0) + v_, 3)
    lost = {p: [v[0], worst["old"].get(p, (3,))[0]] for p, v in worst["new"].items() if v[0] < worst["old"].get(p, (3,))[0] - 0.02}
    ok = not inside and max(cord["new"].values()) < EPS and min(v[0] for v in worst["new"].values()) > 0.18
    return ok, {"worst_air_mm": dict(sorted(worst["new"].items(), key=lambda i: i[1][0])[:8]), "less_air_than_before_new_old_mm": lost,
                "cut_by_plastic": inside, "elastic_overlap_mm3": cord["new"], "elastic_overlap_before_mm3": cord["old"]}


def cover():
    """Depth under the fitted glove surface, foam pad, and where a glove fold could be pinched."""
    h, _, p = hand()
    carrier, palm, added = shape("thumb_carrier"), shape("palm_10_with_seat"), shape("thumb_seat_support")
    old = mesh("thumb_carrier")
    depth, room = {}, {}
    fresh = tm.sample.sample_surface_even(carrier, 9000, seed=1)[0]
    fresh = fresh[signed(fresh, old) > 0.05]
    pts = {"support": tm.sample.sample_surface_even(added, 5000, seed=1)[0], "carrier_new_plastic": fresh, "carrier": carrier.vertices}
    face = np.array([S.on_face(x, r, S.rise(x)) for x, r in S.FACE[1:7]])  # the outer lip where the faces close
    for k in ("rest", "straight", "spread", "curl", "clear", "folded", "fist", "point"):
        if k == "rest":
            skin = tm.load_mesh(HERE / "models/rest.stl")
        else:
            with np.load(out() / f"hardware/skin_{k}.npz") as f:
                skin = tm.Trimesh(f["v"], f["f"], process=False)
        T = h.transforms(p[k])
        depth[k] = {n: round(float(-signed(apply(T[0 if n == "support" else 13], v), skin).max()), 2) for n, v in pts.items()}
        if k == "clear":
            v = apply(T[13], fresh)
            shallow = apply(np.linalg.inv(M.frames()[0]), fresh[signed(v, skin).argmax()][None])[0].round(1).tolist()
        depth[k]["carrier_before"] = round(float(-signed(apply(T[13], old.vertices), skin).max()), 2)
        room[k] = round(float(-signed(apply(M.frames()[0], face), skin).max()), 2)
    pad = tm.load_mesh(HERE / "hardware/liner/pads.stl", process=True)
    pads = [solid(b) for b in pad.split()]
    foam = lambda m, turns=(0,): round(min(float(b.min_gap(solid(m).transform(M.swing(q)[:3]), 9)) for b in pads for q in turns), 3)
    gaps = {"carrier": foam(carrier, (0, 12, 24, 36)), "carrier_before": foam(old, (0, 12, 24, 36)), "support": foam(added)}
    least = min(v[n] for v in depth.values() for n in ("support", "carrier_new_plastic"))
    ok = least > 0.58 and all(v["carrier"] > v["carrier_before"] - 0.02 for v in depth.values())
    ok &= gaps["carrier"] > 2.0 and gaps["support"] > 1.0  # pass limit of hardware/liner for moving parts
    return ok, {"depth_below_skin_mm": depth, "closing_lip_depth_mm": room, "shallowest_new_carrier_point_mm": shallow, "foam_gap_mm": gaps,
                "size_with_glove": "unchanged, all new plastic lies under the approved 199 mm surface"}


def build():
    """Print meshes, overhangs and the documented assembly steps with the new parts."""
    joint, _, d = M.frames()
    s = solids()
    others = lambda *skip: {n: v for n, v in s.items() if n not in skip}
    at = lambda *p: apply(joint, np.array(p, float))
    rod = lambda a, b, r: solid(tm.creation.cylinder(radius=r, segment=[at(*a), at(*b)], sections=32))
    hit = lambda tool, group: {n: round(v, 3) for n, b in group.items() if (v := (tool ^ b).volume()) > EPS}
    thumb = [n for n in PARTS if n.startswith("thumb") and PARTS[n]["bone"] != 0]
    fixed = {n: v for n, v in s.items() if n not in thumb}
    steps = {}
    # Carrier alone goes in along the metacarpal, dowel out. Then dowel and jaws from the outer side
    steps["carrier into fork"] = {}
    for t in np.arange(0, 30.1, 0.5):
        moved = s["thumb_carrier"].translate((t * joint[:3, 1]).tolist())
        for n, v in hit(moved, {k: fixed[k] for k in ("palm_10",)}).items():
            steps["carrier into fork"][n] = max(v, steps["carrier into fork"].get(n, 0))
    steps["dowel from outer side"] = hit(rod((-5.05, 0, 0), (-60, 0, 0), 1.45), others("thumb_hinge_pin"))
    steps["12 mm jaw, outer side"] = hit(rod((-5.45, 0, 0), (-45, 0, 0), 6.0), others())
    steps["6 mm jaw, inner side"] = hit(rod((5.45, 0, 0), (45, 0, 0), 3.0), others())
    # Elastic threaded from behind through both web holes, at least 8 mm of straight room
    steps["elastic from behind"] = {}
    for e in (-1, 1):  # the present heel already closes part of this path
        tool = rod((e * M.CORD_X, M.REAR - 8, M.CORD_Z), (e * M.CORD_X, -5.2, M.CORD_Z), 0.65)
        now, before = (tool ^ s["palm_10"]).volume(), (tool ^ solid(mesh("palm_10"))).volume()
        if now > before + EPS:
            steps["elastic from behind"][f"side {e}"] = [round(now, 3), round(before, 3)]
    # Knot pocket of the opposition line stays open to the palm
    x, y, z = M.SIDE_ANCHOR
    steps["line stopper from the palm"] = hit(rod((x, y + 2.1, z), (x, y + 2.1, -40), 1.6), {"thumb_carrier": s["thumb_carrier"], "palm_10": s["palm_10"]})
    clamp = apply(joint, [0, M.CLAMP_Y, 30]) - apply(joint, [0, M.CLAMP_Y, 0])
    steps["elastic clamp driver"] = hit(solid(tm.creation.cylinder(radius=0.7, segment=[at(0, M.CLAMP_Y, M.CORD_Z + 4), at(0, M.CLAMP_Y, M.CORD_Z + 30)], sections=24)), others("thumb_clamp_screw"))
    for j in (0, 1):
        for n, sign in ((f"thumb_nut{j}", 1), (f"thumb_bolt{j}", -1)):
            c = np.asarray(s[n].to_mesh().vert_properties)[:, :3]
            u = sign * d.frame[:3, 2]
            end = c.mean(0) + u * ((c @ u).max() - c.mean(0) @ u)
            c0 = end + 0.05 * u
            if "bolt" in n:
                axis = c[np.abs(c @ u - (c @ u).max()) < 0.2].mean(0)
                c0 = axis + 0.05 * u
            steps[f"driver on {n}"] = hit(solid(tm.creation.cylinder(radius=2.0, segment=[c0, c0 + 25 * u], sections=24)), {k: s[k] for k in ("thumb_carrier", "palm_10")})
    prints = {}
    for f in ("thumb_carrier", "palm_10_with_seat"):
        m = tm.load_mesh(FOLDER / f"print/{f}.stl")
        prints[f] = overhang(m)
    from hardware.build import print_orientation
    from types import SimpleNamespace

    for f, kind in (("thumb_carrier", "carrier"), ("palm_10", "frame")):
        prints[f + " before"] = overhang(print_orientation(SimpleNamespace(name=f, kind=kind), mesh(f))[0])
    files = {p.name: tm.load_mesh(p) for p in sorted((FOLDER / "stl").glob("*.stl"))}
    closed = {n: bool(m.is_volume and m.body_count == 1) for n, m in files.items()}
    ops = json.loads((FOLDER / "changes.json").read_text())
    from .build import merged

    same = solid(files["palm_10_with_seat.stl"])
    redo = merged({n: files[Path(c["stl"]).name] for n, c in ops.items()})
    apart = (same - redo).volume() + (redo - same).volume()
    ok = not any(steps.values()) and all(closed.values()) and apart < 5
    return ok, {"assembly_hits_mm3": steps, "closed_single_solid": closed, "changes_json_against_merged_palm_mm3": round(apart, 3), "print": prints,
                "volume_mm3": {n: round(m.volume, 1) for n, m in files.items()} | {f"{n} before": round(mesh(n).volume, 1) for n in NEW}}


def overhang(m):
    n, z = m.face_normals[:, 2], m.triangles_center[:, 2]
    return {"size_mm": m.extents.round(1).tolist(), "bed_mm2": round(float(m.area_faces[(n < -0.999) & (z < 0.05)].sum())),
            "steeper_than_45_mm2": round(float(m.area_faces[(n < -np.cos(np.radians(45)) - 1e-3) & (z > 0.05)].sum()))}


def loads():
    from . import loads as L

    plain, _ = L.run()
    shim, _ = L.run(True)
    keep = next(k for k in plain["cases"] if k.startswith("0.85 Nm, bottle on proximal link"))
    # Flank averages, so the check does not hang on the assumed contact stiffness
    push = max(v["outboard"]["N"] for v in plain["cases"].values())
    ok = min(plain["contact_area_mm2"].values()) > 25 and push / plain["contact_area_mm2"]["outboard"] < 6
    return ok, {**plain, "with_shim_ring": {keep: shim["cases"][keep]}}


def stress(kind):
    from . import strength

    r = strength.job(kind)
    work = [k for k in r if k.startswith("0.85 Nm, bottle") and "no flexor" not in k or "opposition" in k]
    return max(r[k]["across_layers_MPa"] for k in work) < 16 and r["residual"] < 1e-6, r


def one(name):
    ok, r = {"motion": motion, "cords": cords, "cover": cover, "build": build, "loads": loads}.get(name, lambda: stress(name))()
    return {"ok": bool(ok), **r}


def start(name):
    p = call([sys.executable, "-m", "hardware.grip.thumb.check", name], cwd=HERE, capture_output=True, text=True, timeout=240)
    if not p.stdout.strip().startswith("{"):
        return name, {"ok": False, "error": p.stderr[-1500:]}
    return name, json.loads(p.stdout)


def start_present():
    """The present fork under the opening moment alone, same mesh size and material."""
    p = call([sys.executable, "-m", "hardware.grip.thumb.strength", "present"], cwd=HERE, capture_output=True, text=True, timeout=120, check=True)
    return json.loads(p.stdout)


def digests():
    from hashlib import sha256

    return {p.name: sha256(p.read_bytes()).hexdigest() for p in sorted((FOLDER / "stl").glob("*.stl"))}


def main():
    if len(sys.argv) > 1:
        r = one(sys.argv[1])
        print(json.dumps(r, indent=1, default=lambda v: v.item()))
        sys.exit(0 if r["ok"] else 1)
    with ThreadPoolExecutor(2) as pool:
        r = dict(pool.map(start, JOBS))
    r["load_for_comparison_on_present_palm"] = {"ok": True, **start_present()}
    r["stl_sha256"] = {"ok": True, **digests()}
    (FOLDER / "report.json").write_text(json.dumps(r, indent=1) + "\n")
    print({k: v["ok"] for k, v in r.items()})
    if not all(v["ok"] for v in r.values()):
        sys.exit("Check failed")


if __name__ == "__main__":
    main()
