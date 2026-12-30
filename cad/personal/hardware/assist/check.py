"""Check the assist parts and lines on the merged hand. Writes report.json.

From cad/personal, after hardware.assist.build:  python -m hardware.assist.check [--steps 16] [--cache FOLDER]

Everything is read back from changes.json and the STLs. Rigid overlap and the ten main lines use the
same test as hardware.check. The assist lines touch plastic on purpose (tongue, lip), so they are
tested as 0.47 mm tubes: contact passes, cutting into a part fails, and so does any sample more than
0.02 mm inside contact.
"""

import os

for _pool in ("OMP_NUM_THREADS", "IGL_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
    os.environ.setdefault(_pool, "1")  # before numpy and igl load; --jobs sets the cores used

import argparse
import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations, pairwise

import cadquery as cq
import igl
import numpy as np
import trimesh as tm

import hardware.check as base
from check_assembly import solid
from hardware import cords
from hardware.bench import bench
from hardware.bridge import closest
from hardware.frames import ASM, LINKS, ROOT, interpolate, write
from hardware.poses import ROUTES, route
from rig import apply

from .build import FORCE, HERE, cache_folder, merged, poses
from .cad import SEAT_D, SHEATH_OD
from .geometry import FINGERS, PORTS, STOP_Y, Assist

SKIN = 0.235  # tested radius of an assist line


def sequence(a, steps):
    """Labelled poses: every design route, rest to the grip, and spread at every bend."""
    p = poses(a)
    for label in ROUTES:
        for s, e, t, pose in route(p, label, steps):
            yield (s if t == 0 else e if t == 1 else f"{s}-{e}@{t:.3f}"), pose
    for t in np.linspace(0, 1, steps + 1)[1:]:
        yield ("grip_target" if t == 1 else f"rest-grip_target@{t:.3f}"), interpolate(p["rest"], p["grip_target"], t)
    # Spread is only used with open fingers in the routes. Here one finger at a time does both,
    # with its neighbours straight, up to the 90 degree limit.
    for n in FINGERS:
        high = a.h.interfaces[n]["limits"][1]
        for bend in np.linspace(p["straight"][n][1], 90, 7):
            yield f"{n} spread {high:g}, MCP {bend:.0f}", {**p["straight"], n: np.array([high, bend, 0, 0])}


class Overlap(base.Interference):
    """hardware.check without its 10 mm gap measurement between fingers, which is not reported here.

    Every pair of parts whose boxes meet gets the solid intersection, in every pose.
    """

    def rigid(self, key, endpoint=None):
        self.count["poses"] += 1
        for i in range(1, len(self.parts)):
            low, high = self.lo[i], self.hi[i]
            meet = np.all((self.lo[:i] < high + 1e-5) & (self.hi[:i] > low - 1e-5), axis=1)
            for j in np.flatnonzero(meet):
                relative = self.inverse[self.bones[i]] @ self.T[self.bones[j]]
                stamp = (i, j, np.rint(relative * 1e7).astype(np.int64).tobytes())
                if stamp not in self.prev:
                    self.count["rigid_booleans"] += 1
                    self.prev[stamp] = (self.bodies[i] ^ self.bodies[j]).volume()
                if self.prev[stamp] > base.VOLUME_EPS:
                    self.failure(key, self.names[i] + "/" + self.names[j], self.prev[stamp])


def tubes(test, key, name, line, errors, near):
    """Assist line against every rigid part."""
    a, b = line[:-1], line[1:]
    keep = np.linalg.norm(b - a, axis=1) > 1e-5
    a, b, index = a[keep], b[keep], np.flatnonzero(keep)
    samples = [np.linspace(s, t, max(2, int(np.ceil(np.linalg.norm(t - s) / 0.15)) + 1)) for s, t in zip(a, b)]
    owner = np.repeat(np.arange(len(a)), [len(x) for x in samples])
    samples = np.concatenate(samples)
    for i, (part, _, bone, mesh) in enumerate(test.parts):
        use = np.all((samples > test.lo[i] - 1) & (samples < test.hi[i] + 1), axis=1)
        if not use.any():
            continue
        xyz = apply(test.inverse[bone], samples[use])
        d = np.sqrt(test.trees[i].squared_distance(mesh.vertices, mesh.faces, xyz)[0])
        kind = "own_link" if part == name.split("_")[0] + "_proximal" else part
        air = float(d.min()) - 0.25
        old = near.setdefault(name, {}).get(kind)
        if old is None or air < old["air_mm"]:
            near[name][kind] = {"air_mm": round(air, 4), "at": key}
        for r in np.unique(owner[use][d < SKIN + 0.08]):
            tube = solid(tm.creation.cylinder(radius=SKIN, segment=[a[r], b[r]], sections=24))
            hit = (tube ^ test.bodies[i]).volume()
            if hit > 1e-4:
                tag = f"{name}.{index[r]}/{part}"
                if hit > errors.get(tag, {}).get("volume_mm3", 0):
                    errors[tag] = {"at": key, "volume_mm3": round(hit, 5)}


def lines_apart(key, main, extra, gaps):
    everything = {**main, **extra}
    box = {k: (np.minimum(p[:-1], p[1:]), np.maximum(p[:-1], p[1:])) for k, p in everything.items()}
    for x, y in combinations(everything, 2):
        if x not in extra and y not in extra:
            continue
        (a0, a1), (b0, b1) = box[x], box[y]
        lower = np.maximum(a0[:, None] - b1, b0 - a1[:, None]).max(axis=2)
        p, q = everything[x], everything[y]
        for i, j in np.argwhere(lower < gaps.get((x, y), (4.0,))[0]):
            d = closest(p[i], p[i + 1], q[j], q[j + 1])
            if d < gaps.get((x, y), (4.0,))[0]:
                gaps[x, y] = d, key


def against_taut_main(a, interfaces):
    """The loaded main lines leave the middle of their guides. Closest approach on their real rims."""
    from hardware.wear import paths as rims
    h = a.h
    h.interfaces = interfaces
    out = {}
    for label, pose in poses(a).items():
        extra = a.routes(pose)
        for key in [n + k for n in FINGERS for k in ("_flex", "_side")]:
            main = np.asarray(rims.solve(h, key, pose)[1])
            for name, line in extra.items():
                d = min(closest(*s, *t) for s in pairwise(line) for t in pairwise(main))
                if d < out.get(name, {}).get("mm", 9):
                    out[name] = {"mm": round(d, 3), "line": key, "at": label}
    return out


def under_skin(a, folder):
    """Smallest depth of the new palmar features below the target glove surface."""
    out = {}
    for label, pose in poses(a).items():
        path = folder / f"skin_{label}.npz"
        if not path.exists():
            continue
        with np.load(path) as f:
            v, faces = np.asarray(f["v"], float), np.asarray(f["f"])
        for name, line in a.routes(pose).items():
            boss = tm.load_mesh(HERE / f"stl/{name}_eyelet.stl").vertices
            run = np.concatenate([np.linspace(s, t, 20) for s, t in pairwise(line[1:])])
            for k, p, r in (("eyelet_mm", boss, 0), ("line_mm", run, 0.25)):
                d = -float(igl.signed_distance(np.asarray(p, float), v, faces)[0].max()) - r
                if d < out.setdefault(name, {}).get(k, (99,))[0]:
                    out[name][k] = round(d, 2), label
    return out


def foam(a):
    """Lines at rest against the committed palm pads, which were cut for ten lines."""
    sheets = [solid(m) for m in tm.load_mesh(ROOT / "liner/pads.stl").split()]
    out = {}
    for name, line in a.routes(a.h.rest).items():
        hit = 0.0
        for s, t in pairwise(line[:4]):
            tube = solid(tm.creation.cylinder(radius=0.25, segment=[s, t], sections=24))
            hit += sum((tube ^ p).volume() for p in sheets) / (np.pi * 0.25**2)
        out[name] = round(hit, 1)
    return out


def virtual_work(a):
    """Arm from geometry against the change of the drawn line itself."""
    worst = length = 0.0
    d = 0.05
    for n in FINGERS:
        for q in (0.0, a.h.interfaces[n]["limits"][1]):
            for bend in np.linspace(10 if n == "index" else 0.5, 89.5, 40):
                at = lambda b: {**a.h.rest, n: np.array([q, b, 0, 0])}
                l = [a._line(n, at(b))[1]["length_mm"] for b in (bend - d, bend + d)]
                points, s = a._line(n, at(bend))
                worst = max(worst, abs((l[0] - l[1]) / np.radians(2 * d) - s["mcp_arm_mm"]))
                length = max(length, abs(cords.length(points) - s["length_mm"]))
    return {"largest_arm_error_mm": round(worst, 5), "largest_drawn_length_error_mm": round(length, 5)}


def wrist(parts):
    """Sheaths in their seats, through the unchanged adapter and stand."""
    palm = solid(dict((n, m) for n, _, _, m in parts)["palm_10"])
    bar = solid(dict((n, m) for n, _, _, m in parts)["assist_sheath_clamp"])
    info = json.loads((ROOT / "bench/manifest.json").read_text())["parts"]
    around = {}
    for name in ("sheath_adapter", "stand_upright"):
        m = tm.load_mesh(ROOT / "bench" / info[name]["stl"]).apply_transform(info[name]["T_hand_from_stl"][0])
        around[name] = solid(m)
    out = {}
    for n in FINGERS:
        x, z = PORTS[n]
        rest = z - SEAT_D / 2 + SHEATH_OD / 2  # lying in its groove
        make = lambda y0, y1, d, zz: solid(tm.creation.cylinder(radius=d / 2, segment=[[x, y0, zz], [x, y1, zz]], sections=64))
        sheath = make(-32, STOP_Y - 0.02, SHEATH_OD, rest)
        out[n] = {
            "sheath_in_palm_mm3": round((sheath ^ palm).volume(), 4),
            **{f"sheath_in_{k}_mm3": round((sheath ^ s).volume(), 4) for k, s in around.items()},
            "clamp_squeeze_mm3": round((sheath ^ bar).volume(), 3),
            "stop_overlap_mm2": round((make(STOP_Y + 0.05, STOP_Y + 0.15, SHEATH_OD, rest) ^ palm).volume() / 0.1, 2),
            "sheath_solid_mm2": round(np.pi * (1.0 - 0.25), 2),
        }
    out["clamp_bar_in_palm_mm3"] = round((bar ^ palm).volume(), 4)
    out["adapter_in_palm_mm3"] = round((around["sheath_adapter"] ^ palm).volume(), 4)
    return out


def walls(a):
    """Plastic between the new holes and the main line's tunnel and mouth, from the cutters."""
    from digits import digit
    from hardware.wear import lips

    from .cad import link_tools
    out = {}
    for n in FINGERS:
        k, spec = a.at[n], a.h.specs[n]
        d = digit.Dims(spec.lengths, spec.widths)
        q = digit._guide_y(d, 0)[1]
        mouth = lips.loaded(d, 0, False, q, -d.line_r[0])
        trough, bore, pocket, _ = link_tools(a, n)
        body = lips.link(n, "proximal")
        # Only where there is plastic to separate them.
        reach = digit._cyl_x(0, d.R[0] - digit.DISC_INSET, -30, 30)
        near = trough.cut(reach).intersect(body)
        main = digit._rod((0, 0, -d.line_r[0]), (0, d.piv[1], -d.line_r[1]), digit.CHANNEL_D)
        out[n] = {
            "lip_slot_to_main_mouth_mm": round(near.distance(mouth), 2),
            "lip_slot_to_main_tunnel_mm": round(near.distance(main), 2),
            "tunnel_to_main_tunnel_mm": round(bore.distance(main), 2),
            "knot_pocket_to_main_tunnel_mm": round(pocket.distance(main), 2),
            "eyelet_hole_to_main_tunnel_mm": round(-(k.R - 2.0) - 0.85 - (k.eye_z + 0.6), 2),
            "knot_wall_behind_lip_mm": round(k.knot[1] - k.lip_y, 2),
        }
    return out


def bottle(a, parts):
    """Air between the bottle and the new palmar features at the grip target."""
    pose, data = a.target()
    c, w = np.array(data["center_mm"]), np.array(data["axis_down"])
    w = w / np.linalg.norm(w)
    r = data["diameter_mm"] / 2
    air = lambda p: float((np.linalg.norm(np.cross(p - c, w), axis=1) - r).min())
    T = a.h.transforms(pose)
    out = {}
    for n in FINGERS:
        line = np.concatenate([np.linspace(s, t, 40) for s, t in pairwise(a.routes(pose)[f"{n}_assist"])])
        boss = tm.load_mesh(HERE / f"stl/{n}_assist_eyelet.stl").vertices
        link = apply(T[LINKS[n][0]], dict((k, m) for k, _, _, m in parts)[f"{n}_proximal"].vertices)
        out[n] = {"line_mm": round(air(line) - 0.25, 2), "eyelet_mm": round(air(boss), 2), "link_mm": round(air(link), 2)}
    return out


def sweep(job):
    """One share of the poses. Shares are independent, so they can run side by side."""
    share, shares, steps, cache = job
    a = Assist()
    h = a.h
    paths = json.loads((ASM / "guide_paths.json").read_text())
    interfaces = {n: {**h.interfaces[n], **paths[n]} for n in paths}
    parts = merged(cache_folder(cache))
    base.mesh_items = lambda: parts
    test = Overlap()
    near, cut, gaps, stroke, count = {}, {}, {}, {}, 0
    for key, pose in list(sequence(a, steps))[share::shares]:
        test.place(h.transforms(pose))
        test.rigid(key)
        main_lines = cords.routes(h, interfaces, pose)
        test.passages(key, main_lines)
        extra = a.routes(pose)
        for name, line in extra.items():
            tubes(test, key, name, line, cut, near)
        lines_apart(key, main_lines, extra, gaps)
        for k, v in a.pulls(pose).items():
            lo, hi = stroke.get(k, (0, 0))
            stroke[k] = min(lo, v), max(hi, v)
        count += 1
    return test.errors, near, cut, gaps, stroke, count, dict(test.count)


def join(results):
    errors, near, cut, gaps, stroke = {}, {}, {}, {}, {}
    for e, n, c, g, s, *_ in results:
        for all_hits, hits in ((errors, e), (cut, c)):
            for k, v in hits.items():
                if v["volume_mm3"] > all_hits.get(k, {}).get("volume_mm3", 0):
                    all_hits[k] = v
        for line, found in n.items():
            for k, v in found.items():
                old = near.setdefault(line, {}).get(k)
                if old is None or v["air_mm"] < old["air_mm"]:
                    near[line][k] = v
        for k, v in g.items():
            gaps[k] = min(gaps.get(k, v), v, key=lambda i: i[0])
        for k, (lo, hi) in s.items():
            old = stroke.get(k, (0, 0))
            stroke[k] = min(lo, old[0]), max(hi, old[1])
    return errors, near, cut, gaps, stroke, sum(r[5] for r in results), sum((Counter(r[6]) for r in results), Counter())


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--steps", type=int, default=16)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--cache")
    args = ap.parse_args()
    a = Assist()
    with ProcessPoolExecutor(args.jobs) as pool:
        results = list(pool.map(sweep, [(i, args.jobs, args.steps, args.cache) for i in range(args.jobs)]))
    errors, near, cut, gaps, stroke, count, tally = join(results)
    parts = merged(cache_folder(args.cache))
    paths = json.loads((ASM / "guide_paths.json").read_text())
    target, _ = a.target()
    state, pull = a.state(target), a.pulls(target)
    all_poses = poses(a)
    work = virtual_work(a)
    seats = wrist(parts)
    small = sorted(((v, k) for k, v in gaps.items()), key=lambda i: i[0][0])[:10]
    report = {
        "scope": "Nominal CAD. No friction, braid stretch, print error, glove or load test.",
        "poses": count,
        "tests": dict(tally),
        "rigid_or_main_line_interference": errors,
        "assist_line_interference": cut,
        "assist_line_air_mm": {k: dict(sorted(v.items(), key=lambda i: i[1]["air_mm"])[:4]) for k, v in near.items()},
        "closest_centrelines": {"/".join(k): {"mm": round(d, 3), "at": at} for (d, at), k in small},
        "virtual_work": work,
        "stroke_from_rest_mm": {k: np.round(v, 3) for k, v in stroke.items()},
        "arms_mm": {p: {k: round(v["mcp_arm_mm"], 3) for k, v in a.state(q).items()} for p, q in all_poses.items()},
        "largest_spread_arm_mm": round(max(abs(v["spread_arm_mm"]) for q in all_poses.values() for v in a.state(q).values()), 3),
        "grip_target": {k: {"mcp_arm_mm": round(v["mcp_arm_mm"], 3), "pull_from_rest_mm": round(pull[k], 3),
                            "mcp_torque_Nmm_at_7N_before_friction": round(v["mcp_arm_mm"] * FORCE, 1)} for k, v in state.items()},
        "wrist": seats,
        "nominal_walls": walls(a),
        "closest_taut_main_line": against_taut_main(Assist(), {n: {**v, **paths[n]} for n, v in a.h.interfaces.items()}),
        "depth_below_glove_target": under_skin(a, cache_folder(args.cache)),
        "line_length_through_foam_pads_mm": foam(a),
        "bottle_air_at_target": bottle(a, parts),
    }
    write(HERE / "report.json", report)
    print(json.dumps({k: report[k] for k in ("rigid_or_main_line_interference", "assist_line_interference", "closest_centrelines",
                                           "virtual_work", "wrist", "bottle_air_at_target")}, indent=1, default=str))
    bad = [errors, cut, work["largest_arm_error_mm"] > 0.02, work["largest_drawn_length_error_mm"] > 0.02]
    bad += [v > 0.01 for n in FINGERS for k, v in seats[n].items() if k.startswith("sheath_in")]
    bad += [v["air_mm"] < -0.02 for found in near.values() for v in found.values()]
    bad += [gaps and small[0][0][0] < 1.0]
    if any(bad):
        raise SystemExit("FAILED")
    print("passed", count, "poses")


if __name__ == "__main__":
    main()
