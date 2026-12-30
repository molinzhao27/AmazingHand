"""Geometry, line and fist checks of the thumb opposition hinge. About a minute.

    .venv/bin/python cad/personal/hardware/thumb/check.py [--stl DIR]
"""

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from math import cos, radians
from pathlib import Path

import igl
import manifold3d as mf
import numpy as np
import trimesh as tm

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from digits import digit  # noqa: E402
from hardware.thumb import module as M  # noqa: E402
from mechanism import dimensions  # noqa: E402
from rig import apply, rx, transform  # noqa: E402

LINE = 0.5
# Hand angles of a closed fist, inside the digit limits of 80/100/75 and 90/100/75.
FOLD = {"index": (80, 100, 60), "middle": (85, 100, 55), "ring": (88, 100, 50), "little": (85, 95, 50)}
HEEL = ((-28.5, 28.5), (0.0, 11.4), (-12.9, 12.9))  # present palm heel, before its corner radius


def mesh(shape):
    for tol, angle in ((0.02, 0.1), (0.02, 0.12), (0.012, 0.1), (0.03, 0.15)):
        v, f = shape.tessellate(tol, angle)
        xyz = np.array([p.toTuple() for p in v])
        for digits in (7, 6, 5, 4):
            m = tm.Trimesh(xyz, f, process=False)
            m.merge_vertices(digits_vertex=digits)
            m.update_faces(m.nondegenerate_faces())
            m.remove_unreferenced_vertices()
            if m.is_volume:
                return m
    raise ValueError("open mesh")


def manifold(m):
    s = mf.Manifold(mf.Mesh64(np.array(m.vertices), np.array(m.faces, dtype=np.uint64)))
    if s.status() != mf.Error.NoError:
        raise ValueError(s.status())
    return s


def overlap(a, b):
    return max((a ^ b).volume(), 0.0)


def thread(path, r):
    """Union of capsules along a line."""
    out = []
    for a, b in zip(path, path[1:]):
        out.append(manifold(mesh(M.rod(a, b, r))))
    return out


# ---------------------------------------------------------------- checks
def mechanics(part, solids):
    joint = M.frames()[0]
    fixed, moving = solids["fixed"], [solids[k] for k in part["moving"]] + [solids[k] for k in part["metal"]]
    static = [fixed, solids["hinge_pin"]]
    qs = np.arange(0, M.Q_MAX + 0.1, 2.0)
    hits, gaps = {}, []
    for q in qs:
        g = [s.transform(M.swing(q, joint)[:3]) for s in moving]
        v = sum(overlap(a, b) for a in static for b in g)
        if v > 1e-3:
            hits[float(q)] = round(v, 4)
    stops = {q: round(overlap(fixed, solids["carrier"].transform(M.swing(q, joint)[:3])), 2)
             for q in (-1.0, M.Q_MAX + 2.0)}
    # Running clearance of the tongue and ears, away from the stop faces
    mid = solids["carrier"].transform(M.swing(M.Q_MAX / 2, joint)[:3])
    # Fitted parts at rest: bolts in the socket, screw in its pilot, pin in the fork
    names, fitted = list(solids), {}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            v = overlap(solids[a], solids[b])
            if v > 1e-3:
                fitted[f"{a}/{b}"] = round(v, 3)
    return {"overlap_mm3": hits, "fitted_overlap_mm3": fitted, "past_stop_overlap_mm3": stops,
            "gap_at_half_travel_mm": round(fixed.min_gap(mid, 5), 3)}


def lines(part, solids):
    joint = M.frames()[0]
    report, qs = {}, np.linspace(0, M.Q_MAX, 65)
    for k in ("flex", "side"):
        length = np.array([np.linalg.norm(np.diff(part["paths"](q)[k], axis=0), axis=1).sum() for q in qs])
        arm = -np.gradient(length, np.radians(qs))
        report[k] = {"travel_mm": np.round(length[0] - length, 3)[[16, 32, 48, 64]].tolist(),
                     "arm_mm_min_max": [round(arm[1:-1].min(), 2), round(arm[1:-1].max(), 2)],
                     "length_change_span_mm": round(np.ptp(length), 3)}
    hits, apart = {}, 9.0
    for q in np.arange(0, M.Q_MAX + 0.1, 8.0):
        swing = M.swing(q, joint)
        solid = {"fixed": solids["fixed"], "hinge_pin": solids["hinge_pin"],
                 **{k: solids[k].transform(swing[:3]) for k in (*part["moving"], *part["metal"])}}
        lanes = {}
        for k, p in part["paths"](q).items():
            p = np.vstack([M.LANES[k], p])
            lanes[k] = thread(p, LINE / 2)
            for name, s in solid.items():
                v = sum(overlap(t, s) for t in lanes[k])
                if v > 1e-3:
                    hits[f"{k}/{name}@{q:g}"] = round(v, 3)
        apart = min([apart] + [a.min_gap(b, 9) for a in lanes["flex"] for b in lanes["side"]])
    # Present index and middle lines, straight from the wrist to their sockets
    near = {}
    for n, a, b in (("index", (-24, 11.4, -3.6), (-26.877, 72.522, -6.635)), ("middle", (-24, 11.4, 0), (-4.549, 73.759, -3.064))):
        t = thread([a, b], LINE / 2)[0]
        near[n] = round(min(t.min_gap(s.transform(M.swing(q, joint)[:3]) if m else s, 12)
                            for q in (0, M.Q_MAX / 2, M.Q_MAX) for s, m in ((solids["fixed"], 0), (solids["carrier"], 1))), 2)
    bends = {}
    for k in ("flex", "side"):
        for q in (0, M.Q_MAX):
            p = np.vstack([M.LANES[k], part["paths"](q)[k]])
            d = np.diff(np.vstack([[M.LANES[k][0], 0, M.LANES[k][2]], p]), axis=0)
            d /= np.linalg.norm(d, axis=1)[:, None]
            bends[f"{k}@{q:g}"] = round(float(np.degrees(np.arccos(np.clip((d[1:] * d[:-1]).sum(1), -1, 1))).sum()))
    report.update(line_overlap_mm3=hits, flex_to_side_mm=round(apart, 2), other_lines_gap_mm=near, total_bend_deg=bends)
    # Elastic: straight to the top of the tongue, around its rim, then along the carrier
    r, th = M.CORD_Z, radians(M.Q_MAX)
    cord = {}
    for q in (0.0, M.Q_MAX / 2, M.Q_MAX):
        turn = np.linspace(0, radians(q), 9)
        for x in (-M.CORD / 2, M.CORD / 2):
            wide = x * 2 * M.CORD_X / M.CORD
            p = [[wide, M.REAR + 1.2, r], [wide, -5, r], [x, 0, r]]
            p += [[x, r * np.sin(t), r * np.cos(t)] for t in turn[1:] if q]
            end = [x, 0, 0] + np.array([0, M.CLAMP_Y - 1.5, r]) @ M.swing(q, np.eye(4))[:3, :3].T
            for t in thread(apply(joint, np.vstack([p, end])), M.CORD / 2 - 0.05):
                for name in ("fixed", "carrier"):
                    s = solids[name] if name == "fixed" else solids[name].transform(M.swing(q, joint)[:3])
                    if (v := overlap(t, s)) > 1e-3:
                        cord[f"{name}@{q:g}"] = round(cord.get(f"{name}@{q:g}", 0) + v, 3)
    report["elastic"] = {"arm_mm": round(r, 2), "stretch_mm": round(r * th, 2),
                         "free_span_mm": round(M.CLAMP_Y - M.REAR, 1), "overlap_mm3": cord}
    return report


def skin(meshes):
    m = tm.load(ROOT / "models/rest.stl")
    out = {}
    for k, part in meshes.items():
        p = np.vstack([part.vertices, part.triangles_center])
        s = igl.signed_distance(p, m.vertices, m.faces, sign_type=igl.SIGNED_DISTANCE_TYPE_PSEUDONORMAL)[0]
        out[k] = round(float(-s.max()), 2)
    return out


def printing(meshes, joint, seat):
    """Unsupported area steeper than 45 deg, by print direction."""
    out = {}
    for k, ups in {
        "fixed": {"with palm, +Y hand": np.array([0, 1.0, 0])},
        "carrier": {f"{s}{'XYZ'[i]} seat": sg * seat[:3, i] for i in range(3) for s, sg in (("+", 1), ("-", -1))},
    }.items():
        m, rows = meshes[k], {}
        for name, up in ups.items():
            h = m.triangles_center @ up
            low = (m.vertices @ up).min()
            steep = (m.face_normals @ up < -cos(radians(45)) - 1e-3) & (h > low + 0.05)
            rows[name] = [round(float(m.area_faces[steep].sum())), round(float(m.area_faces[(m.face_normals @ up < -0.999) & (h < low + 0.05)].sum()))]
        out[k] = rows
    return out


class Hull:
    """Convex hull of a part. Encloses the part, so gaps come out on the safe side."""

    def __init__(self, m, n=900):
        self.mesh = m.convex_hull if isinstance(m, tm.Trimesh) else m
        self.points = np.vstack([self.mesh.vertices, tm.sample.sample_surface_even(self.mesh, n, seed=1)[0]])

    def transform(self, a):
        out = object.__new__(Hull)
        out.mesh = self.mesh.copy().apply_transform(np.vstack([a[:3], [0, 0, 0, 1]]))
        out.points = apply(a, self.points)
        return out

    def gap(self, other):
        d = [igl.signed_distance(p.points, m.mesh.vertices, m.mesh.faces)[0].min() for p, m in ((self, other), (other, self))]
        return float(min(d))


class Fist:
    """Core links of all digits, as solids in their own bone frames."""

    def __init__(self):
        self.d = dimensions()
        self.links = {}
        for n in ("index", "middle", "thumb"):
            d = self.d[n]
            from hardware.wear.lips import loaded
            parts = digit.build_digit(*d.parameters(), screw_side=-1, mouth=loaded)
            for j, k in enumerate(digit.names(len(d.lengths))):
                m = mesh(parts[k])
                m.vertices[:, 1] -= sum(d.lengths[:j])
                self.links[n, j] = Hull(m)

    def digit(self, n, angles, root=None):
        d = self.d[n]
        f = (d.frame if root is None else root) @ transform(rx(-angles[0]))
        out = [self.links[n, 0].transform(f[:3])]
        for j, a in enumerate(angles[1:]):
            f = f @ transform(rx(-a), [0, d.lengths[j], 0])
            out.append(self.links[n, j + 1].transform(f[:3]))
        self.tip = apply(f, [0, d.lengths[-1], 0])
        self.pad = -f[:3, 2]
        return out

    def fold(self, n, t):
        rest, end = np.array(self.d[n].rest, float), np.array(FOLD[n], float)
        end[0] += self.d[n].seat_deg
        return self.digit(n, rest + t * (end - rest))

    def gap(self, part_solids, q, mcp, ip, t):
        s = M.swing(q)
        moving = [part_solids[k].transform(s[:3]) for k in ("carrier", "base")]
        moving += self.digit("thumb", (mcp, ip), s @ self.d["thumb"].frame)
        self.thumb_tip, self.thumb_pad = self.tip, self.pad
        out = {}
        for n in ("index", "middle"):
            for j, f in enumerate(self.fold(n, t)):
                for k, m in zip(("carrier", "base", "proximal", "distal"), moving):
                    out[f"{k}/{n}{j}"] = m.gap(f)
        return out


def fist(solids):
    f = Fist()
    rest = f.d["thumb"].rest
    q, m, i = M.FIST["q"], M.FIST["mcp_bench"], M.FIST["ip"]
    g = f.gap(solids, q, m, i, 1.0)
    out = {"angles": M.FIST, "tip_mm": f.thumb_tip.round(1).tolist(), "pad_direction": f.thumb_pad.round(2).tolist(),
           "gap_mm": {n: round(min(v for k, v in g.items() if n in k), 2) for n in ("index", "middle")},
           "closest": min(g, key=g.get)}
    # Order that keeps the thumb outside: swing out, fold the fingers, then wrap the thumb.
    steps = [("swing", (u * q, *rest, 0.0)) for u in (0.0, 0.5, 1.0)]
    steps += [("fold", (q, *rest, u)) for u in (0.25, 0.5, 0.75, 1.0)]
    steps += [("wrap", (q, rest[0] + u * (m - rest[0]), rest[1] + u * (i - rest[1]), 1.0)) for u in (0.33, 0.67)]
    out["sequence_min_gap_mm"] = {f"{n} {k}": round(min(f.gap(solids, *a).values()), 2) for k, (n, a) in enumerate(steps)}
    g = f.gap(solids, 0, m, i, 1.0)
    # Weight of everything on the hinge, solid PETG and steel, in the worst orientation
    joint = M.frames()[0]
    m, c = 0.0, np.zeros(3)
    thumb = f.digit("thumb", rest, f.d["thumb"].frame)
    for s, rho in [(h.mesh, 0.7 * 1.27e-3) for h in thumb] + [(solids[k].mesh, 0.7 * 1.27e-3) for k in ("carrier", "base")]:
        m, c = m + s.volume * rho, c + s.volume * rho * s.center_mass
    away = np.linalg.norm((np.linalg.inv(joint) @ [*(c / m), 1])[1:3])
    out["moving_weight"] = {"grams_from_hulls": round(m, 1), "arm_mm": round(away, 1), "torque_Nmm": round(m * 9.81e-3 * away, 1),
                            "elastic_N_per_strand": round(m * 9.81e-3 * away / M.CORD_Z / 2, 2)}
    out["same_angles_without_swing_mm"] = round(min(g.values()), 2)
    return out


def run(job):
    part = M.build()
    shapes = {"fixed": part["fixed"], **part["moving"], **part["metal"], **part["static_metal"]}
    meshes = {k: mesh(s) for k, s in shapes.items()}
    if job == "fist":
        return fist({k: Hull(meshes[k]) for k in ("carrier", "base")})
    solids = {k: manifold(m) for k, m in meshes.items()}
    if job == "lines":
        return lines(part, solids)
    if job == "mechanics":
        return mechanics(part, solids)
    joint, axis, d = M.frames()
    return {
        "axis": np.round(axis, 4).tolist(), "pivot": part["pivot"].round(3).tolist(), "root": part["root"].round(3).tolist(),
        "limits": part["limits"], "entry": {k: v.round(3).tolist() for k, v in part["entry"].items()},
        "volume_cm3": {k: round(shapes[k].Volume() / 1000, 2) for k in ("fixed", "base", "carrier")},
        "heel_overlap_mm3": round(part["fixed"].intersect(M.box(*HEEL)).Volume(), 2),
        "depth_below_rest_skin_mm": skin(meshes),
        "print_overhang_and_bed_mm2": printing(meshes, joint, d.frame),
    }


def passed(r):
    lines_, mech, f = r["lines"], r["mechanics"], r.get("fist")
    ok = not (lines_["line_overlap_mm3"] or lines_["elastic"]["overlap_mm3"] or mech["overlap_mm3"] or mech["fitted_overlap_mm3"])
    ok &= min(mech["past_stop_overlap_mm3"].values()) > 0.1 and min(r["part"]["depth_below_rest_skin_mm"].values()) > 0.4
    return ok and (not f or min(*f["gap_mm"].values(), *f["sequence_min_gap_mm"].values()) > 0)


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("--stl", type=Path, help="write the carrier and base in print orientation")
    a.add_argument("--no-fist", action="store_true")
    args = a.parse_args()
    jobs = ["part", "mechanics", "lines"] + ["fist"] * (not args.no_fist)
    with ProcessPoolExecutor(len(jobs)) as pool:
        report = dict(zip(jobs, pool.map(run, jobs)))
    print(json.dumps(report, indent=1))
    if args.stl:
        args.stl.mkdir(parents=True, exist_ok=True)
        part, seat = M.build(), M.frames()[2].frame
        down = transform(rx(-90)) @ np.linalg.inv(seat)  # socket mouth on the bed
        for k in ("carrier", "base"):
            m = mesh(part["moving"][k]).apply_transform(down if k == "carrier" else np.linalg.inv(seat))
            m.apply_translation([0, 0, -m.bounds[0, 2]])
            m.export(args.stl / f"thumb_{k}.stl")
    if not passed(report):
        sys.exit("Check failed")


if __name__ == "__main__":
    main()
