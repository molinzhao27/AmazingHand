"""Line clearance in the assembled kit. Distances in mm, angles in deg.

Use measured guide arcs even for the half-degree seated lock. Test contact
on the guide separately from interference with any other part. Physical
tangency at a guide does not give a manufacturing allowance.
"""

import argparse
import json
from itertools import combinations, pairwise
from pathlib import Path

import igl
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from ...assist.geometry import FINGERS, Assist
from ...check import LINE_RADIUS, Interference
from ...frames import LINKS, write
from ...wear import paths
from ..distal import route
from ..sim.model import DIGITS, TARGET
from .assembly import BUILD, STOP_MARGIN, make, trajectory
from .threading import refine

PITCH = 0.12


def pose_at(pose, locked):
    if not locked:
        return pose
    q = {n: x.copy() for n, x in pose.items()}
    for n in FINGERS:
        if q[n][0] != 0:
            raise ValueError("locked spread")
        q[n][0] = -STOP_MARGIN
    return q


def solve(h, a, pose):
    """Use the actual seated stops without clipping to the actuator range."""
    t = h.world(pose) @ h.neutral_inv
    paths_by_key = {}
    for n in DIGITS:
        for mode, rr in [
            ("flex", route.rims(n)),
            ("side", paths.rounded(h, n + "_side")),
        ]:
            c = np.array([paths.apply(t[r.bone], r.center) for r in rr])
            axes = np.array([t[r.bone, :3, :3] @ r.axis for r in rr])
            room = np.array([max(0.0, r.radius - LINE_RADIUS) for r in rr])
            paths_by_key[n + "_" + mode] = paths.taut(c, axes, room)[0]
        if n in FINGERS:
            paths_by_key[n + "_assist"] = a._line(n, pose)[0]
    return t, paths_by_key


def cloud(line, step=PITCH):
    return np.concatenate(
        [
            np.linspace(u, v, 1 + max(1, int(np.ceil(np.linalg.norm(v - u) / step))))
            for u, v in pairwise(line)
        ]
    )


def record(table, name, gap, key, where):
    if name not in table or gap < table[name]["mm"]:
        table[name] = {"mm": round(float(gap), 6), "at": key, "xyz": np.round(where, 3)}


def scan(e, clouds, report, key):
    names = list(clouds)
    trees = {n: cKDTree(q) for n, q in clouds.items()}
    for s, d in combinations(names, 2):
        a, b = clouds[s], clouds[d]
        # Use box lower bound to reject pairs more than 5 mm apart.
        if np.maximum(a.min(0) - b.max(0), b.min(0) - a.max(0)).max() > 5:
            continue
        distances, _ = trees[d].query(a, distance_upper_bound=5.0)
        i = distances.argmin()
        if np.isfinite(distances[i]):
            record(
                report["line_pairs"],
                s + "/" + d,
                distances[i] - 2 * LINE_RADIUS - PITCH,
                key,
                a[i],
            )
    for i, (part, group, b, mesh) in enumerate(e.parts):
        lo, hi = e.lo[i] - 2, e.hi[i] + 2
        for n in names:
            q = clouds[n]
            pts = q[((q > lo) & (q < hi)).all(axis=1)]
            if not len(pts):
                continue
            local = paths.apply(e.inverse[b], pts)
            sq = e.trees[i].squared_distance(mesh.vertices, mesh.faces, local)[0]
            j = int(np.argmin(sq))
            if sq[j] > 4:
                continue
            gap = np.sqrt(sq[j]) - LINE_RADIUS
            record(report["nearest"], n + "/" + part, gap, key, pts[j])


def outside(e, lines):
    """A tube entirely inside a closed solid can pass unsigned distances.

    Reject such a start by winding number. For a continuous polyline the
    remaining samples and half-pitch bound then rule out a boundary crossing.
    """
    starts = np.array([p[0] for p in lines.values()])
    for i, (part, _, bone, mesh) in enumerate(e.parts):
        hit = ((starts >= e.lo[i]) & (starts <= e.hi[i])).all(axis=1)
        if np.any(hit):
            local = paths.apply(e.inverse[bone], starts[hit])
            count = igl.winding_number(mesh.vertices, mesh.faces, local)
            if not np.isfinite(count).all() or np.abs(count).max() >= 0.5:
                raise ValueError(("line begins inside solid", part))


def hold_samples():
    here = Path(__file__).resolve().parent
    poses = json.loads((here / "loaded.json").read_text())["angles_deg"]
    trace = np.loadtxt(here.parent / "study/nominal.csv", delimiter=",", skiprows=1)
    for time, angles in poses.items():
        sample = trace[np.argmin(np.abs(trace[:, 0] - float(time)))]
        assert abs(sample[0] - float(time)) < 0.0002
        yield time, {n: np.array(a) for n, a in angles.items()}, sample[5:12]


def survey(steps, locked, loaded=False):
    h = route.kin()
    a = Assist(h)
    parts = make(locked)
    e = Interference([(n, *fields) for n, fields in parts.items()])
    report = {
        "locked": locked,
        "loaded": loaded,
        "bottle": {},
        "outside_starts": 0,
        "positions": 0,
        "pitch_mm": PITCH,
        "nearest": {},
        "path_corrections": {},
        "misses": [],
        "line_pairs": {},
        "lengths": {},
    }
    checks = (
        hold_samples()
        if loaded
        else ((k, pose_at(p, locked), None) for k, p in trajectory(steps, locked))
    )
    for key, pose, bottle in checks:
        t, lines = solve(h, a, pose)
        assert len(lines) == 14 and all(np.isfinite(p).all() for p in lines.values())
        e.place(t)
        outside(e, lines)
        report["outside_starts"] += len(lines)
        # The analytic model puts the assist knot on a tangent. Sample the
        # available threading path 0.04 mm nearer the centre of the bore.
        corrections = {}
        adjusted = {}
        for n, p in lines.items():
            if n.endswith("_assist"):
                link = LINKS[n.split("_")[0]][0]
                p = p.copy()
                p[-1] += 0.04 * (t[link] @ h.neutral[link])[:3, 2]
            adjusted[n], c = refine(e, p, range(len(e.parts)))
            corrections[n] = c
            if not c["passes"]:
                report["misses"].append([key, n])
        report["path_corrections"][key] = corrections
        clouds = {n: cloud(p) for n, p in adjusted.items()}
        scan(e, clouds, report, key)
        if bottle is not None:
            axis = Rotation.from_quat(bottle[3:], scalar_first=True).as_matrix()[:, 2]
            for n, pts in clouds.items():
                delta = pts - bottle[:3]
                d = np.linalg.norm(np.cross(delta, axis), axis=1)
                i = d.argmin()
                record(
                    report["bottle"],
                    n,
                    d[i] - 0.5 * TARGET["diameter_mm"] - LINE_RADIUS - 0.5 * PITCH,
                    key,
                    pts[i],
                )
        report["positions"] += 1
        report["lengths"][key] = {
            n: round(np.linalg.norm(np.diff(p, axis=0), axis=1).sum(), 4)
            for n, p in lines.items()
        }
    for n in ["line_pairs", "nearest"]:
        report[n] = dict(sorted(report[n].items(), key=lambda v: v[1]["mm"]))
        print(
            "locked" if locked else "free",
            report["positions"],
            n,
            [(k, x["mm"]) for k, x in list(report[n].items())[:5]],
            flush=True,
        )
    return report


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", default=8, type=int)
    args = ap.parse_args()
    for name in ("free", "seated", "loaded"):
        r = survey(args.steps, name != "free", name == "loaded")
        write(BUILD / (name + "_lines.json"), r)
        if r["misses"] or any(
            q["mm"] < 0 for k in ["line_pairs", "bottle"] for q in r[k].values()
        ):
            raise ValueError(("no passage demonstrated", r["misses"]))


if __name__ == "__main__":
    main()
