"""Check rigid interference and ten tendon passages in the integrated hand.

Call python -m hardware.check after hardware.build. All dimensions in mm.
Finite samples of specified trajectories, no claim for arbitrary combinations.
"""

from itertools import combinations, pairwise
from collections import Counter
from argparse import ArgumentParser

import igl
import numpy as np
import trimesh as tm

from check_assembly import solid
from rig import NAMES, apply
from .frames import Kinematics, ASM, write
from .bridge import closest
from .build import mesh_items
from .cords import routes, length
from .parts import load_interfaces
from .poses import presets, ROUTES, route

LINE_RADIUS = 0.25
MAX_STEP = 0.12
VOLUME_EPS = 1e-3


class Interference:
    """Prune by box, then use solid boolean intersections on all close pairs.

    A cache key includes both part IDs and the relative transformation. This
    retains the press-fit and stop tests without testing a rigid group twice.
    """

    def __init__(self, parts=None):
        self.parts = list(mesh_items() if parts is None else parts)
        self.names = [p[0] for p in self.parts]
        self.kinds = [p[1] for p in self.parts]
        self.bones = [p[2] for p in self.parts]
        self.initial = [solid(p[3]) for p in self.parts]
        self.digits = [n.split("_")[0] for n in self.names]
        self.trees = []
        for _, _, _, m in self.parts:
            tree = igl.AABB()
            tree.init(m.vertices, m.faces)
            self.trees.append(tree)
        self.prev = {}
        self.count = Counter()
        self.errors = {}
        self.closest = {}
        self.worst_line = {}
        self.max_delta = 0.0
        self.min_lines = {}
        self.stroke = {}
        self.endpoints = {}

    def place(self, T):
        self.T = T
        self.inverse = np.linalg.inv(T)
        self.bodies = [s.transform(T[i][:3]) for s, i in zip(self.initial, self.bones)]
        boxes = np.array([s.bounding_box() for s in self.bodies])
        self.lo, self.hi = boxes[:, :3], boxes[:, 3:]

    def rigid(self, key, endpoint):
        self.count["poses"] += 1
        mindist = {}
        for i, (low, high) in enumerate(zip(self.lo, self.hi)):
            d = np.maximum(np.maximum(self.lo[:i] - high, low - self.hi[:i]), 0.0)
            active = np.where(np.sum(d * d, axis=1) < 100)[0]
            for j in active:
                a, b = self.digits[i], self.digits[j]
                diff = a != b and a in NAMES and b in NAMES
                if not diff and np.any(d[j] > 0):
                    continue
                A, B = self.bodies[i], self.bodies[j]
                tag = self.names[i] + "/" + self.names[j]
                relative = self.inverse[self.bones[i]] @ self.T[self.bones[j]]
                stamp = np.rint(relative * 1e7).astype(np.int64).tobytes()
                cachekey = (i, j, stamp)
                if cachekey not in self.prev:
                    gap = A.min_gap(B, 10.0) if diff else 0.0
                    hit = 0.0
                    if gap < 1.0e-5 and np.max(d[j]) < 1.0e-5:
                        self.count["rigid_booleans"] += 1
                        hit = (A ^ B).volume()
                    self.prev[cachekey] = gap, hit
                gap, hit = self.prev[cachekey]
                if hit > VOLUME_EPS:
                    self.failure(key, tag, hit)
                if diff and gap < 10.0:
                    pair = "/".join(n for n in NAMES if n in (a, b))
                    mindist[pair] = min(mindist.get(pair, 10.0), gap)
                    if gap < self.closest.get(pair, {}).get("mm", 10.0):
                        self.closest[pair] = {
                            "mm": round(gap, 5),
                            "parts": tag,
                            "at": key,
                        }
        if endpoint:
            self.endpoints[endpoint] = {k: round(v, 4) for k, v in mindist.items()}

    def failure(self, key, tag, amount):
        if tag not in self.errors:
            print("interference", key, tag, round(amount, 6), flush=True)
        if self.errors.get(tag, {}).get("volume_mm3", 0) < amount:
            self.errors[tag] = dict(at=key, volume_mm3=round(amount, 7))

    def passages(self, key, traces):
        # The distance-to-surface function is 1-Lipschitz. Nearest samples
        # are at most half a sample step from every interior point along the
        # segments. That gives a conservative lower bound on clearance.
        clouds = []
        owners = []
        keys = list(traces)
        for j, line in enumerate(traces.values()):
            for u, v in pairwise(line):
                n = max(1, int(np.ceil(np.linalg.norm(u - v) / MAX_STEP)))
                clouds.append(np.linspace(u, v, n + 1))
                owners.extend([j] * (n + 1))
        points = np.concatenate(clouds)
        owners = np.asarray(owners)
        self.count["cord_points"] += len(points)
        for i, (n, _, b, m) in enumerate(self.parts):
            mask = np.all(
                (points > self.lo[i] - 2.0) & (points < self.hi[i] + 2.0), axis=1
            )
            if not mask.any():
                continue
            xyz = apply(self.inverse[b], points[mask])
            d = (
                np.sqrt(self.trees[i].squared_distance(m.vertices, m.faces, xyz)[0])
                - LINE_RADIUS
            )
            names = owners[mask]
            for j in np.unique(names):
                c = keys[j]
                least = d[names == j].min()
                if least < self.worst_line.get(c, {}).get("sample_air_mm", 2):
                    self.worst_line[c] = dict(
                        sample_air_mm=round(least, 6),
                        bound_mm=round(least - MAX_STEP / 2, 6),
                        part=n,
                        at=key,
                    )
                if least > MAX_STEP / 2:
                    continue
                # Explicitly check the swept radius in a close passage.
                for r, (s, t) in enumerate(pairwise(traces[c])):
                    if (np.minimum(s, t) > self.hi[i] + 0.25).any() or (
                        np.maximum(s, t) < self.lo[i] - 0.25
                    ).any():
                        continue
                    if np.linalg.norm(t - s) < 1e-6:
                        continue
                    tube = solid(
                        tm.creation.cylinder(
                            radius=LINE_RADIUS, segment=[s, t], sections=24
                        )
                    )
                    self.count["cord_booleans"] += 1
                    hit = (tube ^ self.bodies[i]).volume()
                    if hit > 1.0e-4:
                        self.failure(key, f"{c}.{r}/{n}", hit)
        for a, b in combinations(keys, 2):
            name = a + "/" + b
            u, v = traces[a], traces[b]
            lim = self.min_lines.get(name, {}).get("centres_mm", 4.0)
            u0, u1 = np.minimum(u[:-1], u[1:]), np.maximum(u[:-1], u[1:])
            v0, v1 = np.minimum(v[:-1], v[1:]), np.maximum(v[:-1], v[1:])
            lower = np.maximum(u0[:, None, :] - v1, v0 - u1[:, None, :])
            for i, j in np.argwhere(np.max(lower, axis=2) < lim):
                dist = closest(u[i], u[i + 1], v[j], v[j + 1])
                if dist < lim:
                    lim = dist
                    self.min_lines[name] = dict(centres_mm=round(dist, 5), at=key)
                if dist < LINE_RADIUS * 2:
                    raise ValueError(("cords intersect", a, b, key))

    def sweep(self, h, poses, segments):
        start = routes(h, h.interfaces, h.rest)
        ref = h.pulls(h.rest)
        for label in ROUTES:
            print("Sweep", label, flush=True)
            for a, b, t, p in route(poses, label, segments):
                if self.count["poses"] and t == 0:
                    continue
                end = a if t == 0 else b if t == 1 else None
                key = end or f"{a}-{b}@{t:.4f}"
                self.place(h.transforms(p))
                self.rigid(key, end)
                traces = routes(h, h.interfaces, p)
                self.passages(key, traces)
                for n, q in h.pulls(p).items():
                    pull = length(start[n]) - length(traces[n])
                    self.max_delta = max(self.max_delta, abs(pull - (q - ref[n])))
                    low, high = self.stroke.get(n, (0, 0))
                    self.stroke[n] = min(low, pull), max(high, pull)
            print(dict(self.count), flush=True)

    def report(self):
        return {
            "scope": "Nominal geometry only. Gaps between different digits above 10 mm and cord separations above 4 mm omitted. No cloth, friction, knots or elasticity here.",
            "parts": dict(Counter(self.kinds)),
            "evaluated": dict(self.count),
            "volume_tolerance_mm3": VOLUME_EPS,
            "interferences": self.errors,
            "routes": ROUTES,
            "closest_digits": self.closest,
            "pose_digit_gaps_mm": self.endpoints,
            "tendon_diameter_mm": 2 * LINE_RADIUS,
            "sampling_mm": MAX_STEP,
            "worst_cord_to_part": self.worst_line,
            "closest_cord_pairs": dict(
                sorted(self.min_lines.items(), key=lambda p: p[1]["centres_mm"])[:10]
            ),
            "max_length_error_mm": round(self.max_delta, 6),
            "range_relative_rest_mm": {
                n: np.round(v, 4) for n, v in self.stroke.items()
            },
        }


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, default=16)
    parser.add_argument("--quick", action="store_true")
    args = parser.parse_args()
    h = Kinematics(load_interfaces())
    poses = presets(h)
    test = Interference()
    test.sweep(h, poses, 2 if args.quick else args.steps)
    report = test.report()
    print(
        "Gaps",
        report["closest_digits"],
        "\nLines",
        report["worst_cord_to_part"],
        flush=True,
    )
    if test.errors or test.max_delta > 0.05:
        raise ValueError(test.errors or test.max_delta)
    if not args.quick:
        if args.steps < 10 or set(test.endpoints) != set(poses):
            raise ValueError("incomplete sample")
        write(ASM / "interference.json", report)
