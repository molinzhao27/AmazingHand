"""Ten open cable paths. Includes the nominal flexor through each finger.
The elastics, knots and contact patches are not rigid bodies.
"""

import itertools

import numpy as np
import trimesh as tm

from digits import digit
from rig import apply, rx

from .bridge import heel_lines
from .frames import LINKS


def path_at(interface, command, channel):
    """Interpolate the guide samples produced by the carrier generator."""
    grid = np.array(interface["pull_mm"])[:, 0]
    query = np.clip(float(command), grid[0], grid[-1])
    i = min(len(grid) - 2, max(0, np.searchsorted(grid, query) - 1))
    t = (query - grid[i]) / (grid[i + 1] - grid[i])
    p, q = [np.asarray(interface["paths"][index][channel]) for index in (i, i + 1)]
    if p.shape != q.shape:
        raise ValueError("Provide a consistent sampling of moving pulley arcs")
    return p * (1.0 - t) + t * q


def finger_path(h, n, pose, world):
    """From the fork-side flexor guide to the terminal stopper pocket."""
    spec = h.specs[n]
    d = digit.Dims(spec.lengths, spec.widths)
    output = []
    for j, (bone, angle) in enumerate(zip(LINKS[n], pose[n][1:], strict=True)):
        parent = world[bone].copy()
        parent[:3, :3] = world[bone, :3, :3] @ rx(angle)
        for yz in digit.flexor_guides(d, j, angle):
            output.append(apply(parent, [0, *yz]))
    output.append(output[-1] + digit.STOPPER_Y * world[bone, :3, 1])
    return np.asarray(output)


def routes(h, interfaces, pose):
    """Continuity at the wrist and at the carrier is by a common world point."""
    h.validate(pose)
    world = h.world(pose)
    result = {}
    for key, approach in heel_lines(interfaces).items():
        n, kind = key.split("_")
        section = path_at(interfaces[n], pose[n][0], kind)
        assert np.linalg.norm(approach[-1] - section[0]) < 0.02
        segments = [approach[:-1], section]
        if kind == "flex":
            tail = finger_path(h, n, pose, world)
            if np.linalg.norm(tail[0] - section[-1]) < 0.05:
                tail = tail[1:]
            segments.append(tail)
        result[key] = np.concatenate(segments)
    return result


def tube(points, diameter=0.50):
    """Small cylinders with ball ends for visualizing the exposed spans."""
    sections = []
    for a, b in itertools.pairwise(points):
        if np.linalg.norm(b - a) < 1.0e-6:
            continue
        sections.append(
            tm.creation.cylinder(radius=diameter / 2, segment=[a, b], sections=12)
        )
    for p in points[1:-1]:
        sections.append(
            tm.creation.icosphere(
                subdivisions=1, radius=diameter / 2
            ).apply_translation(p)
        )
    return tm.util.concatenate(sections)


def length(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def self_check(h):
    """Independently compare measured change on the routed curves to FK."""
    from .poses import presets

    for label, pose in presets(h).items():
        paths = routes(h, h.interfaces, pose)
        ref = routes(h, h.interfaces, h.rest)
        want = h.pulls(pose)
        rest = h.pulls(h.rest)
        error = {
            k: length(ref[k]) - length(paths[k]) - want[k] + rest[k] for k in paths
        }
        print(
            label,
            "largest route mismatch, mm",
            round(max(abs(x) for x in error.values()), 5),
        )
        if max(abs(x) for x in error.values()) > 0.05:
            raise ValueError(f"Check moving guide match for {label}, {error}")


if __name__ == "__main__":
    from .frames import Kinematics
    from .parts import load_interfaces

    self_check(Kinematics(load_interfaces()))
