"""Fit-and-finish regression checks for the palm frame. Builds in memory, writes nothing.

Usage: python check_palm.py (about 30 s). Glove gaps are against the committed models/rest.stl.
"""

import cadquery as cq
import numpy as np
import trimesh as tm

from digits import digit
from mechanism import dimensions
from palm import LIP_CHAMFER, SOCKET_LIP, SOCKET_REAR
from palm import bolt_set, box, loc, rod, skeleton, socket_dims, span
from rig import HERE

CORD_D = 0.65
CORD_AIR = 0.75  # least cord to frame gap
RIM_MIN = 0.85  # two 0.4 mm lines
GLOVE_MIN = 0.95  # thumb fasteners to the rest surface
GAUGE_D = {"key": 1.7, "driver": 5.6}  # straight tool access to a head and a nut


def volume(a, b):
    return a.intersect(b).Volume()


def mesh(shape):
    vs, fs = shape.tessellate(0.02, 0.1)
    m = tm.Trimesh([v.toTuple() for v in vs], fs, process=False)
    m.merge_vertices()
    m.update_faces(m.nondegenerate_faces())
    return m


def local(d, shape):
    return shape.moved(loc(d.frame).inverse)


def main():
    specs = dimensions()
    palm = skeleton(specs)
    skin = tm.load(HERE / "models/rest.stl")
    failures = []

    def check(ok, label, value):
        print("ok  " if ok else "FAIL", label, value)
        if not ok:
            failures.append(label)

    m = mesh(palm)
    check(
        palm.isValid() and m.is_volume and m.body_count == 1,
        "palm is one watertight solid",
        f"{palm.Volume() / 1000:.3f} cm3",
    )

    for n, d in specs.items():
        s = span(d)
        gaps = [rod(a, b, CORD_D).distance(palm) for a, b in zip(s, s[1:])]
        check(min(gaps) >= CORD_AIR, f"{n} cord air, mm", np.round(gaps, 3))

        here = local(d, palm)
        i, w, h, _ = socket_dims(d)
        parts = digit.build_digit(*d.parameters())
        base = parts["base"]
        check(volume(base, here) < 1e-4, f"{n} base seated, overlap mm3", 0.0)
        # Slide the base in from the front, the way it is assembled.
        drag = max(
            volume(base.moved(cq.Location((0, y, 0))), here) for y in (1, 3, 6, 9)
        )
        check(drag < 1e-4, f"{n} base slides in, overlap mm3", round(drag, 4))

        # Wall between the pocket and the outside, at the lip and behind the bevel.
        (x0, x1), (z0, z1) = i["tab_box_x"], i["tab_box_z"]
        top, side = 0.15 + h / 2, w / 2
        walls = side - x1 - 0.2, top - z1 - 0.2, z0 - 0.2 - (0.15 - h / 2)
        check(
            min(walls) - LIP_CHAMFER[1] >= RIM_MIN,
            f"{n} lip rim, mm",
            np.round(np.subtract(walls, LIP_CHAMFER[1]), 3),
        )
        lost = 0.0
        for y in (SOCKET_LIP - 0.02, SOCKET_LIP - LIP_CHAMFER[0] - 0.02, -12, -15):
            c = LIP_CHAMFER[1] if y > SOCKET_LIP - LIP_CHAMFER[0] else 0
            for x, z, dx, dz in [
                (0, (z1 + 0.2 + top - c) / 2, 4.6, top - c - z1 - 0.24),
                (
                    0,
                    (z0 - 0.2 + 0.15 - h / 2 + c) / 2,
                    4.6,
                    z0 - 0.24 - (0.15 - h / 2) - c,
                ),
                (side - (side - x1 - 0.2 + c) / 2, 0, side - x1 - 0.24 - c, 5),
                (-side + (side - x1 - 0.2 + c) / 2, 0, side - x1 - 0.24 - c, 5),
            ]:
                if y == -15 and z > 5:
                    continue  # the open elastic slot
                probe = box(x, y, z, dx, 0.02, dz)
                lost += probe.Volume() - volume(probe, here)
        check(lost < 1e-4, f"{n} socket walls are solid, missing mm3", round(lost, 5))

        hardware = {k: local(d, v) for k, v in bolt_set(d).items()}
        hit = max(volume(v, q) for v in hardware.values() for q in (here, base))
        check(hit < 1e-4, f"{n} fasteners clear, overlap mm3", round(hit, 5))
        for j, (x, y) in enumerate(i["bolt_xy"]):
            back = hardware[f"bolt{j}"].Center().z > hardware[f"nut{j}"].Center().z
            check(
                back == (n == "thumb" and j == 0),
                f"{n} screw {j} head side",
                "dorsal" if back else "palmar",
            )
            # Tools come straight in on the screw axis.
            up = {"key": 1 if back else -1, "driver": -1 if back else 1}
            for tool, sign in up.items():
                start = 0.15 + sign * (h / 2 + 0.01)
                gauge = rod((x, y, start), (x, y, start + sign * 25), GAUGE_D[tool])
                blocked = volume(gauge, here)
                check(
                    blocked < 1e-4,
                    f"{n} screw {j} {tool} access, mm3",
                    round(blocked, 4),
                )

    d = specs["thumb"]
    for k, v in bolt_set(d).items():
        points = [p.toTuple() for p in v.tessellate(0.02, 0.1)[0]]
        gap = tm.proximity.signed_distance(skin, points).min()
        check(gap >= GLOVE_MIN, f"thumb {k} to glove, mm", round(float(gap), 3))
    if failures:
        raise SystemExit(f"{len(failures)} failed: " + "; ".join(failures))


if __name__ == "__main__":
    main()
