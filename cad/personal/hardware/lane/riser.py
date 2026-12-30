"""One housing at the actual index or middle cable station. mm, no motor.
Run python -m hardware.lane.riser from cad/personal.
"""

import csv
import hashlib
from itertools import combinations
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh as tm

from hardware.layout import paths as P
from hardware.layout.board import vertical
from hardware.frames import write
from hardware.release import release as R

HERE = Path(__file__).resolve().parent
CHANNELS = ("index_flex", "middle_flex")
DECK = P.plate_top
UNDERSIDE = DECK - 4
LEFT, RIGHT = -186.0, -100.0
NEAR, FAR = 181.0, 332.0
RIB = 2.4
ANCHORS = [(x, y) for x, y in P.posts if x < 0 and y > NEAR]
X = {k: P.rack["ports"][k]["xyz"][0] for k in CHANNELS}
MOUNTS = {
    k: [(round(x + dx, 3), P.y_release + dy) for dx, dy in R.SCREW_XY["mount"]]
    for k, x in X.items()
}


def rounded(x, X, y, Y, z, Z, r):
    return cq.Workplane(obj=R.box(x, X, y, Y, z, Z)).edges("|Z").fillet(r).val()


def riser():
    """Flat top goes on the bed. Pierced deck, two edge beams and four feet."""
    top = rounded(LEFT, RIGHT, NEAR, FAR, UNDERSIDE, DECK, 6.0)
    # Keep a continuous land under all four nut pockets in both placements.
    top = top.cut(rounded(-172, -114, 210, 304, UNDERSIDE - 1, DECK + 1, 7))
    ribs = []
    for x, y in ANCHORS:
        ribs.append(vertical(x, y, 0, UNDERSIDE + 1, 15.0))
        side = 1 if y < 250 else -1
        edge = y - 5 * side
        for a, b in ((edge, edge + side * 1), (y + 2 * side, y + 3 * side)):
            lo, hi = sorted([a, b])
            ribs.append(
                R.box(x, RIGHT - 2, lo - 0.7, hi + 0.7, UNDERSIDE - 14, UNDERSIDE + 1)
            )
        ribs.append(R.box(RIGHT - 4.4, RIGHT - 2, y - 6.7, y + 6.7, 0, UNDERSIDE + 1))
        ribs.append(
            R.box(RIGHT - 20, RIGHT - 2, edge - 1.2, edge + 1.2, 0, UNDERSIDE + 1)
        )
    for x in (-179.0, RIGHT - 4.4):
        ribs.append(R.box(x, x + RIB, 190, 323, UNDERSIDE - 13, UNDERSIDE + 1))
    clear = [vertical(x, y, -1, DECK + 1, 4.5) for x, y in ANCHORS]
    clear.extend(
        vertical(x, y, -1, DECK + 1, 3.4) for pair in MOUNTS.values() for x, y in pair
    )
    return R.one(top.fuse(*ribs).cut(*clear))


def board_patch():
    # Actual corner around the two existing pillar bores, no extra drilling.
    return R.box(-200, -94, 165, 345, -12, 0).cut(
        *[vertical(x, y, -13, 1, 4.5) for x, y in ANCHORS]
    )


def board_fasteners():
    """4 mm shanks with button head envelope. Washers under 12 mm board."""
    for i, (x, y) in enumerate(ANCHORS):
        yield (
            f"m4_{i}",
            vertical(x, y, DECK - 65, DECK, 4).fuse(
                vertical(x, y, DECK, DECK + 2.3, 8)
            ),
        )
        yield (
            f"washer_{i}",
            vertical(x, y, -12.8, -12, 9.0).cut(vertical(x, y, -13, -11, 4.3)),
        )
        yield (
            f"nut_{i}",
            R.hexagon(x, y, -16, -12.8, 7.0).cut(vertical(x, y, -17, -12, 4.0)),
        )


def housing(key):
    for name, part in R.assembly(R.Y_REST, R.Y_REST, marks=False).items():
        if name in ("base", "lid") or name.startswith(
            ("seat_", "lid_m3_", "mount_m3_", "lid_nut_")
        ):
            yield name, part.translate((X[key], P.y_release, DECK))
    for i, (x, y) in enumerate(MOUNTS[key]):
        yield (
            f"nut_m3_{i}",
            R.hexagon(x, y, UNDERSIDE - 2.4, UNDERSIDE, 5.5).cut(
                vertical(x, y, 0, DECK, 3.0)
            ),
        )


def check_drawing():
    with (P.HERE / "holes.csv").open(newline="") as f:
        holes = list(csv.DictReader(f))
    expected = {
        (
            r["part"],
            float(r["rack_x_mm"]),
            float(r["rack_y_mm"]),
            float(r["diameter_mm"]),
        )
        for r in holes
    }
    assert len(ANCHORS) == 2
    for x, y in ANCHORS:
        assert ("board", x, y, 4.5) in expected
    for pair in MOUNTS.values():
        for x, y in pair:
            assert ("shelf", x, y, 3.4) in expected


def collisions(parts):
    count = 0
    for (a, p), (b, q) in combinations(parts.items(), 2):
        A, B = p.BoundingBox(), q.BoundingBox()
        if any(
            max(getattr(A, d + "min"), getattr(B, d + "min"))
            >= min(getattr(A, d + "max"), getattr(B, d + "max")) - 1.0e-6
            for d in "xyz"
        ):
            continue
        count += 1
        contact = p.intersect(q).Volume()
        if contact > 1.0e-5:
            raise ValueError((a, b, contact))
    return count


def check(s, key):
    """Assemble in either location, check tool paths before attaching to the board."""
    parts = {
        "board_cutaway": board_patch(),
        "riser": s,
        **dict(housing(key)),
        **dict(board_fasteners()),
    }
    # M3 nut driver from underneath, release before the riser goes on the board.
    socket_gap = min(
        s.distance(vertical(x, y, -1, UNDERSIDE - 0.1, 10)) for x, y in MOUNTS[key]
    )
    for x, y in MOUNTS[key]:
        assert not s.intersect(vertical(x, y, -1, UNDERSIDE - 0.1, 10)).Solids(), (x, y)
    for x, y in ANCHORS:
        assert not s.intersect(vertical(x, y, -1, DECK + 1, 4.45)).Solids()
        for part in parts.values():
            assert (
                part.intersect(vertical(x, y, DECK + 3, DECK + 80, 10)).Volume()
                < 1.0e-6
            )
    # Check an actual line in both slots, including the drive entry without tubing.
    x = X[key]
    axis = DECK + R.AXIS_Z
    assert abs(axis - P.z) < 1.0e-6
    run = R.cyl((x, P.y_release - 80, axis), (0, 1, 0), R.LINE_D / 2, R.LEN + 90)
    air = min(run.distance(p) for p in parts.values())
    assert air > 0.19 and socket_gap > 0.09, (air, socket_gap)
    # A shifted line must hit the throat. This detects a missing or misplaced obstacle.
    assert run.translate((0.4, 0, 0)).intersect(parts["base"]).Volume() > 0.01
    assert abs((parts["mount_m3_0"].BoundingBox().zmin - UNDERSIDE) + 3.8) < 1.0e-5
    assert 20 - R.MOUNT_SEAT - (DECK - UNDERSIDE) - 2.4 >= 1.0
    assert DECK + 12 + 0.8 + 3.2 + 2 < 65
    jobs = collisions(parts)
    start = np.array([x, P.y1, P.z])
    path = P.paths([P.y1, P.y1 + 1], P.lift)[P.keys.index(key)]
    assert np.allclose(path, [start, start + [0, 1, 0]])
    for x, y in R.SCREW_XY["lid"]:
        cx, cy = X[key] + x, P.y_release + y
        assert s.intersect(vertical(cx, cy, DECK - 0.5, DECK, 5.3)).Volume() > 10.99
    return parts, dict(
        at_mm=start,
        close_pairs=jobs,
        parts=len(parts),
        min_line_air_mm=round(air, 3),
        socket_diameter_mm=10.0,
        nut_land_mm=4.0,
        mount_projection_mm=round(20 - R.MOUNT_SEAT - 4 - 2.4, 2),
    )


def main():
    check_drawing()
    s = riser()
    (HERE / "stl").mkdir(exist_ok=True)
    meshpath = HERE / "stl/lane_riser.stl"
    bed = s.rotate((0, 0, 0), (0, 1, 0), 180).translate(
        ((LEFT + RIGHT) / 2, -(NEAR + FAR) / 2, DECK)
    )
    bed.exportStl(str(meshpath), 0.02, 0.12)
    m = tm.load(meshpath)
    assert (
        m.is_volume
        and m.body_count == 1
        and abs(m.bounds[0, 2]) < 1.0e-5
        and abs(m.volume / s.Volume() - 1) < 0.001
    )
    result = {}
    for key in CHANNELS:
        parts, info = check(s, key)
        asm = cq.Assembly(name=key)
        for name, part in parts.items():
            asm.add(part, name=name)
        path = HERE / (key + ".step")
        asm.export(str(path))
        solids = cq.importers.importStep(str(path)).solids().vals()
        assert len(solids) == len(parts) and all(q.isValid() for q in solids)
        result[key] = info
        print(key, info, flush=True)
    write(
        HERE / "fixture.json",
        dict(
            scope="Empty housing on temporary riser. One line. Unpowered geometry only. Lid engraving omitted in STEP.",
            units="mm",
            top_z=DECK,
            anchors=ANCHORS,
            holes=MOUNTS,
            channels=result,
            board_fastener_projection_mm=65 - DECK - 12 - 0.8 - 3.2,
            stl_sha256=hashlib.sha256(meshpath.read_bytes()).hexdigest(),
            size_mm=m.extents,
        ),
    )


if __name__ == "__main__":
    main()
