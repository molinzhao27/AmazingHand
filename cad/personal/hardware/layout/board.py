"""Drillable shelf and board plus two removable PETG cable combs. All mm."""

import csv
from itertools import combinations
import numpy as np
import cadquery as cq
import trimesh as tm
import igl
from . import paths as P
from ..frames import write
from palm import rod

HERE = P.HERE
STL = HERE / "stl"
V = cq.Vector


def block(x, X, y, Y, z, Z):
    return cq.Solid.makeBox(float(X - x), float(Y - y), float(Z - z), V(x, y, z))


def vertical(x, y, z, Z, d):
    return cq.Solid.makeCylinder(d / 2, Z - z, V(x, y, z))


def project(part, y):
    # Print on the full back of the crossbar and both legs.
    obj = part.translate((0, -y + P.guide_t / 2, 0)).rotate((0, 0, 0), (1, 0, 0), 90)
    obj.exportStl(str(STL / f"{'rear' if y < 500 else 'front'}_comb.stl"), 0.024, 0.15)


def guide(title, y, w, bottom, top):
    lo, hi = y - P.guide_t / 2, y + P.guide_t / 2
    s = block(-w, w, lo, hi, bottom, top)
    cuts = []
    for sign in [-1, 1]:
        l, r = sorted([sign * w, sign * (w - 14)])
        # The small gusset runs along the outboard edge of the foot.
        edge = w - 2.25 if sign == 1 else -w
        tri = cq.Wire.makePolygon(
            [V(edge, hi - 0.5, 3.0), V(edge, y + 21.0, 3.0), V(edge, hi - 0.5, 30.0)],
            close=True,
        )
        s = s.fuse(
            block(l, r, lo, hi, 0, bottom + 2),
            block(l, r, lo, y + 23.0, 0, 4.5),
            cq.Solid.extrudeLinear(tri, [], V(2.25, 0, 0)),
        )
        cuts.append(vertical(sign * (w - 7), y + 14, -1, 6, 4.5))
    # Drill along the local tangent, through both faces, including the
    # incline of each sheath. Straight across would shave the return wall.
    q = P.paths([y - 0.01, y, y + 0.01], P.lift)
    slope = (q[:, 2] - q[:, 0]) / 0.02
    for pos, vec in zip(q[:, 1], slope):
        cuts.append(rod(pos - vec * 5, pos + vec * 5, P.guide_d))
    s = s.cut(*cuts).clean()
    if len(s.Solids()) != 1 or not s.isValid():
        raise ValueError(title)
    return s.Solids()[0]


def plate(name, dims, allholes, export):
    x, X, y, Y, z, Z = dims
    slots = [(a, b, d) for p, _, a, b, d in allholes if p == name]
    assert all(min(a - x, X - a, b - y, Y - b) > d for a, b, d in slots)
    assert all(
        np.linalg.norm(np.subtract(p[:2], q[:2])) > p[-1] + q[-1]
        for p, q in combinations(slots, 2)
    )
    cuts = [vertical(a, b, z - 1, Z + 1, d) for a, b, d in slots]
    s = block(*dims).cut(*cuts).clean()
    if not s.isValid() or len(s.Solids()) != 1:
        raise ValueError(name)
    if not export:
        return s.Solids()[0]
    outer = (
        cq.Workplane("XY")
        .moveTo(x, y)
        .lineTo(X, y)
        .lineTo(X, Y)
        .lineTo(x, Y)
        .close()
        .val()
    )
    wires = [outer] + [
        cq.Wire.makeCircle(d / 2, (a, b, 0), (0, 0, 1)) for a, b, d in slots
    ]
    cq.exporters.export(
        cq.Workplane("XY").newObject(wires), str(HERE / (name + ".dxf"))
    )
    return s.Solids()[0]


def assemble(export=False):
    drill = list(P.holes())
    for name, dims in (("board", P.board), ("shelf", P.shelf)):
        yield name, plate(name, dims, drill, export)
    for title, y, w, low, high in P.slides:
        yield title + "_comb", guide(title, y, w, low, high)
    for i, (x, y) in enumerate(P.posts):
        outer = vertical(x, y, 0, P.shelf[4], 10.0)
        yield (
            f"pillar_{i:02}",
            outer.cut(vertical(x, y, -1, P.plate_top, 4.5)).Solids()[0],
        )


def main():
    STL.mkdir(exist_ok=True)
    data = P.report()
    with (HERE / "holes.csv").open("w", newline="") as f:
        c = csv.writer(f, lineterminator="\n")
        c.writerow(
            [
                "part",
                "use",
                "rack_x_mm",
                "rack_y_mm",
                "from_left_mm",
                "from_motor_end_mm",
                "diameter_mm",
            ]
        )
        for kind, n, x, y, d in P.holes():
            dims = getattr(P, kind)
            c.writerow(
                [
                    kind,
                    n,
                    *[round(float(v), 3) for v in (x, y, x - dims[0], y - dims[2], d)],
                ]
            )
    asm = cq.Assembly(name="bench_supports")
    data["combs"] = {}
    for name, s in assemble(export=True):
        asm.add(s, name=name)
        if name.endswith("_comb"):
            y = next(f[1] for f in P.slides if name.startswith(f[0]))
            project(s, y)
            # Validate the printable STL, rather than the unmeshed hole axis.
            m = tm.load_mesh(STL / (name + ".stl"))
            if not m.is_volume or m.body_count != 1 or abs(m.bounds[0, 2]) > 0.001:
                raise ValueError(name)
            m.apply_transform(tm.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
            m.apply_translation([0, y - P.guide_t / 2, 0])
            q = P.paths(np.linspace(y - 5.0, y + 5.0, 201), P.lift)
            probes = q.reshape(-1, 3)
            # The bore centre is equidistant from many triangles. Use
            # winding containment independently from nearest surface.
            inside = igl.winding_number(m.vertices, m.faces, probes)
            assert np.max(np.abs(inside)) < 1e-4
            ds = np.sqrt(
                igl.point_mesh_squared_distance(probes, m.vertices, m.faces)[0]
            ).reshape(10, -1)
            step = np.linalg.norm(np.diff(q, axis=1), axis=2).max()
            g = ds.min(axis=1) - P.od / 2 - step / 2 - 0.001
            print(name, m.bounds, "air", np.round(g, 2), flush=True)
            assert g.min() > 0.5
            data["combs"][name] = dict(
                width_mm=m.extents[0],
                min_tube_air_mm=round(g.min(), 3),
                station_y_mm=y,
                through_centers_xz_mm=dict(
                    zip(P.keys, q[:, 100][:, [0, 2]].round(3).tolist())
                ),
            )
    path = HERE / "bench_supports.step"
    asm.export(str(path))
    parts = cq.importers.importStep(str(path)).solids().vals()
    assert len(parts) == 4 + len(P.posts) and all(s.isValid() for s in parts)
    data["support_solids"] = len(parts)
    data["datums"] = {
        "board": P.board,
        "shelf": P.shelf,
        "spring_shim_mm": P.springs_shim,
        "releases_y_mm": P.y_release,
        "spring_wall_y_mm": P.y_spring,
        "axis_z_mm": P.z,
    }
    write(HERE / "layout.json", data)


if __name__ == "__main__":
    main()
