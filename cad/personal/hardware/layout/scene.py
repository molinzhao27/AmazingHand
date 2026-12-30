"""Join the measured CAD datasets in millimetres and export the bench at rest.

Run after layout.board, hardware.build and hardware.viewer.pack. The studio
adds its own moving hand, so only the remote equipment goes in remote.bin.
"""

from collections import defaultdict
import hashlib, json
from math import pi
import numpy as np
import trimesh as tm
import cadquery as cq
from . import paths as P
from . import board as B
from ..release import release as R
from ..splay import module as S
from ..viewer.pack import mount, PACK
from ..build import mesh_items
from ..frames import write

# The colour bands are line identifiers in the illustration. The outside
# glove and liner are white. Everything is in the rack frame with Z up.
COLORS = dict(
    link="EEEFE7",
    pin="ACBABC",
    head="ACBABC",
    steel="A1AFB1",
    stand="4B5E5F",
    frame="396967",
    carrier="76A59F",
    wrist="32474A",
    servo="293839",
    rail="36494B",
    mould="E8E7DE",
    shell="B9CAC8",
    board="D4D8D4",
    aluminum="A1ADAD",
    foot="263238",
    flex="E56623",
    side="139CA3",
    marker="F59432",
    spring="CFB788",
    tube="476360",
    circuit="275251",
    cap="788A89",
    screw="687978",
)
RACK = dict(
    frame="rail",
    bar="cap",
    cover="mould",
    screw="steel",
    metal="steel",
    keeper="cap",
    spool_flex="flex",
    spool_side="side",
    sheet="shell",
    horn="steel",
    slider="shell",
    servo="servo",
    board="circuit",
    sheath="tube",
    line="flex",
)
SPLIT = {n: v["range_mm"] for n,v in P.read("wear/travel.json")["lines"].items()}
ORIGIN = np.array([0.0, P.y_wrist, P.axis])


def tri(s):
    v, f = s.tessellate(0.035, 0.22)
    return tm.Trimesh([q.toTuple() for q in v], f, process=True)


def rod(a, b, r, facets=16):
    return tm.creation.cylinder(r, segment=np.array([a, b]), sections=facets)


def tube(path, r, sides=12):
    """Parallel sections, with flat caps. Axes are never parallel to X."""
    path = np.asarray(path)
    n = len(path)
    t = np.gradient(path, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    axis = np.eye(3)[np.argmin(np.abs(t).max(axis=0))]
    x = np.cross(t, axis)
    x /= np.linalg.norm(x, axis=1)[:, None]
    y = np.cross(t, x)
    a = np.arange(sides) * 2 * pi / sides
    v = path[:, None] + r * (
        x[:, None] * np.cos(a)[:, None] + y[:, None] * np.sin(a)[:, None]
    )
    i = np.arange((n - 1) * sides)
    j = i + 1 - ((i + 1) % sides == 0) * sides
    f = np.vstack([np.c_[i, j, j + sides], np.c_[i, j + sides, i + sides]])
    end = (n - 1) * sides
    cap = np.asarray([[0, i, i + 1] for i in range(1, sides - 1)])
    return tm.Trimesh(
        v.reshape(-1, 3), np.vstack([f, cap[:, ::-1], cap + end]), process=False
    )


def fixtures():
    for n, s in B.assemble():
        finish = (
            "aluminum"
            if n == "shelf"
            else "steel"
            if n.startswith("pillar")
            else "frame"
            if n.endswith("comb")
            else "board"
        )
        yield n, finish, tri(s)
    for i, (layer, n, x, y, d) in enumerate(P.holes()):
        if layer == "shelf" and n == "pillar":
            continue
        if layer == "shelf":
            # The ends of the M3s are already included in the module models.
            z = P.shelf[4]
            nut = S.hexagon(5.5, 2.4, 3.0).translate((x, y, z - 2.4))
            yield f"nut_{i}", "steel", tri(nut)
            continue
        height = {"rack": 4.0, "stand": 6.0, "pillar": P.plate_top}.get(n, 4.5)
        length = 65 if n == "pillar" else 25
        a = np.array([x, y, height])
        shaft = rod(a - [0, 0, length], a, 1.95)
        head = rod(a, a + [0, 0, 2.2], 3.8, 24)
        washer = rod([x, y, -12.8], [x, y, -12.0], 4.5, 24)
        nut = rod([x, y, -16.0], [x, y, -12.8], 4.0, 6)
        yield (
            f"board_bolt_{i}",
            "screw",
            tm.util.concatenate([head, shaft, nut, washer]),
        )
    for i, x in enumerate([-150, 150]):
        for j, y in enumerate([-30, 355, 740]):
            yield f"foot_{i}_{j}", "foot", rod([x, y, -27], [x, y, -12], 13, 32)
    for c, a in zip(P.keys, P.x):
        if c in P.splay:
            # Full-width shim. Clearance for the two mounting fasteners.
            z = P.plate_top
            y = P.y_spring
            s = B.block(
                a - 11,
                a + 11,
                y - S.CHANNEL - S.BACK,
                y + S.FRONT,
                z,
                z + P.springs_shim,
            )
            yield (
                f"shim_{c}",
                "aluminum",
                tri(
                    s.cut(*[B.vertical(a, y + m, z - 1, z + 1, 3.4) for m in S.MOUNT_Y])
                ),
            )


def equipment():
    sc = tm.load_scene(P.HW / "desk/rack.glb", process=False)
    for n, m in sc.geometry.items():
        k = n.rsplit("_", 1)[-1]
        c = next((c for c in P.keys if n.startswith(c + "_")), "")
        tone = RACK.get(k, "screw")
        if n == "tray":
            tone = "rail"
        if n == "bus_adapter":
            tone = "circuit"
        if "keeper" in n:
            tone = "cap"
        if n.endswith(("_spool", "_line")):
            tone = c.split("_")[1]
        yield (
            n,
            tone,
            m.copy().apply_scale(1000),
            c,
            "spool" if n.endswith(("_spool", "_horn", "_horn_screws")) else "",
        )
    for n, t, m in fixtures():
        yield n, t, m, "", ""
    box = R.assembly(R.Y_REST, R.Y_REST, marks=False)
    brake = {n: tri(s) for n, s in box.items()}
    taper = S.assembly()
    spring = {n: tri(s) for n, s in taper.items() if n != "spring"}
    bb = taper["spring"].BoundingBox()
    # Illustrative helix within the catalogue OD and compressed length.
    L = S.SPRING
    ang = np.linspace(0, 2 * pi * 10, 241)
    rr = (L["od"] - L["wire"]) / 2
    s = np.column_stack(
        [
            rr * np.cos(ang),
            np.linspace(bb.ymin + 0.33, bb.ymax - 0.33, len(ang)),
            rr * np.sin(ang),
        ]
    )
    spring["spring"] = tube(s, 0.33)
    for a, c in zip(P.x, P.keys):
        k = c.split("_")[1]
        # Negative motion from rest is the extra line required for opening.
        for n, p in brake.items():
            moving = n.startswith(("hand_", "drive_")) or n in ("magnet", "nut", "bolt")
            t = {
                "lid": "mould",
                "base": "rail",
                "hand_body": "marker",
                "hand_cap": "carrier",
                "drive_body": "frame",
                "drive_cap": "cap",
            }.get(n, "mould" if n.startswith("seat_") else "steel")
            y = P.y_release + (SPLIT[c][0] if moving else 0)
            yield (
                f"coupler_{c}_{n}",
                t,
                p.copy().apply_translation([a, y, P.plate_top]),
                c,
                "shuttle" if moving else "",
            )
        if c in P.splay:
            for n, p in spring.items():
                t = {
                    "housing": "frame",
                    "plug": "cap",
                    "drawbar": "mould",
                    "wheel": "marker",
                    "cage": "carrier",
                    "spring": "spring",
                }.get(n, "steel")
                moving = n != "housing" and n != "plug" and not n.startswith("mount_")
                yield (
                    f"spring_{c}_{n}",
                    t,
                    p.copy().apply_translation([a, P.y_spring, P.z]),
                    c,
                    "spring" if moving else "",
                )
        center = P.y_release + R.Y_REST + SPLIT[c][0]
        stop = center - R.DRIVE_PIN0 - 3.0
        start = center + R.HAND_PIN0 + 3.0
        intervals = [(26.0, stop), (start, P.y1 - R.SHEATH_DEPTH)]
        if c in P.splay:
            intervals[:1] = [
                (26.0, P.y_spring - 2.0 - S.CAGE - S.SHOULDER - S.TAIL + 5),
                (P.y_spring - 7.0, stop),
            ]
        for j, (y, Y) in enumerate(intervals):
            # The entry end of the first leader and the exit end of
            # the last leader are fixed. Any intermediate segment translates.
            action = (
                "input" if j == 0 else ("output" if j == len(intervals) - 1 else "tie")
            )
            yield f"leader_{c}_{j}", k, rod([a, y, P.z], [a, Y, P.z], 0.25), c, action
    paths = P.paths(
        np.r_[
            P.y1 - R.SHEATH_DEPTH,
            np.linspace(P.y1, P.y2, 112),
            P.y_wrist + P.wrist["ports"]["sheath_stop_y"],
        ],
        P.lift,
    )
    for c, pts in zip(P.keys, paths):
        k = c.split("_")[1]
        for j, (u, v) in enumerate([(0, 3), (3, 7), (7, -10), (-10, -6), (-6, None)]):
            path = pts[u : v + 1 if v else None]
            yield (
                f"sleeve_{c}_{j}",
                k if j in [1, 3] else "tube",
                tube(path, 1.0),
                c,
                "",
            )
        pt = pts[-1]
        yield f"end_{c}", k, rod(pt, pt + [0, 2.5, 0], 0.25), c, ""


def encode(entries):
    """Combine static meshes by finish and mechanism to keep draw calls small."""
    grouped = defaultdict(list)
    for n, t, m, c, a in entries:
        key = (t, c if a or n.startswith(("leader_", "sleeve_", "end_")) else "", a)
        grouped[key].append(m)
    meta = []
    geo = PACK / "hand-bench.bin"
    with geo.open("wb") as f:

        def emit(x, typ):
            start = f.tell()
            f.write(np.asarray(x, dtype=typ).tobytes())
            return [start, np.size(x)]

        for (t, c, a), meshes in grouped.items():
            mesh = tm.util.concatenate(meshes)
            mesh = tm.graph.smooth_shade(mesh, angle=0.64)
            meta.append(
                dict(
                    tone=t,
                    line=c,
                    motion=a,
                    v=emit(mesh.vertices - ORIGIN, "<f4"),
                    f=emit(mesh.faces, "<u4"),
                )
            )
    obj = dict(
        groups=meta,
        colors=COLORS,
        ports=P.rack["ports"],
        length=geo.stat().st_size,
        origin=ORIGIN.tolist(),
        revision=hashlib.sha256(geo.read_bytes()).hexdigest()[:12],
    )
    write(PACK / "hand-bench.json", obj)
    print(len(grouped), "groups", geo.stat().st_size, "bytes")


def main():
    parts = list(equipment())
    ids = [p[0] for p in parts]
    assert len(set(ids)) == len(ids)
    assert len([n for n in ids if n.endswith("_servo")]) == 10
    print(len(ids), "remote parts")
    encode(parts)
    rest = json.loads((PACK / "hardware.json").read_text())["cables"]["rest"]
    for n, t, _, m in [*mesh_items(), *mount()]:
        parts.append(("hand_" + n, t, m.copy().apply_translation(ORIGIN), "", ""))
    for n, pts in rest.items():
        pts = np.asarray(pts) + ORIGIN
        d = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        segments = [
            rod(a, b, 0.25, 10) for a, b, gap in zip(pts, pts[1:], d) if gap > 1e-6
        ]
        parts.append((n, n.split("_")[1], tm.util.concatenate(segments), n, ""))
    sc = tm.Scene()
    for name, tone, m, _, _ in parts:
        assert np.all(np.isfinite(m.vertices)) and m.area > 0, name
        m.apply_scale(0.001)
        m.visual = tm.visual.ColorVisuals(
            mesh=m, face_colors=(*bytes.fromhex(COLORS[tone]), 255)
        )
        sc.add_geometry(m, node_name=name, geom_name=name)
    out = P.HERE / "ten_line_bench.glb"
    sc.export(out)
    rd = tm.load_scene(out, process=False)
    print("Reimport", len(rd.geometry), rd.bounds)
    assert len(rd.geometry) == len(parts)
    assert np.allclose(rd.bounds, sc.bounds, atol=0.00001)
    assert abs(rd.bounds[0, 2] + 0.027) < 1e-5
    assert abs(rd.bounds[1, 1] - 0.8) < 0.12
    # The renderer takes one material batch at a time in mm.
    merged = {}
    for tone in COLORS:
        meshes = [p[2] for p in parts if p[1] == tone]
        if meshes:
            m = tm.util.concatenate(meshes)
            merged[tone + "_v"] = np.asarray(m.vertices * 1000, "<f4")
            merged[tone + "_f"] = np.asarray(m.faces, "<i4")
    np.savez(P.WORK / "model.npz", **merged)
    write(P.WORK / "materials.json", COLORS)


if __name__ == "__main__":
    main()
