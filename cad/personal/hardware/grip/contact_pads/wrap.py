"""Replacement for the glove package's index wrap: the same 2 mm piece with a window where the index proximal pad sits.

    python wrap.py        # seconds. Writes stl/wrap_index.stl, wrap_changes.json and wrap.json

Only that wrap clashes. wrap_thumb and both patches stay as they are. Being a cut-down copy, the new wrap keeps every
clearance the glove package measured for the old one.
"""
import json
from pathlib import Path

import manifold3d as m3
import numpy as np
import trimesh as tm
from scipy.spatial import ConvexHull
from shapely.geometry import LineString, MultiPoint, Polygon

from geometry import FILM, HERE, KIN, from_pad, plain, rigid, signed, to_pad

GLOVE = next(p for p in (HERE.parent / "glove", Path("/Users/molin/AmazingHand/cad/personal/hardware/grip/glove")) if (p / "fillers.json").exists())
B, PAD, ROOM = 1, "pad_index_proximal", 0.7


def cut(m, v):
    return tm.intersections.mesh_plane(m, [0, 1, 0], [0, v, 0]).reshape(-1, 3)[:, [0, 2]]


def solid(m):
    return m3.Manifold(m3.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))


def local(m):
    return tm.Trimesh(to_pad(m.vertices, B, KIN.neutral), m.faces, process=False)


def girth(*points):
    p = np.concatenate(points)
    return float(ConvexHull(p).area)


def main():
    old_info = json.loads((GLOVE / "fillers.json").read_text())["wrap_index"]
    pad_info = json.loads((HERE / "pads.json").read_text())["pads"][PAD]
    old, pad = local(tm.load_mesh(GLOVE / "stl/wrap_index.stl")), local(tm.load_mesh(HERE / f"stl/{PAD}.stl"))
    link = local(rigid()["index_proximal"][1])
    (u0, u1), v0 = pad_info["across_mm"], pad_info["from_hinge_mm"][0]
    u0, u1, v0 = u0 - ROOM, u1 + ROOM, v0 - ROOM
    end = old_info["from_hinge_mm"][1]
    tool = tm.creation.box(bounds=[[u0, v0, 0.5], [u1, end + 5, 30]])
    out = (solid(old) - solid(tool)).to_mesh()
    new = tm.Trimesh(out.vert_properties[:, :3], out.tri_verts)
    assert new.is_watertight and new.is_volume and new.body_count == 1
    gap = float(signed(tm.remesh.subdivide_to_size(pad.vertices, pad.faces, 0.5)[0], new).min())

    # Flat pattern. The sheet's middle surface, unrolled from the seam, as in the glove package.
    mid = MultiPoint(cut(link, 30.0)).convex_hull.buffer(0.05 + old_info["sheet_mm"] / 2, quad_segs=32).exterior
    rim = cut(old, 30.0)
    on = np.array([[mid.project(q), q.distance(mid)] for q in MultiPoint(rim[np.argsort(np.arctan2(rim[:, 1], rim[:, 0]))]).geoms])
    s = np.sort(on[:, 0])
    hole = int(np.argmax(np.diff(np.r_[s, s[0] + mid.length])))
    start = s[(hole + 1) % len(s)]                       # first foam after the seam
    width = np.array(old_info["outline"])
    flat = np.interp(30.0 - old_info["from_hinge_mm"][0], [0, end - old_info["from_hinge_mm"][0]],
                     [width[1, 0] - width[0, 0], width[2, 0] - width[3, 0]])
    seam = mid.length - flat
    at = []
    for u in (u0, u1):
        x = LineString([(u, 0), (u, 30)]).intersection(mid)
        at.append((mid.project(x) - start) % mid.length)
    direction = 1 if at[1] > at[0] else -1
    lo, hi = sorted(at)
    # Page view: seen from the glove side with the tip up, so u runs to the right.
    notch = (lo - flat / 2, hi - flat / 2) if direction > 0 else (flat / 2 - hi, flat / 2 - lo)
    y0 = old_info["from_hinge_mm"][0]
    n0, n1, d = *notch, v0 - y0
    bl, br, tr, tl = width
    outline = [bl, br, tr, [n1, end - y0], [n1, d], [n0, d], [n0, end - y0], tl]

    rows = {}
    for v in (20.0, 27.0, 30.0, 33.0):
        a, w, k = cut(link, v), cut(old, v), cut(new, v)
        p = cut(pad, v) if v > pad_info["from_hinge_mm"][0] else np.empty((0, 2))
        rows[str(v)] = {"bare": girth(a), "old_wrap": girth(a, w), "pad_only": girth(a, p) if len(p) else girth(a), "new_wrap_and_pad": girth(a, k, p)}
    new.vertices = from_pad(new.vertices, B, KIN.neutral)
    new.export(HERE / "stl/wrap_index.stl")
    (HERE / "wrap_changes.json").write_text(json.dumps({"wrap_index": {"op": "add", "bone": B, "stl": "stl/wrap_index.stl", "soft": True}}, indent=2) + "\n")
    (HERE / "wrap.json").write_text(json.dumps(plain({
        "units": "mm", "replaces": "../glove/changes.json: wrap_index", "keep": ["wrap_thumb", "patch_nuts", "patch_heads"],
        "sheet_mm": old_info["sheet_mm"], "from_hinge_mm": old_info["from_hinge_mm"], "outline": outline, "seam_open_mm": seam,
        "window_across_mm": [u0, u1], "window_from_hinge_mm": v0, "gap_to_pad_mm": gap, "volume_mm3": {"old": old.volume, "new": new.volume},
        "film_girth_mm": rows, "film_note": f"tape-measure girth without the {FILM} mm film"}), indent=1) + "\n")
    assert Polygon(outline).is_valid
    print("gap to pad", round(gap, 2), "notch", np.round(notch, 1), "of", round(float(flat), 1), "seam", round(float(seam), 1),
          "flat area x sheet", round(Polygon(outline).area * old_info["sheet_mm"]), "solid", round(new.volume), "old", round(old.volume))
    for v, r in rows.items():
        print(v, plain(r))


if __name__ == "__main__":
    main()
