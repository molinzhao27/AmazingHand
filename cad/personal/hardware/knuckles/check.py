"""Motion, clearance, assembly and print checks on the real knuckle solids.

    cd cad/personal && python -m hardware.knuckles.check          # about 40 s; writes report.json, hardware.json

Everything is measured on meshes of the exported shapes in the world frame, through the public
build() dict, and not from the numbers the CAD was drawn with. Exits non-zero on any failure.
"""

import json
import re
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path
from time import time

import cadquery as cq
import manifold3d as mf
import numpy as np
import trimesh as tm
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from digits import digit as dg
from mechanism import dimensions

from . import module as km

HERE = Path(__file__).resolve().parent
SKIN = HERE.parents[1] / "models/rest.stl"
SPREAD_SKIN = HERE.parents[1] / "models/spread.stl"  # the approved spread pose, same knuckle angles as q max
SCREW_SIDE = {"index": -1, "middle": -1, "ring": 1, "little": 1}  # as build_hand.py
# Stand-ins for the palm that is being redrawn: today's strut feet, and heel holes on the palmar side.
STRUT_FOOT = {"index": (-21.5, 9, 6.6), "middle": (-13, 9, 6.4), "ring": (12, 9, 6.4), "little": (21.5, 9, 6.4)}
HEEL_X = {"index": -24, "middle": -24, "ring": 24, "little": 24}
HEEL_Z = {"flex": -3.6, "side": -7.2}
EPS = 1e-3  # mm3
FAR = 12.0  # gaps are searched up to here
ALLOW_N = {"side": 0.6, "flex": 0.6, "return": 1.2}  # line diameters swept through the tunnels


def mesh_of(shape):
    vs, fs = shape.tessellate(0.02, 0.1)
    xyz = np.array([v.toTuple() for v in vs])
    for digits in (7, 6, 5, 4):
        m = tm.Trimesh(xyz, fs, process=False)
        m.merge_vertices(digits_vertex=digits)
        m.update_faces(m.nondegenerate_faces())
        m.remove_unreferenced_vertices()
        if m.is_volume:
            return m
    raise ValueError("open mesh")


def man(shape_or_mesh):
    m = shape_or_mesh if isinstance(shape_or_mesh, tm.Trimesh) else mesh_of(shape_or_mesh)
    s = mf.Manifold(mf.Mesh64(np.array(m.vertices), np.array(m.faces, dtype=np.uint64)))
    if s.status() != mf.Error.NoError:
        raise ValueError(s.status())
    return s


def mesh_from(s):
    m = s.to_mesh64()
    return tm.Trimesh(m.vert_properties[:, :3], m.tri_verts, process=False)


def rod(a, b, dia):
    a, b = np.asarray(a, float), np.asarray(b, float)
    c = tm.creation.cylinder(dia / 2, segment=[a, b], sections=24)
    return man(c)


def about(axis, point, deg):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_rotvec(np.radians(deg) * np.asarray(axis)).as_matrix()
    m[:3, 3] = np.asarray(point) - m[:3, :3] @ np.asarray(point)
    return m


def shift(v):
    m = np.eye(4)
    m[:3, 3] = v
    return m


class Knuckle:
    """The public dict as manifolds, with the standard phalanges and pins added as the parent does."""

    def __init__(self, name, spec):
        self.name, self.spec, self.k = name, spec, km.build(name)
        self.fixed = man(self.k["fixed"])
        self.base = man(self.k["moving"]["base"])
        self.steel = {n: man(s) for n, s in self.k["static_metal"].items()}
        self.lo, self.hi = self.k["limits"]
        from hardware.wear.lips import loaded
        built = dg.build_digit(*spec.parameters(), screw_side=SCREW_SIDE[name], mouth=loaded)
        self.links = {n: man(s) for n, s in built.items() if n != "base"}
        self.F = np.asarray(spec.frame, float)

    def turn(self, q):
        return about(self.k["axis"], self.k["pivot"], q)

    def finger(self, flex, q, parts=None):
        """Phalanges and pins at joint angles `flex` and spread q, in the world."""
        order = dg.names(len(self.spec.lengths))
        piv = np.concatenate([[0], np.cumsum(self.spec.lengths[:-1])])
        chain, m = [], self.turn(q) @ self.F
        for j, a in enumerate(flex):
            m = m @ about((-1, 0, 0), (0, piv[j], 0), a)
            chain.append(m)
        out = {}
        for n, s in self.links.items():
            if parts and n not in parts:
                continue
            i = int(n[3:]) - 1 if n.startswith("pin") else order.index(n)
            out[n] = s.transform((self.turn(q) @ self.F if i < 0 else chain[i])[:3, :])
        return out

    def lanes(self, reach=45):
        """Straight clear ways from the back of the hand: the dowel, and a hex key on each M2 grub."""
        z, out = self.F[:3, 2], {}
        p = np.asarray(self.k["pivot"]) + z * km.Geometry(self.name, self.spec).pin0
        out["pivot_pin"] = rod(p + z * 0.05, p + z * reach, 1.9)  # inside the line-to-line press bore
        for m in ("return_clamp", "play_screw"):
            c = mesh_of(self.k["static_metal"][m]).vertices
            top = c.mean(0) + z * ((c @ z).max() - c.mean(0) @ z)
            out[m] = rod(top + z * 0.05, top + z * reach, 1.5)
        return out

    def body(self, q):
        return self.base.transform(self.turn(q)[:3, :])


def hit(a, b):
    return (a ^ b).volume()


def gap(a, b):
    """Exact closest distance, searched only as wide as needed (a wide search on close parts is slow)."""
    for reach in (0.3, 1.2, 4.0, FAR):
        g = a.min_gap(b, reach)
        if g < reach * 0.999:
            break
    return g


def box_gap(a, b):
    """Lower bound on the distance from the bounding boxes."""
    p, q = np.reshape(a.bounding_box(), (2, 3)), np.reshape(b.bounding_box(), (2, 3))
    return float(np.linalg.norm(np.maximum(0, np.maximum(p[0] - q[1], q[0] - p[1]))))


def skin_margin(mesh, skin, tree, count=250):
    """Closest approach to the skin: exact at the points nearest to it by a k-d tree."""
    pts = np.vstack([mesh.vertices, tm.sample.sample_surface(mesh, 4000, seed=1)[0]])
    near = np.argsort(tree.query(pts)[0])[:count]
    return float(tm.proximity.signed_distance(skin, pts[near]).min())


def first_contact(k, start, step):
    """Spread angle at which the base meets the clevis, by bisection to 0.01 deg."""
    a, b = start, start + step
    if hit(k.fixed, k.body(b)) < EPS:
        return None
    while abs(b - a) > 0.01:
        c = (a + b) / 2
        a, b = (a, c) if hit(k.fixed, k.body(c)) > EPS else (c, b)
    return round((a + b) / 2, 2)


def overhang(mesh, up, limit=50.0, skip=None):
    """Largest patches steeper than `limit` deg from vertical that face down and are off the bed.

    skip = (point, normal) leaves out the brace land, which the palm covers."""
    up = np.asarray(up, float)
    h = mesh.triangles_center @ up
    bed = (mesh.vertices @ up).min()
    down = (mesh.face_normals @ up < -np.sin(np.radians(limit))) & (h > bed + 0.1)
    if skip:
        down &= np.abs((mesh.triangles_center - skip[0]) @ skip[1]) > 0.1
    if not down.any():
        return []
    adj = mesh.face_adjacency
    adj = adj[down[adj].all(1)]
    rows = []
    for c in tm.graph.connected_components(adj, nodes=np.flatnonzero(down)):
        area = float(mesh.area_faces[c].sum())
        if area > 1.0:
            v = mesh.vertices[np.unique(mesh.faces[c])]
            flat = v - np.outer(v @ up, up)
            box = tm.bounds.oriented_bounds_2D(flat @ plane(up))[1] if len(v) > 3 else (0, 0)
            rows.append({"mm2": round(area, 1), "narrow_mm": round(float(min(box)), 2),
                         "steepest_deg": round(float(np.degrees(np.arcsin(min(1, -(mesh.face_normals[c] @ up).min()))))),
                         "at": v.mean(0).round(1).tolist()})
    return sorted(rows, key=lambda r: -r["mm2"])


def plane(up):
    a = np.eye(3)[np.argmin(np.abs(up))]
    x = np.cross(up, a)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(up, x)])


def step_ok(shape, tmp):
    path = str(Path(tmp) / "part.step")
    cq.exporters.export(cq.Workplane(obj=shape), path)
    back = cq.importers.importStep(path).solids().vals()
    return len(back) == 1 and back[0].isValid() and abs(back[0].Volume() - shape.Volume()) < 0.01


def lengths(points):
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def check_one(k, skin, fail):
    n, d = k.name, k.k
    need = lambda ok, msg: fail.append(f"{n}: {msg}") if not ok else None
    qs = np.unique(np.concatenate([np.arange(k.lo, k.hi, 0.5), [k.hi]]))
    out = {"limits_deg": [k.lo, k.hi], "pivot_behind_mcp_mm": km.SPECS[n].pivot}

    # --- solids and files
    with tempfile.TemporaryDirectory() as tmp:
        for part, s in {"fixed": d["fixed"], **d["moving"], **d["static_metal"]}.items():
            need(s.isValid() and len(s.Solids()) == 1, f"{part} is not one valid solid")
            need(step_ok(s, tmp), f"{part} changes in a STEP round trip")

    # --- interface
    need(abs(np.linalg.norm(d["axis"]) - 1) < 1e-9, "axis is not a unit vector")
    need(d["fixed"].isInside(cq.Vector(*d["root"]), 1e-6), "root is not inside the land")
    F, x = k.F, k.F[:3, 0]
    tip = (F @ np.array([0, 60, 0, 1]))[:3]
    moved = (k.turn(5) @ np.append(tip, 1))[:3] - tip
    need(np.dot(moved, x) * km.SPECS[n].side > 4, "positive q does not swing outward")
    land = tm.creation.box((6, 1.0, 5), F @ shift(np.linalg.inv(F)[:3] @ np.append(d["root"], 1)))
    need(abs(hit(man(land), k.fixed) - 30) < 0.05, "no solid 6 x 5 mm land at root")

    # --- spread sweep
    steel = {m: s for m, s in k.steel.items()}
    worst, inner = 0.0, []
    rest = k.finger(k.spec.rest, 0)
    for q in qs:
        b = k.body(q)
        worst = max(worst, hit(k.fixed, b))
        inner.append(gap(k.fixed, b))
        for m, s in steel.items():
            need(hit(s, b) < EPS, f"{m} meets the base at {q} deg")
        links = k.finger(k.spec.rest, q)
        worst = max([worst] + [hit(k.fixed, s) for s in links.values()])
    need(worst < EPS, f"clevis overlap {worst:.3f} mm3 in the sweep")
    mid = (k.lo + k.hi) / 2
    out["gap_clevis_to_base_mm"] = {"at_rest_stop": round(inner[0], 3), "mid_range": round(gap(k.fixed, k.body(mid)), 3),
                                    "at_spread_stop": round(inner[-1], 3)}
    out["gap_dowel_to_base_bore_mm"] = round(min(gap(steel["pivot_pin"], k.body(q)) for q in (k.lo, mid, k.hi)), 3)
    stops = first_contact(k, k.lo, -3), first_contact(k, k.hi, 3)
    need(None not in stops, "a travel stop is missing")
    out["stops_deg"] = stops
    if None not in stops:
        need(k.lo - 1 < stops[0] <= k.lo and k.hi <= stops[1] < k.hi + 1, f"stops at {stops}")

    # --- curl at both ends of the spread
    over, near = 0.0, FAR
    opened = max(0.0, k.spec.seat_deg)
    out["mcp_curl_start_deg"] = opened
    # Check both sides of the physical stop in addition to the working
    # sweep. Index zero is ten degrees *behind* its operational open pose.
    stop = km.extension_limit(k.name, 0)
    stop_gaps = []
    for q in (k.lo, k.hi):
        b = k.body(q)
        before, after = (k.finger([stop + dx, 0, 0], q)["proximal"] for dx in (-.25, .25))
        need(hit(b, before) > .01 and hit(b, after) < EPS, "extension stop misses the target")
        stop_gaps.append(round(gap(b, k.finger([opened, 0, 0], q)["proximal"]), 4))
        for t in np.linspace(0, 1, 19):
            p = k.finger([opened + (90 - opened) * t, 100 * t, 75 * t], q)
            over = max([over] + [hit(b, p["proximal"])] + [hit(k.fixed, s) for s in p.values()])
            near = min([near] + [gap(k.fixed, s) for s in p.values()])
            over = max([over] + [hit(s, l) for s in steel.values() for l in p.values()])
    need(over < EPS, f"curl overlap {over:.3f} mm3")
    out["mcp_extension_stop_deg"] = stop
    out["open_stop_air_mm"] = stop_gaps
    out["gap_clevis_to_phalanges_open_to_90_mm"] = round(near, 2)

    # --- lines
    path = {q: {**d["paths"](q), "return": d["return_path"](q)} for q in (k.lo, mid, k.hi)}
    for q, ps in path.items():
        b = k.body(q)
        for line, p in ps.items():
            for i, (a, c) in enumerate(zip(p, p[1:])):
                r = rod(a, c, ALLOW_N[line])
                others = {"clevis": k.fixed, "base": b, "pin": steel["pivot_pin"], "play screw": steel["play_screw"]}
                if line != "return":
                    others["clamp"] = steel["return_clamp"]
                for o, s in others.items():
                    need(hit(r, s) < EPS, f"{line} span {i} cuts the {o} at {q} deg")
    ref = path[k.lo]
    travel = lengths(ref["side"]) - lengths(path[k.hi]["side"])
    cross = lengths(ref["flex"]) - lengths(path[k.hi]["flex"])
    h = 0.05  # moment arm = dL/dq
    arm = lambda key, q: abs(lengths(d["paths"](q + h)[key]) - lengths(d["paths"](q - h)[key])) / np.radians(2 * h)
    stretch = lengths(path[k.hi]["return"]) - lengths(ref["return"])
    free = lengths(ref["return"])
    flexor_arm = dg.flexor_at(dg.Dims(k.spec.lengths, k.spec.widths), 0, k.spec.rest[0])[1]
    out["lines"] = {
        "side_pull_rest_to_spread_mm": round(travel, 2),
        "side_arm_mm": [round(arm("side", q), 2) for q in (k.lo + h, k.hi - h)],
        "return_cord_free_mm": round(free, 1), "return_cord_travel_mm": round(-stretch if stretch < 0 else stretch, 2),
        "curl_line_change_over_spread_mm": round(cross, 3),
        "same_as_mcp_deg": round(float(np.degrees(cross / flexor_arm)), 2),
        "curl_line_spread_arm_max_mm": round(arm("flex", k.hi - h), 3),
    }
    need(cross < 0.1, "curl line couples to the spread")

    # --- skin
    meshes = {"fixed": mesh_of(d["fixed"]), "base": mesh_of(d["moving"]["base"]),
              **{m: mesh_of(s) for m, s in d["static_metal"].items()}}
    tree, body = cKDTree(skin.vertices), man(skin)
    outside = {m: (man(s) - body).volume() for m, s in meshes.items()}
    need(max(outside.values()) < EPS, f"outside the rest skin, mm3: {outside}")
    margin = {m: skin_margin(s, skin, tree) for m, s in meshes.items()}
    out["inside_rest_skin_mm"] = {m: round(v, 2) for m, v in margin.items()}
    need(min(margin.values()) > 1.5, f"skin margin {margin}")
    wide = tm.load(SPREAD_SKIN)
    tree = cKDTree(wide.vertices)
    swung = meshes["base"].copy().apply_transform(k.turn(k.hi))
    out["inside_spread_skin_mm"] = {"fixed": round(skin_margin(meshes["fixed"], wide, tree), 2),
                                    "base": round(skin_margin(swung, wide, tree), 2)}
    need(min(out["inside_spread_skin_mm"].values()) > 0.8, "close to the spread skin")

    # --- assembly: base slides in from the front, then the dowel drops in from the back of the hand
    y = F[:3, 1]
    slide = max(hit(k.fixed, k.base.transform(shift(y * s)[:3, :])) for s in np.arange(0, 22, 0.25))
    need(slide < EPS, f"base does not slide in, {slide:.3f} mm3")
    for m, lane in k.lanes().items():
        need(hit(lane, k.fixed) + hit(lane, k.base) < EPS, f"no way in for the {m}")

    # --- palm interface: a 6 x 5 mm brace towards the present strut fuses at root, lines stay open
    r, foot = np.asarray(d["root"]), np.array(STRUT_FOOT[n])
    way = (foot - r) / np.linalg.norm(foot - r)
    brace = (cq.Workplane(cq.Plane(tuple(r), (1, 0, 0), tuple(way))).rect(6, 5).extrude(30).val())
    joined = d["fixed"].fuse(brace).clean()
    need(joined.isValid() and len(joined.Solids()) == 1, "test brace does not fuse to one solid")
    solid = man(joined)
    out["heel_line_bend_at_entry_deg"] = {}
    for line, e in d["entry"].items():
        e, inward = np.asarray(e), d["paths"](0)[line][1] - d["paths"](0)[line][0]
        heel = np.array([HEEL_X[n], 11.4, HEEL_Z[line]])
        need(hit(rod(e, heel, 0.8), solid) < EPS, f"{line} line from the heel cuts the clevis or brace")
        c = np.dot(e - heel, inward) / np.linalg.norm(e - heel) / np.linalg.norm(inward)
        out["heel_line_bend_at_entry_deg"][line] = round(float(np.degrees(np.arccos(c))), 1)

    # --- pull the return cord needs, hand held on edge, straight finger, frictionless
    grams = {m: s.volume() * 1.27e-3 for m, s in k.links.items() if not m.startswith("pin")}
    grams["base"] = k.base.volume() * 1.27e-3
    far = {**k.finger([k.spec.seat_deg, 0, 0], 0), "base": k.base}
    center = lambda s: np.asarray(mesh_from(s).center_mass)
    weight = sum(grams[m] * 9.81e-3 * (center(far[m]) - d["pivot"]) @ y for m in grams)
    curl = 10 * out["lines"]["curl_line_spread_arm_max_mm"]
    out["return_cord"] = {
        "finger_g": round(sum(grams.values()), 1), "gravity_Nmm": round(float(weight), 1),
        "curl_line_at_10N_Nmm": round(curl, 1),
        "least_pull_N": round(float(weight + curl) / min(out["lines"]["side_arm_mm"]), 2)}

    # --- print: base dorsal side down, clevis with the palm, wrist end down
    local = meshes["base"].copy().apply_transform(np.linalg.inv(F))
    out["overhangs_steeper_than_50deg"] = {
        "base_dorsal_down": overhang(local, (0, 0, -1)),
        "clevis_wrist_down": overhang(meshes["fixed"], (0, 1, 0), skip=(np.asarray(d["root"]) - 2 * y, y))}
    out["print_cm3"] = {m: round(meshes[m].volume / 1000, 2) for m in ("fixed", "base")}
    return out


def bending(k, tip_n=5.0):
    """Hand calculation, not FEA: a sideways-free push of tip_n on the straight fingertip, palm-dorsal."""
    g = km.Geometry(k.name, k.spec)
    reach = sum(k.spec.lengths)
    moment = lambda v: tip_n * (reach + g.P - v)
    z = lambda b, t: b * t * t / 6
    lever = km.DISC_R + abs(km.WALL_V)
    low_t, top_t = g.zl1 - g.zl0, km.TOP_T[0]
    f_low = moment(0) / lever
    f_top = moment(0) / (km.TOP_FRONT + abs(km.WALL_V))
    v = {
        "tongue_at_socket": moment(4.9) / z(2 * g.tongue - km.POCKET[0], g.R - g.zt),
        "lower_plate_at_guide": f_low * (km.DISC_R + 1.6) / z(2 * km.NECK, low_t),
        "top_plate_at_wall": f_top * (km.TOP_FRONT - km.WALL_V) / z(2 * g.tongue - km.PILOT - (2 if g.k.edge else 0), top_t),
        "top_plate_at_dowel": f_top * km.TOP_FRONT / z(2 * g.tongue - 2, g.top(0) - g.z2),
    }
    return {"tip_load_N": tip_n, "MPa": {a: round(b, 1) for a, b in v.items()}}


def neighbours(A, B, fail):
    """Smallest bare-part gap between adjacent digits with every spread and curl combination."""
    a, b = A.name, B.name
    poses = lambda k: {"straight": [k.spec.seat_deg, 0, 0], "rest": k.spec.rest, "curl": k.spec.curl}
    best = {"clevises": (gap(A.fixed, B.fixed), "fixed")}

    def placements(k):
        """Every distinct placed part once: the base and pin 0 do not depend on the curl."""
        out = {(k.name, "fixed"): k.fixed}
        for q in (k.lo, k.hi):
            out[k.name, "base", f"{q:g}"] = k.body(q)
            for label, flex in poses(k).items():
                for part, s in k.finger(flex, q).items():
                    out[(k.name, part, f"{q:g}") + (() if part == "pin0" else (label,))] = s
        return out

    todo = [(box_gap(x, y), i, j, x, y) for (i, x), (j, y) in
            product(placements(A).items(), placements(B).items())]
    for low, i, j, x, y in sorted(todo, key=lambda t: t[0]):
        if i[1] == j[1] == "fixed":
            continue
        group = "knuckles" if {i[1], j[1]} <= {"fixed", "base"} else "fingers"
        record = best.get(group, (FAR,))[0]
        if low < record:  # otherwise it cannot beat the closest pair so far
            g = gap(x, y)
            if g < record:
                best[group] = (g, " / ".join(" ".join(n) for n in (i, j)))
    for group, v in best.items():
        if v[0] <= 0.5:
            fail.append(f"{a}-{b} {group}: gap {v[0]:.2f} mm at {v[1]}")
    # the last steps of assembly must also work with the neighbour in place
    for k, other in ((A, B), (B, A)):
        still = {"fixed": other.fixed, "base": other.base, **other.finger(other.spec.rest, 0)}
        for m, lane in k.lanes().items():
            if max(hit(lane, s) for s in still.values()) > EPS:
                fail.append(f"{other.name} blocks the way to the {k.name} {m}")
        for s in np.arange(0, 22, 1.0):
            m = shift(k.F[:3, 1] * s)[:3, :]
            mine = [k.base.transform(m), *(p.transform(m) for p in k.finger(k.spec.rest, 0).values())]
            if max(hit(p, q) for p in mine for q in still.values()) > EPS:
                fail.append(f"{k.name} cannot be slid in with {other.name} fitted, {s} mm out")
                break
    return {g: {"gap_mm": round(v[0], 2), "where": v[1]} for g, v in best.items()}


def compact(result):
    """JSON with short lists on one line."""
    return re.sub(r"\[\s+([^\[\]{}]*?)\s+\]", lambda m: "[" + re.sub(r"\s+", " ", m[1]) + "]",
                  json.dumps(result, indent=1))


def job(names):
    """One knuckle, or one neighbouring pair, in its own process."""
    specs, fail, t = dimensions(), [], time()
    ks = [Knuckle(n, specs[n]) for n in names]
    if len(ks) == 2:
        out = neighbours(*ks, fail)
    else:
        out = check_one(ks[0], tm.load(SKIN), fail)
        out["bending_estimate"] = bending(ks[0])
    print("-".join(names), f"{time() - t:.0f} s", "; ".join(fail) or "clear", flush=True)
    return out, fail


def hardware():
    """Shopping list for the four knuckles. The MCP pin (pin 0) belongs to the digit, not here."""
    pins = [km.SPECS[n].pin for n in km.NAMES]
    return {
        "per_hand": [
            {"item": "steel dowel pin 2 mm, smooth, ISO 2338 or 8734", "use": "spread pivot",
             "count_by_length_mm": {str(p): pins.count(p) for p in sorted(set(pins))}},
            {"item": "M2 x 4 cup-point set screw", "use": "pinches the return cord in the clevis", "count": 4},
            {"item": "M2 x 5 cup-point set screw", "use": "takes up play over the tongue", "count": 4},
            {"item": "0.5 mm braided line", "use": "spread pull, one per finger, knot or crimp up to 3.2 mm", "count": 4},
            {"item": "elastic cord 1.0 to 1.2 mm", "use": "spread return, about 60 mm per finger to handle", "count": 4},
        ],
        "tools": ["0.9 mm hex driver, 16 mm narrow reach", "2.0 mm and 2.2 mm drill or reamer", "1.6 mm drill", "short guided 0.9 mm drift and flat 1.8 mm punch"],
        "printed": ["clevises are part of the palm print", *(f"{n} base" for n in km.NAMES)],
        "dowel_by_finger_mm": {n: km.SPECS[n].pin for n in km.NAMES},
    }


def main():
    todo = [(n,) for n in km.NAMES] + list(zip(km.NAMES, km.NAMES[1:]))
    with ProcessPoolExecutor(4) as pool:
        done = dict(zip(todo, pool.map(job, todo)))
    fail = [f for _, fs in done.values() for f in fs]
    result = {
        "status": "fail" if fail else "pass", "failures": fail,
        "scope": "CAD geometry only. Nothing printed, loaded or cycled. Bare parts, no glove or covers.",
        "q": "degrees, positive outward, 0 = rest on the stop",
        "knuckles": {k[0]: v[0] for k, v in done.items() if len(k) == 1},
        "between_digits": {"-".join(k): v[0] for k, v in done.items() if len(k) == 2},
    }
    (HERE / "hardware.json").write_text(compact(hardware()) + "\n")
    (HERE / "report.json").write_text(compact(result) + "\n")
    print("FAIL\n" + "\n".join(fail) if fail else "PASS")
    return not fail


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
