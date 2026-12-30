"""Can a person build the ten-line hand? Dowels, tools, part insertion and lines, neighbours present.

    cd cad/personal && python -m hardware.access.audit      # about 20 s, exits 1 on a failed check

Reads assembly/hand_10.step (67 solids), writes audit.json. A row fails only if the documented build
order in README.md cannot be done; `note` rows are limits the builder has to work around.
Straight-tool probes are cylinders, inserts are swept in 0.5 mm steps. Rigid nominal CAD: no print
error, friction, hand size or cord stiffness.
"""

import json
import sys
from pathlib import Path

import manifold3d as mf
import numpy as np

from digits import digit

from .parts_cache import digest
from .probes import (
    ASM, D, DIGITS, FINGERS, G, J, K, LINKS, META, axis, bench_links, center, finger, hits,
    kn, link_frame, owned, reach, rest, slide, solid, th, tool, world,
)

ALL = list(META)
KEY = 0.52  # 0.9 mm hex key across corners, radius
L_KEY = (11.0, 33.0)  # typical 0.9 mm L-key legs. Measure yours
ROWS = []


def row(group, name, ok, detail, kind="check"):
    ROWS.append({"group": group, "name": name, "kind": kind, "ok": bool(ok), "detail": detail})


def but(*names):
    return [a for a in ALL if a not in names]


def end(part, u):
    """Outer end of a part along u, on its own axis."""
    v = np.asarray(solid(part).to_mesh().vert_properties)[:, :3] @ u
    c = center(part)
    return c + u * (v.max() - c @ u)


def depth(part, u, r=1.25):
    """Length of closed bore the key must pass before it reaches the screw."""
    t = end(part, u)
    for a in np.arange(0, 30, 0.25):
        p = t + u * a
        if not hits(tool(p, u, r + 0.3, 0.25) - tool(p, u, r, 0.25, back=1), but(part)):
            return float(a)
    return 30.0


def pin_length(p):
    return META[p]["volume_mm3"] / np.pi / (2.25 if p == "thumb_hinge_pin" else 1)


def screw_side(n):
    return -1 if n in ("index", "middle", "thumb") else 1


def tube(points, r=0.25):
    seg = [tool(a, b - a, r, np.linalg.norm(b - a), sides=16)
           for a, b in zip(points[:-1], points[1:]) if np.linalg.norm(b - a) > 0.02]
    return mf.Manifold.batch_boolean(seg, mf.OpType.Add)


def line_paths():
    seat = np.linalg.inv(J) @ D["thumb"].frame
    ez = digit.base_interface(D["thumb"].lengths, D["thumb"].widths)["flexor_exit"][2]
    out = {"thumb": th.line_paths(J, seat, ez)}
    for n in FINGERS:
        g, _, _, _, entry = kn._local(n)
        out[n] = lambda q, n=n, g=g, e=entry: {
            k: np.array([world(n, p) for p in v]) for k, v in kn.local_paths(g, e, q).items()}
    return out


# ------------------------------------------------------------------ checks
def controls():
    """Probes that must collide. If one does not, no clear result below means anything."""
    c = {
        "base will not leave with its dowel in": slide(["index_base"], axis("index", 1), 6, ["index_pivot_pin"]),
        "base will not move sideways": slide(["index_base"], axis("index", 0), 4, ["palm_10"]),
        "thumb will not leave with its dowel in": slide(["thumb_carrier"], J[:3, 1], 6, ["thumb_hinge_pin"]),
        "key 3 mm off axis hits the plate": reach(world("index", (3, 0, 20)), -axis("index", 2), 0.5, 30, ["palm_10"]),
    }
    for k, v in c.items():
        row("control", k, v, "collides, as it must" if v else "NO COLLISION: probe is broken")


def dowels():
    for n in DIGITS:
        for j in range(len(LINKS[n])):
            p = f"{n}_pin{j}"
            L, free = pin_length(p), {}
            for s, lab in ((-1, "thumb side"), (1, "little side")):
                u = s * axis(n, 0)
                h = reach(center(p) + u * L / 2, u, 0.95, 45, but(p))
                free[lab] = {"free_mm": h[0][0] if h else ">45", "first": h[0][1] if h else None}
            ok = any(f["free_mm"] == ">45" or f["free_mm"] > L + 3 for f in free.values())
            own = [a for a in finger(n) if a != p]
            bench = any(not reach(center(p) + s * axis(n, 0) * L / 2, s * axis(n, 0), 0.95, 45, own) for s in (-1, 1))
            row("joint dowel", p, bench, {"length_mm": round(L, 1), "clear_on_bench": bench,
                                          "removable_on_hand": ok, "at_mm": center(p).tolist(), **free})
    for n in FINGERS:
        p, g, z = f"{n}_pivot_pin", G[n], axis(n, 2)
        L = pin_length(p)
        up = reach(world(n, (0, 0, g.pin0 + L)), z, 0.95, 60, but(p))
        punch = reach(world(n, (0, 0, g.top(0) + 0.6)), z, 2.0, 60, but(p))
        anvil = reach(world(n, (0, 1.5, g.zl0 - 0.05)), -z, 3.0, 60, but(p))
        drift = reach(world(n, (0, 0, g.zl0 - 0.05)), -z, 0.7, 60, but(p))
        row("knuckle dowel", p, not (up or punch or anvil or drift), {
            "length_mm": round(L, 1), "at_mm": center(p).tolist(),
            "recess_when_seated_mm": round(g.top(0) - g.pin0 - L, 2),
            "ream_depth_mm": round(g.top(0) - g.pin0, 2),
            "grip_top_mm": round(g.pin0 + L - g.z2, 2), "grip_lower_mm": round(g.zl1 - g.pin0, 2),
            "hits": {"dowel": up, "4 mm punch": punch, "6 mm support, 1.5 forward": anvil, "1.4 mm drift": drift}})
    p, x, c = "thumb_hinge_pin", J[:3, 0], J[:3, 3]
    h = {"outer dowel path": reach(c - 5 * x, -x, 1.45, 60, but(p)),
         "outer 12 mm jaw": reach(c - 5.45 * x, -x, 6, 40, but(p)),
         "inner 6 mm jaw": reach(c + 5.45 * x, x, 3, 40, but(p)),
         "inner 2.5 mm drift": reach(c + 5 * x, x, 1.25, 60, but(p))}
    row("knuckle dowel", p, not any(h.values()), {"at_mm": center(p).tolist(), "length_mm": 10, "hits": h})


def screws():
    def one(p, u, handle_from=14.0):
        t, d = end(p, u), depth(p, u)
        key, body = reach(t, u, KEY, 60, but(p)), reach(t + 0.02 * u, u, 0.75, 60, but(p))
        return {"at_mm": center(p).tolist(), "bore_to_screw_mm": d, "short_leg_reaches": d + 0.9 + KEY < L_KEY[0],
                "straight_key": key, "screw_path": body, "6 mm handle": reach(t + handle_from * u, u, 3, 50, but(p))}

    for n in FINGERS:
        for s in ("return_clamp", "play_screw"):
            r = one(f"{n}_{s}", axis(n, 2))
            row("knuckle screw", f"{n}_{s}", not (r["straight_key"] or r["screw_path"] or r["6 mm handle"]), r)
    r = one("thumb_clamp_screw", J[:3, 2])
    row("thumb screw", "thumb_clamp_screw", not (r["straight_key"] or r["screw_path"] or r["6 mm handle"]), r)
    for n in DIGITS:
        for j in range(len(LINKS[n])):
            p, f = f"{n}_link_clamp{j}", link_frame(n, j)[:3, 0] * screw_side(n)
            r = one(p, f)
            t, a, b = end(p, f), link_frame(n, j)[:3, 1], link_frame(n, j)[:3, 2]
            free = 0
            for k in range(0, 360, 15):  # L-key turning at rest, all fingers on
                d = a * np.cos(np.radians(k)) + b * np.sin(np.radians(k))
                key = tool(t - 0.9 * f, f, KEY, L_KEY[0]) + tool(t + (L_KEY[0] - 0.9 - KEY) * f, d, KEY, L_KEY[1])
                free += not hits(key, but(p))
            r["l_key_free_deg"] = free * 15
            row("link screw", p, r["short_leg_reaches"] and free * 15 >= 120, r)
    z = axis("thumb", 2)
    for b in (0, 1):
        p, q = f"thumb_bolt{b}", f"thumb_nut{b}"
        x0 = end(p, -z)
        h = {"1.5 key": reach(x0, -z, 0.9, 60, but(p)), "head": reach(x0, -z, 1.95, 60, but(p)),
             "8 mm handle": reach(x0 - 12 * z, -z, 4, 60, but(p)),
             "6.5 mm nut socket": reach(center(q) - 0.78 * z, z, 3.25, 60, but(p, q))}
        for a in range(0, 37, 6):  # full 2.0 mm ISO 4762 head; CAD models 1.1 mm
            P = rest()
            P["thumb"][0] = a
            T = th.swing(a)
            e = reach(T[:3, :3] @ x0 + T[:3, 3], -T[:3, :3] @ z, 1.95, 0.9, but(p), P)
            if e:
                h[f"2.0 mm head at {a} deg"] = e
        row("thumb screw", p, not any(h.values()), {"at_mm": center(p).tolist(), "nut_at_mm": center(q).tolist(), "hits": h})
    for x in (-18, 18):
        for zz in (-8, 8):
            a, y = np.array([x, -1.0, zz]), np.array([0, 1.0, 0])
            h = reach(a, y, 1.28, 9.5, ALL) + reach(a + 0.9 * y, -y, 4, 80, ALL)
            row("wrist screw", f"M3 pilot {x},{zz}", not h, h)


def inserts():
    for n in FINGERS:
        own = [f"{n}_{s}" for s in ("pivot_pin", "play_screw", "return_clamp")]
        mv = finger(n)
        h = slide(mv, axis(n, 1), 30, but(*mv, *own))
        spare = {}
        for lab, u in (("sideways", axis(n, 0)), ("up_down", axis(n, 2))):
            for off in (0.1, 0.15, 0.2, 0.25, 0.3, 0.4):
                T = [np.block([[np.eye(3), (s * off * u)[:, None]], [np.zeros((1, 3)), 1]]) for s in (1, -1)]
                if any(slide([f"{n}_base"], axis(n, 1), 20, ["palm_10"], 1.0, turn=t) for t in T):
                    break
                spare[lab] = off
        row("insert", f"finished {n} finger into its clevis, others fitted", not h,
            {"hits": {str(k): v for k, v in h.items()}, "clear_when_offset_mm": spare})
    mv = [p for p in owned("thumb") if p != "thumb_hinge_pin"]
    h = slide(mv, J[:3, 1], 20, but(*mv, "thumb_hinge_pin"))
    row("insert", "carrier or whole thumb into the fork", not h, str(h))
    mv = ["thumb_base", *bench_links("thumb")]
    bolts = [p for p in ALL if p.startswith(("thumb_bolt", "thumb_nut"))]
    h = slide(mv, axis("thumb", 1), 20, but(*mv, *bolts))
    row("insert", "finished thumb into the carrier", not h, str(h))


def lines():
    paths = line_paths()
    guides = json.loads((ASM / "hand_10.json").read_text())["approach"]["guides"]
    whole = {}
    for n in DIGITS:
        lo, hi = K.interfaces[n]["limits"]
        bad = {}
        for q in (lo, (lo + hi) / 2, hi):
            P = rest()
            P[n][0] = q
            for k, pts in paths[n](q).items():
                h = {a: round(x.volume(), 3) for a, x in hits(tube(pts), ALL, P).items()}
                if h:
                    bad[f"{k} at {q:g}"] = h
        for k in ("flex", "side"):
            w = np.array(guides[f"{n}_{k}"]["path_mm"])
            whole[f"{n}_{k}"] = tube(np.vstack([w, paths[n](0.0)[k][1:]]))
            h = {a: round(x.volume(), 3) for a, x in hits(tube(w), ALL).items()}
            if h:
                bad[f"{k} in the palm"] = h
        row("line", f"{n} lines, wrist to {'thumb base' if n == 'thumb' else 'finger base'}", not bad, bad)

    def crossed(t):
        return {k: round((t ^ m).volume(), 2) for k, m in whole.items() if (t ^ m).volume() > 0.005}

    for n in FINGERS:
        z, g = axis(n, 2), G[n]
        h = {"clamp key": crossed(tool(end(f"{n}_return_clamp", z), z, 1, 60)),
             "play key": crossed(tool(end(f"{n}_play_screw", z), z, 1, 60)),
             "dowel": crossed(tool(world(n, (0, 0, g.pin0)), z, 1, 60))}
        row("tool against lines", f"{n}, from the back", not any(h.values()), h)
        h = {"6 mm support": crossed(tool(world(n, (0, 1.5, g.zl0 - 0.05)), -z, 3, 60)),
             "0.9 mm drift": crossed(tool(world(n, (0, 0, g.zl0 - 0.05)), -z, 0.45, 60))}
        row("tool against lines", f"{n}, from the palm", not any(h.values()), h, "note")
    x, c = J[:3, 0], J[:3, 3]
    h = {"outer dowel path": crossed(tool(c - 5 * x, -x, 1.5, 60))}
    row("tool against lines", "thumb dowel, outer side", not any(h.values()), h)
    h = {"6 mm jaw": crossed(tool(c + 5.45 * x, x, 3, 20)), "2.5 mm drift": crossed(tool(c + 5 * x, x, 1.25, 40))}
    row("tool against lines", "thumb dowel, inner side", not any(h.values()), h, "note")

    # thumb elastic: rear loop holes, tunnel over the tongue, tail window
    def jp(*p):
        return J[:3, :3] @ np.array(p, float) + J[:3, 3]

    h = {}
    for s in (-1, 1):
        pts = np.array([jp(s * 1.5, -9, 5.6), jp(s * 1.5, -5, 5.6), jp(s * 0.93, 1, 5.62), jp(s * 0.93, 17.4, 5.62)])
        h.update(hits(tube(pts, 0.55), but("thumb_clamp_screw")))
    row("line", "thumb return elastic through its tunnel", not h, list(h))
    for s in (-1, 1):
        r = reach(jp(s * 1.5, -9.05, 5.6), -J[:3, 1], 0.6, 45, ALL)
        row("line", f"room behind thumb elastic hole {'inner' if s > 0 else 'outer'}", not r,
            {"free_mm": r[0][0] if r else ">45", "first": r[:1]}, "note")


# Tools the README asks for, mm
PUNCH_D, TIP_D, TIP_L, SHANK_D = 1.8, 0.9, 5.5, 1.8


def widest(p, u, length, names, sizes=(1, 1.5, 1.8, 2, 3, 4, 5, 6, 8, 10, 12, 16, 20)):
    """Largest listed diameter that stays clear along a straight corridor."""
    best = 0
    for d in sizes:
        if hits(tool(p, u, d / 2, length), names):
            break
        best = d
    return best


def tools():
    """Safe envelopes, and the stepped removal tool through the unchanged 1.0 mm hole."""
    for n in FINGERS:
        g, z, p, c = G[n], axis(n, 2), f"{n}_pivot_pin", f"{n}_return_clamp"
        L, floor = pin_length(p), g.pin0 - g.zl0
        recess = g.top(0) - g.pin0 - L
        face, plate = world(n, (0, 0, g.zl0 - 0.05)), g.top(0)
        lift = TIP_L - floor
        t = end(c, z)
        env = {
            "clamp_driver_tip_max_d_last_1mm": widest(t, z, 1, but(c)),
            "clamp_driver_blade_max_d_1_to_13mm": widest(t + z, z, 12, but(c)), "clamp_driver_body_max_d_from_13mm": widest(t + 13 * z, z, 60, but(c)),
            "punch_body_max_d_from_1mm_above_plate": widest(world(n, (0, 0, plate + 1)), z, 60, but(p)),
            "support_post_max_d_1.5_forward": widest(world(n, (0, 1.5, g.zl0 - 0.05)), -z, 60, but(p)),
            "palm_side_handle_max_d_from_3.5mm": widest(world(n, (0, 0, g.zl0 - 3.5)), -z, 60, but(p)),
        }
        ok = (env["clamp_driver_tip_max_d_last_1mm"] >= 1.5 and env["clamp_driver_blade_max_d_1_to_13mm"] >= 2
              and env["clamp_driver_body_max_d_from_13mm"] >= 10
              and env["punch_body_max_d_from_1mm_above_plate"] >= 8 and env["support_post_max_d_1.5_forward"] >= 6
              and env["palm_side_handle_max_d_from_3.5mm"] >= 10)
        row("tool envelope", n, ok, env)
        # slack curl line pushed 2 mm to one side, with the shank standing where it was
        shank = tool(face, -z, SHANK_D / 2, 60)
        aside = tube(np.array([world(n, q) for q in ((0, -1.6, -g.r), (2.0, 0, -g.r), (0, 4.9, -g.r))]))
        h = {"1.8 mm punch in the hole": hits(tool(world(n, (0, 0, g.pin0 + L)), z, PUNCH_D / 2, 60), but(p)),
             "0.9 mm tip": hits(tool(face - 0.05 * z, z, TIP_D / 2, floor + 0.05), but(p)),
             "1.8 mm shank": hits(shank, but(p)), "line aside": hits(aside, ALL),
             "dowel lifted": hits(solid(p).translate(tuple((lift) * z)), but(p))}
        cross = round((shank ^ aside).volume(), 3)
        row("removal tool", n, not any(h.values()) and cross < 0.005 and lift > g.zl1 - g.pin0 and lift - recess > 3, {
            "hits": {k: list(v) for k, v in h.items()}, "shank_on_line_mm3": cross, "lift_mm": round(lift, 2),
            "left_in_lower_plate_mm": round(max(0, g.zl1 - g.pin0 - lift), 2), "proud_of_plate_mm": round(lift - recess, 2)})
    x, c = J[:3, 0], J[:3, 3]
    env = {"outer_jaw_max_d": widest(c - 5.45 * x, -x, 40, but("thumb_hinge_pin")),
           "inner_jaw_max_d": widest(c + 5.45 * x, x, 40, but("thumb_hinge_pin"))}
    row("tool envelope", "thumb hinge dowel", env["outer_jaw_max_d"] >= 12 and env["inner_jaw_max_d"] >= 8, env)


def main():
    for f in (controls, dowels, screws, inserts, lines, tools):
        f()
    bad = [r for r in ROWS if r["kind"] == "check" and not r["ok"]]
    out = {"step_sha256": digest(), "solids": len(ALL), "checks": sum(r["kind"] == "check" for r in ROWS),
           "failed": [r["name"] for r in bad], "rows": ROWS}
    plain = lambda o: o.item() if isinstance(o, np.generic) else o.tolist()
    (Path(__file__).parent / "audit.json").write_text(json.dumps(out, indent=1, default=plain) + "\n")
    for r in ROWS:
        tag = "ok  " if r["ok"] else ("FAIL" if r["kind"] == "check" else "note")
        if tag != "ok  " or "-v" in sys.argv:
            print(tag, r["group"], "|", r["name"], "|", json.dumps(r["detail"], default=plain))
    print(f"{out['checks'] - len(bad)}/{out['checks']} checks pass")
    sys.exit(bool(bad))


if __name__ == "__main__":
    main()
