"""Measure the committed pads: under the film, against every moving part, against the lines, and pressed by the bottle.

    python check.py                                   # under a minute, exits 1 on a failure, writes report.json
    python check.py --with ../distal/changes.json     # also swap in other packages' parts (repeatable, nothing written)
    python check.py --coupon 400 5 2000 0.31          # your foam: area mm2, height mm, grams, drop mm. Seconds, nothing written

Geometry plus a spring-bed estimate of foam squash. No friction, cloth tension, glue or creep.
"""
import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path

import numpy as np
import trimesh as tm

from geometry import CACHE, CONTACT, FILM, HERE, KIN, POSES, bottle_height, first_hit, plain, rigid, signed, skin, to_pad
from hardware.cords import routes
from hardware.poses import ROUTES, route
from rig import NAMES

FAR = 4.0   # clearances beyond this read as 99
CLOSED = ("folded", "fist", "point")
FORCE = {b: 2.0 for b in CONTACT} | {15: 6.5}        # N, the brief: 6.5 at the thumb tip, 1 to 2 elsewhere
FOAM = {"soft": 0.2, "middle": 0.4, "firm": 0.8}     # MPa in compression. Assumed span for craft EVA, not measured
LINES = {n: json.loads((CACHE / f"hardware/parts/{n}.json").read_text()) for n in NAMES}
PADS = {n: (c["bone"], tm.load_mesh(HERE / c["stl"])) for n, c in json.loads((HERE / "changes.json").read_text()).items()}
INFO = json.loads((HERE / "pads.json").read_text())["pads"]
BODY, SOFT = {}, {}


def setup(extra):
    """Rigid parts per bone in the rest pose, with any other package applied. Holes cut elsewhere are ignored (safe side)."""
    parts, soft = rigid(), {}
    for path in extra:
        for n, c in json.loads(Path(path).read_text()).items():
            if c["op"] == "subtract":
                continue
            m = tm.load_mesh(Path(path).parent / c["stl"])
            (soft if c.get("soft") else parts)[n] = (c["bone"], m)
    BODY.clear()
    BODY.update(parts)
    SOFT.clear()
    SOFT.update(soft)


@lru_cache(None)
def cloud(m, step=0.7):
    return np.asarray(tm.remesh.subdivide_to_size(m.vertices, m.faces, step)[0])


def poses():
    """Every step of the four motion routes, and the way from rest to the bottle."""
    out = {}
    for r in ROUTES:
        for a, b, t, q in route(POSES, r, 6):
            out.setdefault(tuple(np.concatenate(list(q.values())).round(3)), (f"{a}>{b} {t:.2f}", q))
    for t in np.linspace(0, 1, 7)[1:]:
        q = {n: (1 - t) * np.asarray(POSES["rest"][n]) + t * POSES["bottle"][n] for n in POSES["rest"]}
        out.setdefault(tuple(np.concatenate(list(q.values())).round(3)), (f"rest>bottle {t:.2f}", q))
    return list(out.values())


@lru_cache(None)
def bounds(m):
    return np.array(m.bounds)


def near(x, m):
    """Signed distance to m, infinite when clearly far away."""
    d = np.full(len(x), np.inf)
    a, b = bounds(m)
    k = np.all((x > a - FAR) & (x < b + FAR), axis=1)
    if k.any():
        d[k] = signed(x[k], m)
    return d


def segments(p, line):
    a, v = line[:-1], np.diff(line, axis=0)
    k = (v**2).sum(1) > 1e-10
    a, v = a[k], v[k]
    t = np.clip(((p[:, None] - a) * v).sum(-1) / (v * v).sum(-1), 0, 1)
    return np.linalg.norm(p[:, None] - a - t[..., None] * v, axis=-1).min()


def motion(job):
    label, q, extra = job
    if not BODY:
        setup(extra)
    t = KIN.transforms(q)
    inv = np.linalg.inv(t)
    lines = routes(KIN, LINES, q)
    out = {}
    for n, (b, m) in PADS.items():
        p = tm.transform_points(cloud(m), t[b])
        r = {"rigid": (np.inf, ""), "pad": (np.inf, ""), "soft": (np.inf, "")}
        for k, (c, g) in BODY.items():
            if c != b:
                r["rigid"] = min(r["rigid"], (near(tm.transform_points(p, inv[c]), g).min(), k))
        for key, group in (("pad", PADS), ("soft", SOFT)):
            for k, (c, g) in group.items():
                if k != n:
                    r[key] = min(r[key], (near(tm.transform_points(p, inv[c]), g).min(), k))
        r["line"] = min(segments(p, v) for v in lines.values())
        out[n] = r
    return label, out


def cover(pose):
    """Room left between the pad top and the inside of the film, per pad."""
    v, tri = skin(pose)
    w = KIN.world(POSES[pose])
    out = {}
    for n, (b, m) in PADS.items():
        q = to_pad(m.vertices, b, KIN.neutral)
        i = INFO[n]
        g = np.stack(np.meshgrid(np.arange(i["across_mm"][0] + .3, i["across_mm"][1], .5), np.arange(i["from_hinge_mm"][0] + .3, i["from_hinge_mm"][1], .5),
                                 indexing="ij"), -1).reshape(-1, 2)
        top = first_hit(q, m.faces, g, 0.0, low=False)
        k = np.isfinite(top)
        gap = first_hit(to_pad(v, b, w), tri, g[k], 2.0) - FILM - top[k]
        out[n] = {"min": np.nanmin(gap), "median": np.nanmedian(gap)}
    return pose, out


def bed(n):
    """Foam springs under the bottle: spots (u, v), foam top and bottom, plastic, bottle face inside the film."""
    b, m = PADS[n]
    i = INFO[n]
    s = 0.25
    g = np.stack(np.meshgrid(np.arange(i["across_mm"][0], i["across_mm"][1], s), np.arange(i["from_hinge_mm"][0], i["from_hinge_mm"][1], s),
                             indexing="ij"), -1).reshape(-1, 2)
    q = to_pad(m.vertices, b, KIN.neutral)
    top, low = (first_hit(q, m.faces, g, 0.0, low=x) for x in (False, True))
    link = BODY[CONTACT[b][0]][1]
    hard = first_hit(to_pad(link.vertices, b, KIN.neutral), link.faces, g, 0.0, low=False)
    h, cos = bottle_height(b, g)
    h, cos = h - FILM, np.clip(cos, 0.2, 1)
    k = np.isfinite(top) & np.isfinite(h) & (top - low > 0.2)
    return {"g": g, "top": top, "low": low, "hard": hard, "h": h, "cos": cos, "k": k, "dA": s * s,
            "free": float((cos * (h - top))[k].min()), "bare": float(np.nanmin(cos * (h - hard)))}


def squeeze(f, x, e):
    """Pressure, squash and strain of every spring once the bottle has moved x mm along its own radius."""
    k = f["k"]
    d = np.clip(f["top"][k] - (f["h"] - x / f["cos"])[k], 0, None)
    strain = np.minimum(d / (f["top"] - f["low"])[k], 0.95)
    # stiffens as the cells close; linear below 40 %
    return e * strain * (1 + np.clip(strain - 0.4, 0, None) * 6), d, strain


def travel_for(f, e, force):
    lo, hi = -3.0, 8.0
    for _ in range(50):
        x = (lo + hi) / 2
        lo, hi = (x, hi) if squeeze(f, x, e)[0].sum() * f["dA"] < force else (lo, x)
    return x


def press(n):
    """Push the bottle square onto the pad until a bed of independent foam springs carries the force."""
    b = PADS[n][0]
    f = bed(n)
    k, g, dA = f["k"], f["g"], f["dA"]
    backed = np.isfinite(f["hard"][k]) & ((f["low"] - f["hard"])[k] < 0.45)
    out = {"free_travel_mm": f["free"], "bare_travel_mm": f["bare"]}
    for name, e in FOAM.items():
        x = travel_for(f, e, FORCE[b])
        p, d, strain = squeeze(f, x, e)
        on = p > 0
        c = (g[k] * p[:, None]).sum(0) / p.sum()
        out[name] = {"squash_mm": d.max(), "peak_strain": strain.max(), "contact_mm2": on.sum() * dA,
                     "mean_kpa": 1000 * FORCE[b] / (on.sum() * dA), "load_on_backed_foam": p[backed].sum() / p.sum(),
                     "bottle_to_plastic_mm": float(np.nanmin(f["cos"] * (f["h"] - x / f["cos"] - f["hard"]))), "centre_uv": c}
    given = to_pad(np.array(CONTACT[b][1])[None], b, KIN.world(POSES["bottle"]))[0, :2]
    out["moved_from_given_point_mm"] = float(np.linalg.norm(out[next(iter(FOAM))]["centre_uv"] - given))
    out["force_n"] = FORCE[b]
    return n, out


def coupon(area, high, grams, drop):
    """A square of the real stack under a known weight gives the modulus; redo the bottle estimate with it."""
    strain = drop / high
    if not 0.02 < strain < 0.4:
        sys.exit("Choose a weight that squashes the stack by 2 to 40 %")
    FOAM.clear()
    FOAM["yours"] = e = grams * 9.81e-3 / area / strain
    print(f"modulus {e:.2f} MPa")
    for n in PADS:
        r = press(n)[1]
        y = r["yours"]
        print(f"{n:20}{r['force_n']:4.1f} N  squash {y['squash_mm']:.2f} mm ({y['peak_strain']:.0%})  bottle to plastic {y['bottle_to_plastic_mm']:.2f} mm"
              + ("  TOO SOFT" if y["peak_strain"] > 0.5 else ""))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--with", dest="extra", type=Path, action="append", default=[])
    ap.add_argument("--coupon", type=float, nargs=4, metavar=("AREA", "HEIGHT", "GRAMS", "DROP"))
    args = ap.parse_args()
    extra = [p.resolve() for p in args.extra]
    setup(extra)
    if args.coupon:
        return coupon(*args.coupon)
    jobs = [(a, q, extra) for a, q in poses()]
    with ProcessPoolExecutor(6) as pool:
        moves = pool.map(motion, jobs)
        room = pool.map(cover, POSES)
        own = {n: min(near(cloud(m), g).min() for c, g in BODY.values() if c == b) for n, (b, m) in PADS.items()}
        moves, room = list(moves), dict(room)
    load = dict(press(n) for n in PADS)
    pads = {}
    for n in PADS:
        r = {}
        for key in ("rigid", "pad", "soft"):
            d, who, at = min((m[n][key][0], m[n][key][1], a) for a, m in moves)
            r[key + "_mm"] = {"min": min(d, 99), "part": who, "pose": at}
        r["own_link_mm"] = own[n]
        r["line_mm"] = min(m[n]["line"] for _, m in moves)
        r["under_film_mm"] = {p: room[p][n] for p in POSES}
        r["bottle"] = load[n]
        pads[n] = r
    ok = {}
    for n, r in pads.items():
        opened = [r["under_film_mm"][p]["min"] for p in POSES if p not in CLOSED]
        ok[n] = {"closed solid": bool(PADS[n][1].is_watertight and PADS[n][1].body_count == 1),
                 "not inside its link": r["own_link_mm"] > -0.02,
                 "clear of other parts": r["rigid_mm"]["min"] > 2 * FILM,
                 "clear of other pads": r["pad_mm"]["min"] > 2 * FILM,
                 "clear of other foam": r["soft_mm"]["min"] > 2 * FILM,
                 "clear of lines": r["line_mm"] > 0.25 + 0.5,
                 "inside the outline": min(opened) > 0,
                 "plastic never touches": all(r["bottle"][e]["bottle_to_plastic_mm"] > 0.3 for e in FOAM)}
    rep = {"units": "mm, N, MPa", "poses": len(jobs), "foam_modulus_assumed_mpa": FOAM, "pads": pads, "passed": ok}
    print(f"{len(jobs)} poses")
    print(f"{'pad':20}{'film':>6}{'closed':>8}{'part':>6} {'at':24}{'pad':>6}{'soft':>6}{'line':>6} | travel bare>pad, squash soft/mid/firm, left, area, kPa")
    for n, r in pads.items():
        f = r["under_film_mm"]
        b = r["bottle"]
        print(f"{n:20}{min(f[p]['min'] for p in f if p not in CLOSED):6.2f}{min(f[p]['min'] for p in CLOSED):8.2f}{r['rigid_mm']['min']:6.2f} "
              f"{(r['rigid_mm']['part'] + ' ' + r['rigid_mm']['pose'])[-24:]:24}{r['pad_mm']['min']:6.2f}{r['soft_mm']['min']:6.2f}{r['line_mm']:6.2f} | "
              f"{b['bare_travel_mm']:.2f}>{b['free_travel_mm']:.2f}  {b['soft']['squash_mm']:.2f}/{b['middle']['squash_mm']:.2f}/{b['firm']['squash_mm']:.2f} "
              f"({b['middle']['peak_strain']:.0%})  {b['soft']['bottle_to_plastic_mm']:.2f}  {b['middle']['contact_mm2']:.0f}  {b['middle']['mean_kpa']:.0f}  "
              f"backed {b['middle']['load_on_backed_foam']:.2f}  shift {b['moved_from_given_point_mm']:.1f}")
    if not extra:
        (HERE / "report.json").write_text(json.dumps(plain(rep), indent=1) + "\n")
    bad = [f"{n}: {k}" for n, v in ok.items() for k, x in v.items() if not x]
    if bad:
        sys.exit("FAILED\n" + "\n".join(bad))
    print("all pass")


if __name__ == "__main__":
    main()
