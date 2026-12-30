"""Full-range contact sweep of all ten hand-side lines. Run from cad/personal.

python -m hardware.wear.sweep            # about 40 s, writes report.json
python -m hardware.wear.sweep index      # one digit, prints only

Every joint combination on a grid out to the physical limits, plus the preset poses and
their routes. Frictionless line, rounded lips as drawn. Loads are the assumed ones of
hardware/transmission; nothing here is measured.
"""

import itertools
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from digits import digit
from hardware.cords import length, routes
from hardware.anchors import extension_limit
from hardware.frames import JOINT_LIMITS, NAMES, ROOT, Kinematics, write
from hardware.parts import load_interfaces
from hardware.poses import ROUTES, presets, route
from hardware.transmission.budget import LOADS
from hardware.wear import paths, solids

SIDE_N = 4.5  # nominal case of hardware/transmission
PARTS = ("base", "proximal", "middle", "distal")
CORNER = (
    0.35  # a corner is drawn as one point, so its rounding is only judged beyond this
)
CLEAR = 0.15  # least centre distance elsewhere; 0.25 is exact contact


def dense(p, step=0.05):
    pts = [
        np.linspace(a, b, max(2, int(np.linalg.norm(b - a) / step)))
        for a, b in itertools.pairwise(p)
    ]
    return np.vstack(pts)


def by_guide(rr, angle):
    out = {}
    for r, a in zip(rr, angle):
        out[r.guide] = out.get(r.guide, 0.0) + float(a)
    return out


def grid(h, n, kind):
    lo, hi = h.interfaces[n]["limits"]
    if (
        kind == "side"
    ):  # this line ends on the splaying base, so the bends do not move it
        return [np.r_[q, h.rest[n][1:]] for q in np.linspace(lo, hi, 13)]
    axes = [np.linspace(lo, hi, 3)]
    axes += [
        np.linspace(
            max(0.0, extension_limit(n, j)), m, 5 if len(JOINT_LIMITS[n]) == 3 else 9
        )
        for j, m in enumerate(JOINT_LIMITS[n])
    ]
    return [np.array(q) for q in itertools.product(*axes)]


def backing(h, C, rr, p, i, pose):
    """Plastic behind a loaded lip, along the push of the line, 0.4 mm inside the edge."""
    T = h.transforms(pose)
    m = np.linalg.inv(T[rr[i].bone])
    t = np.diff(p[i - 1 : i + 2], axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    push = m[:3, :3] @ (t[1] - t[0])  # force of the line on the lip
    push /= np.linalg.norm(push)
    axis = np.asarray(rr[i].axis)
    q = paths.apply(m, p[i])
    _, body, _ = C.parts[rr[i].part]
    best = []
    for s in (-0.4, 0.4):
        side = push - axis * (push @ axis)
        side /= np.linalg.norm(side)
        hit = body.ray.intersects_location([q + s * axis], [side])[0]
        if not len(hit):
            continue
        d = np.sort((hit - q - s * axis) @ side)
        d = d[np.r_[True, np.diff(d) > 1e-4]] if len(d) else d
        if len(d) > 1 and d[0] < 1.0 and d[1] - d[0] > 0.05:
            best.append(d[1] - d[0])
    return float(min(best)) if best else None


def bind(h, n):
    """Leverage of the bend line and the closing jaw, joint by joint, to the hard limits."""
    key, out = f"{n}_flex", {}
    d = digit.Dims(h.specs[n].lengths, h.specs[n].widths)
    size = lambda q: length(paths.solve(h, key, {**h.rest, n: q})[1])
    for j, name in enumerate(("MCP", "PIP", "DIP") if d.n == 3 else ("MCP", "IP")):
        ang = np.linspace(max(0.0, extension_limit(n, j)), d.flex_max[j], 21)
        arms = []
        for other in (h.rest[n], np.r_[0.0, JOINT_LIMITS[n]]):
            q = np.tile(other, (len(ang), 1)).astype(float)
            q[:, 1 + j] = ang
            arms.append(-np.diff([size(x) for x in q]) / np.radians(np.diff(ang)))
        arms = np.array(arms)
        drawn = [digit.flexor_at(d, j, a)[1] for a in ang]
        # The two slanted palmar faces close to STOP_GAP. Gap at the lip of the mouth.
        lip = np.hypot(d.line_r[j] + digit.CHANNEL_D / 2, digit._guide_y(d, j)[1])
        out[name] = {
            "taut_arm_mm": [round(float(arms.min()), 2), round(float(arms.max()), 2)],
            "drawn_arm_mm": [round(min(drawn), 2), round(max(drawn), 2)],
            "jaw_gap_at_limit_mm": round(
                2 * lip * np.sin(np.radians(digit.STOP_GAP) / 2), 2
            ),
            "jaw_gap_under_line_diameter_above_deg": round(
                d.flex_max[j]
                + digit.STOP_GAP
                - 2 * np.degrees(np.arcsin(paths.LINE / lip)),
                1,
            ),
        }
    return out


def digit_sweep(n):
    h = Kinematics(load_interfaces())
    ps = presets(h)
    names = [f"{n}_{k}" for k in PARTS if not (n == "thumb" and k == "middle")] + [
        "palm_10"
    ]
    names += ["thumb_carrier"] if n == "thumb" else []
    C = solids.Clearance(names)
    out = {}
    for kind in ("flex", "side"):
        key = f"{n}_{kind}"
        load = LOADS[key][1] if kind == "flex" else SIDE_N
        worst, clear = {}, (9.0, None, None)
        poses = [("rest", h.rest[n])] + [(k, v[n]) for k, v in ps.items()]
        poses += [("grid", q) for q in grid(h, n, kind)]
        for label, q in poses:
            pose = {**h.rest, n: q}
            rr, p, _ = paths.solve(h, key, pose)
            a = by_guide(rr, paths.turns(p))
            for g, v in a.items():
                if v > worst.get(g, (0,))[0]:
                    worst[g] = v, label, q
            if (
                label != "grid"
                or kind == "side"
                or np.all(np.isin(q[1:], [0, *JOINT_LIMITS[n]]))
            ):
                pts = dense(p)
                d, who = C(pts, h.transforms(pose))
                far = (
                    np.linalg.norm(pts[:, None] - p[None], axis=2).min(axis=1) > CORNER
                )
                j = np.argmin(np.where(far, d, 9))
                if d[j] < clear[0]:
                    clear = float(d[j]), who[j], np.round(q, 2)
        # Sliding and rubbing work along the preset routes, there and back.
        slide, work, top, thin = {}, {}, {}, {}
        for name in ROUTES:
            before = None
            for _, _, _, pose in route(ps, name, 12):
                pose = {**h.rest, n: pose[n]}
                rr, p, _ = paths.solve(h, key, pose)
                turn = paths.turns(p)
                ang = by_guide(rr, turn)
                seg = np.r_[np.linalg.norm(np.diff(p, axis=0), axis=1), 0.0]
                rest_of_line = np.cumsum(seg[::-1])[::-1]
                tail = {r.guide: x for r, x in zip(rr, rest_of_line)}
                for i, r in enumerate(rr[1:-1], 1):
                    if (
                        r.part != "wrist"
                        and turn[i] > 3
                        and turn[i] > top.get(r.guide, (0,))[0]
                    ):
                        top[r.guide] = float(turn[i]), i, pose
                if before:
                    for g in ang:
                        ds = abs(tail[g] - before[0][g])
                        slide.setdefault((name, g), 0.0)
                        work.setdefault((name, g), 0.0)
                        slide[name, g] += 2 * ds
                        work[name, g] += (
                            2 * ds * load * np.radians((ang[g] + before[1][g]) / 2)
                        )
                before = tail, ang
        for g, (_, i, pose) in top.items():
            rr, p, _ = paths.solve(h, key, pose)
            thin[g] = backing(h, C, rr, p, i, pose)
        rows = {}
        parts = {r.guide: r.part for r in paths.rounded(h, key)}
        for g in parts:
            if g in ("stopper", "wrist slot"):
                continue
            pick = max(ROUTES, key=lambda k: work[k, g])
            v, label, q = worst.get(g, (0, "", None))
            rows[g] = {
                "part": parts[g],
                "wrap_limit_deg": round(v, 1),
                "at": q if q is None else np.round(q, 1),
                "wrap_preset_deg": round(
                    max(
                        (
                            by_guide(*w)[g]
                            for w in [
                                (rr_, paths.turns(p_))
                                for rr_, p_, _ in (
                                    paths.solve(h, key, {**h.rest, n: x[n]})
                                    for x in ps.values()
                                )
                            ]
                        ),
                        default=0,
                    ),
                    1,
                ),
                "push_n": round(2 * load * np.sin(np.radians(min(v, 180)) / 2), 2),
                "one_edge_deg": round(top.get(g, (0,))[0], 1),
                "lip_backing_mm": None if thin.get(g) is None else round(thin[g], 2),
                "slide_mm_per_cycle": round(slide[pick, g], 2),
                "rub_n_mm_per_cycle_mu1": round(work[pick, g], 2),
                "cycle": pick,
            }
        out[key] = {
            "load_n_assumed": load,
            "least_centre_distance_mm": round(clear[0], 3),
            "least_distance_at": [clear[1], clear[2]],
            "guides": rows,
        }
        ends = {}
        for label, x in ps.items():
            pose = {**h.rest, n: x[n]}
            ends[label] = (
                -length(paths.solve(h, key, pose)[1]),
                -length(routes(h, h.interfaces, pose)[key]),
            )
        span = np.ptp(np.array(list(ends.values())), axis=0)
        out[key]["preset_stroke_mm"] = {
            "taut": round(span[0], 2),
            "drawn": round(span[1], 2),
        }
        if kind == "flex":
            ends = [
                length(
                    paths.solve(
                        h,
                        key,
                        {
                            **h.rest,
                            n: ps["straight"][n]
                            if k == 0
                            else np.r_[0.0, JOINT_LIMITS[n]],
                        },
                    )[1]
                )
                for k in (0, 1)
            ]
            out[key]["straight_to_all_limits_mm"] = round(ends[0] - ends[1], 2)
            out[key]["joints"] = bind(h, n)
        if clear[0] < CLEAR:
            print("CHECK", key, clear, flush=True)
    return out, sorted(solids.REFINED)


def main():
    names = sys.argv[1:] or NAMES
    load_interfaces()
    solids.cached_meshes(list(solids.step_parts()))
    lines, refined = {}, set()
    with ProcessPoolExecutor(min(5, len(names))) as pool:
        for o, r in pool.map(digit_sweep, names):
            lines |= o
            refined |= set(r)
    table = [
        (g["rub_n_mm_per_cycle_mu1"], k, n, g)
        for k, v in lines.items()
        for n, g in v["guides"].items()
    ]
    table.sort(key=lambda t: -t[0])
    for w, k, n, g in table:
        print(
            f"{k:12} {n:17} rub {w:7.2f} wrap {g['wrap_preset_deg']:5} limit {g['wrap_limit_deg']:5} edge {g['one_edge_deg']:5} push {g['push_n']:5} back {g['lip_backing_mm']} slide {g['slide_mm_per_cycle']}"
        )
    for k, v in lines.items():
        print(
            k,
            v["least_centre_distance_mm"],
            v["least_distance_at"],
            v["preset_stroke_mm"],
            v.get("joints", ""),
        )
    if len(names) == len(NAMES):
        write(
            ROOT / "wear/report.json",
            {
                "scope": "Frictionless taut centre lines through the printed guide profiles, checked on the committed STEP. Assumed loads, nothing measured.",
                "line_diameter_mm": 2 * paths.LINE,
                "step_parts_meshed_at_finer_angle": sorted(refined),
                "lines": lines,
            },
        )


if __name__ == "__main__":
    main()
