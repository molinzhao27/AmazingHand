"""Structural screening of the printed ten-line palm. CAD only, linear elastic.

    cd cad/personal/hardware/stiffness && python screen.py      # rewrites results.json

Every number scales: deflection with load / modulus, stress with load.
"""

import json
import os
import re
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

for v in ("OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "OMP_NUM_THREADS"):
    os.environ.setdefault(v, "4")

import itertools

import numpy as np
import trimesh as tm
from scipy import ndimage

import fe
import network

HERE = Path(__file__).resolve().parent
HW = HERE.parent
DIGITS = ("index", "middle", "ring", "little", "thumb")
AXES = {"across": 0, "along": 1, "back": 2}
# Nominal printed PETG. Assumed, not measured: replace with the coupon in README.md.
BASE = {
    "fine": 0.35,
    "k": 2,
    "E": 1800.0,
    "ratio": 0.8,
    "wall": 1.7,
    "core": 0.25,
    "hold": "face",
    "shift": 0.0,
    "tie": 0,
    "deep": 0,
}
CASES = {
    "nominal": {},
    # Refinement series. Holding everything below y = 10.5 drops the bulky heel, so 0.525 mm fits.
    # 1.4 mm cubes are not usable: they fuse the 1.6 mm gap between the middle and ring clevises.
    "rails_held_cube_1.05": {"k": 3, "hold": "rails"},
    "rails_held_cube_0.70": {"k": 2, "hold": "rails"},
    "rails_held_cube_0.525": {"fine": 0.2625, "k": 2, "hold": "rails"},
    # Sensitivities, all against cube_1.05
    "cube_1.05": {"k": 3},
    "cube_1.05_shifted": {"k": 3, "shift": 0.5},
    "solid": {"k": 3, "core": 1.0},
    "sparse_core_0.10": {"k": 3, "core": 0.10},
    "walls_1.3mm": {"k": 3, "wall": 1.3},
    "layers_as_stiff": {"k": 3, "ratio": 1.0},
    "layers_half_as_stiff": {"k": 3, "ratio": 0.5},
    "four_screws_only": {"k": 3, "hold": "screws"},
    # Shapes that do not exist in CAD, to rank fixes
    "whatif_tie_5mm": {"k": 3, "tie": 5.0},
    "whatif_rails_2mm_deeper": {"k": 3, "deep": 2.0},
    "whatif_both": {"k": 3, "tie": 5.0, "deep": 2.0},
}


def load_inputs():
    d = json.loads((HW / "assembly/hand_10.json").read_text())
    part = d["parts"]["palm_10"]
    m = tm.load_mesh(HW / "assembly/stl/palm_10.stl")
    m.apply_transform(np.array(part["print_to_hand"]))
    if not m.is_watertight or abs(m.volume - part["volume_mm3"]) > 5:
        raise ValueError("Palm mesh does not match its manifest")
    joints = json.loads((HW / "interfaces.json").read_text())
    poses = json.loads((HW / "assembly/postures.json").read_text())
    tips = {
        k: {n: np.array(p) for n, p in poses[k]["tips_mm"].items()}
        for k in ("rest", "straight")
    }
    lines = {k: np.array(g["path_mm"]) for k, g in d["approach"]["guides"].items()}
    return m, joints, tips, lines


def tie_segments():
    """Hypothetical ties between neighbouring rails, 70 % of the way from elbow to root."""
    p = [
        np.array(network.RAILS[n][1]) * 0.3 + np.array(network.ROOTS[n]) * 0.7
        for n in network.LONG
    ]
    return list(itertools.pairwise(p))


def to_segment(p, a, b):
    t = np.clip((p - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
    return np.linalg.norm(p - a - t[..., None] * (b - a), axis=-1)


def deeper_rail(c, n, more):
    """The same octagon, stretched `more` mm toward the back of the hand."""
    path = np.array([*network.RAILS[n], network.ROOTS[n]], dtype=float)
    x, z = (c[:, i] - np.interp(c[:, 1], path[:, 1], path[:, i]) for i in (0, 2))
    top = z - np.clip(z, 0, more)
    inside = (abs(x) < 4.25) & (top < 3.2) & (abs(x) + top < 4.25 + 3.2 - 1.6)
    return inside & (z > 0) & (c[:, 1] > path[0, 1]) & (c[:, 1] < path[-1, 1])


def supports(kind):
    if kind == "face":
        return lambda p: p[:, 1] < 1e-6
    if kind == "rails":
        return lambda p: p[:, 1] < 10.5 + 1e-6

    def screws(p):
        hold = np.zeros(len(p), bool)
        for x in (-18, 18):
            for z in (-8, 8):
                r = np.hypot(p[:, 0] - x, p[:, 2] - z)
                hold |= (p[:, 1] < 1e-6) & (r < 3.0)
                hold |= (p[:, 1] < 7.0) & (r < 2.2)
        return hold

    return screws


def seats(nodes, joints):
    """Nodes around each dowel, both plates, and its reference point."""
    out = {}
    for n in DIGITS:
        p, a = np.array(joints[n]["pivot"]), np.array(joints[n]["axis"])
        s = (nodes - p) @ a
        r = np.linalg.norm(nodes - p - s[:, None] * a, axis=1)
        ids = np.flatnonzero((r < (3.0 if n == "thumb" else 2.5)) & (abs(s) < 11))
        side = s[ids]
        if len(ids) < 20 or np.ptp(side) < 6:
            raise ValueError((n, "dowel seat not found", len(ids)))
        out[n] = ids, p
    return out


def wrench(force, at, ref):
    return np.r_[force, np.cross(np.asarray(at) - ref, force)]


def build(mesh, joints, opt):
    fe.FINE = opt["fine"]
    solid, lo = fe.fine_grid(mesh, opt["shift"])
    if opt["tie"] or opt["deep"]:
        c = lo + (np.indices(solid.shape).reshape(3, -1).T + 0.5) * fe.FINE
        extra = np.zeros(len(c), bool)
        for a, b in tie_segments() if opt["tie"] else ():
            extra |= to_segment(c, a, b) < opt["tie"] / 2
        for n in network.LONG if opt["deep"] else ():
            extra |= deeper_rail(c, n, opt["deep"])
        solid |= extra.reshape(solid.shape)
    scale = fe.scale_field(solid, opt["wall"], opt["core"])
    D = fe.elasticity(opt["E"], opt["ratio"])
    model = fe.Model(
        fe.coarsen(scale, opt["k"]), lo, opt["k"] * fe.FINE, D, supports(opt["hold"])
    )
    P = np.zeros((3 * len(model.nodes), 30))
    seat = seats(model.nodes, joints)
    for i, n in enumerate(DIGITS):
        ids, ref = seat[n]
        dof = (3 * ids[:, None] + np.arange(3)).ravel()
        P[dof, 6 * i : 6 * i + 6] = fe.spread_load(model.nodes[ids], ref)
    u = model.solve(P)
    C = P.T @ u
    if model.residual > 1e-6 or not np.allclose(C, C.T, rtol=1e-6, atol=1e-9):
        raise ValueError(("Solver check", model.residual))
    return model, seat, u, C, solid, lo


def motion(C, w, digit, at, ref):
    """Movement of a point fixed to that digit's (rigid, locked) finger."""
    i = 6 * DIGITS.index(digit)
    q = C[i : i + 6] @ w
    return q[:3] + np.cross(q[3:], np.asarray(at) - ref)


def tip_table(C, seat, tips):
    out = {}
    for pose in tips:
        for n in DIGITS:
            ref, tip = seat[n][1], tips[pose][n]
            M = np.zeros((3, 3))
            knuckle = []
            for k in range(3):
                w = np.zeros(30)
                i = 6 * DIGITS.index(n)
                w[i : i + 6] = wrench(np.eye(3)[k], tip, ref)
                M[:, k] = motion(C, w, n, tip, ref)
                knuckle.append(np.linalg.norm(motion(C, w, n, ref, ref)))
            i = 6 * DIGITS.index(n)
            val, vec = np.linalg.eigh((M + M.T) / 2)
            out[f"{pose}/{n}"] = {
                **{f"tip_mm_{a}": M[k, k] for a, k in AXES.items()},
                "dowel_mm_when_loaded_at_dowel": {
                    a: C[i + k, i + k] for a, k in AXES.items()
                },
                "tip_mm_worst_direction": val[-1],
                "worst_direction": vec[:, -1]
                * np.sign(vec[np.argmax(abs(vec[:, -1])), -1]),
                "knuckle_mm": dict(zip(AXES, knuckle)),
            }
    return out


def line_wrench(lines, seat, key, tension):
    """Tension in one line: the knuckle guide is pulled along the open run to the heel.
    The sheath reaction at the heel goes into the mount."""
    n = key.split("_")[0]
    w = np.zeros(30)
    i = 6 * DIGITS.index(n)
    _, port, entry = lines[key]
    f = tension * (port - entry) / np.linalg.norm(port - entry)
    w[i : i + 6] = wrench(f, entry, seat[n][1])
    return w


def tip_wrench(tips, seat, n, force, pose="rest"):
    w = np.zeros(30)
    i = 6 * DIGITS.index(n)
    w[i : i + 6] = wrench(np.asarray(force, float), tips[pose][n], seat[n][1])
    return w


def load_cases(lines, tips, seat):
    lw = lambda k, t: line_wrench(lines, seat, k, t)
    tw = lambda n, f, p="rest": tip_wrench(tips, seat, n, f, p)
    cases = {}
    for n in DIGITS:
        cases[f"1N back {n} straight"] = tw(n, [0, 0, 1], "straight")
        cases[f"1N across {n} straight"] = tw(n, [1, 0, 0], "straight")
    for k in lines:
        cases[f"1N line {k}"] = lw(k, 1.0)
    # Flexor pulls of 2 N are the return-tuning bias. 10 N is about grip_n / friction
    # in ../selection/results.json, the hand-side pull for 1 N at a pad.
    cases["bench A: ten lines at 2 N"] = sum(lw(k, 2.0) for k in lines)
    cases["bench B: five flexors 10 N, no contact"] = sum(
        lw(n + "_flex", 10.0) for n in DIGITS
    )
    cases["bench C: five flexors 10 N, 1 N back on every pad"] = cases[
        "bench B: five flexors 10 N, no contact"
    ] + sum(tw(n, [0, 0, 1]) for n in DIGITS)
    cases["bench D: index 10 N line, 1 N back on pad"] = lw("index_flex", 10.0) + tw(
        "index", [0, 0, 1]
    )
    cases["bench E: thumb opposition 20 N"] = lw("thumb_side", 20.0)
    return cases


def region(p):
    """Name a point by the nearest printed feature."""
    if p[1] < 11.4 + 1.5:
        return "heel"
    if p[0] < -26 and p[1] < 32 and p[2] < 4:
        return "thumb fork"
    best = min(
        (min(to_segment(p, *map(np.array, s)) for s in itertools.pairwise(r)), n, r)
        for n, r in ((n, [*network.RAILS[n], network.ROOTS[n]]) for n in network.LONG)
    )
    if p[1] > best[2][-1][1] - 1:
        return best[1] + " clevis"
    if best[0] > 5.5:
        return "cross brace"
    return best[1] + (
        " rail, heel to elbow" if p[1] < best[2][1][1] else " rail, elbow to clevis"
    )


def layer_groups(model, frac=0.5):
    """Separate islands of plastic in each printed layer-plane of cubes."""
    shape = model.cells.max(0) + 3
    grid = np.zeros(shape, bool)
    filled = model.raw > frac
    grid[tuple(model.cells[filled].T)] = True
    index = np.full(shape, -1)
    index[tuple(model.cells.T)] = np.arange(len(model.cells))
    for j in range(shape[1]):
        lab, n = ndimage.label(grid[:, j], np.ones((3, 3)))
        for i in range(1, n + 1):
            yield index[:, j][lab == i]


def section_stress(model, sig, skip, joints):
    """Straight-line fit of layer-opening stress over each printed island: the ordinary
    P/A + M/S stress. It converges with cube size, unlike the peak in a sharp corner."""
    best = {}
    for ids in layer_groups(model):
        if len(ids) < 8 or skip[ids].any():
            continue
        c = model.centers[ids]
        if (
            np.linalg.matrix_rank(
                c[:, [0, 2]] - c[:, [0, 2]].mean(0), tol=0.6 * model.h
            )
            < 2
        ):
            continue
        w = model.scale[ids]
        A = np.c_[np.ones(len(ids)), c[:, [0, 2]] - c[:, [0, 2]].mean(0)]
        fit = np.linalg.solve(A.T @ (A * w[:, None]), A.T @ (sig[ids, 1] * w[:, None]))
        s = A @ fit
        # Out to the real surface: add half a cube of gradient in x and z.
        s = s + model.h / 2 * np.abs(fit[1:]).sum(0)
        name = region(c.mean(0))
        for k in range(sig.shape[-1]):
            v = s[:, k].max()
            if v > best.get((name, k), (-1,))[0]:
                best[name, k] = v, c[np.argmax(s[:, k])]
    return best


def largest_principal(s):
    x, y, z, yz, xz, xy = s.T
    m = (x + y + z) / 3
    j2 = ((x - y) ** 2 + (y - z) ** 2 + (z - x) ** 2) / 6 + yz**2 + xz**2 + xy**2
    a, b, c = x - m, y - m, z - m
    det = a * (b * c - yz**2) - xy * (xy * c - yz * xz) + xz * (xy * yz - b * xz)
    r = np.sqrt(np.maximum(j2, 1e-30) / 3)
    return m + 2 * r * np.cos(np.arccos(np.clip(det / (2 * r**3), -1, 1)) / 3)


def stress_report(model, u, cases, seat, joints):
    W = np.array(list(cases.values())).T
    # Superpose displacements first; far cheaper than storing 30 stress fields.
    sig = model.stress(u @ W)
    held = np.zeros(len(model.nodes), bool)
    for ids, _ in seat.values():
        held[ids] = True
    skip = held[model.conn].any(1) | (model.raw < 0.5)
    use = np.flatnonzero(~skip & (model.centers[:, 1] > 1.5 * model.h))
    fit = section_stress(model, sig, held[model.conn].any(1), joints)
    out = {}
    for k, name in enumerate(cases):
        s = sig[use, :, k]
        first = largest_principal(s)
        top = lambda v: float(np.partition(v, -6)[-6:].mean())  # mean of six cubes
        hot = use[np.argmax(s[:, 1])]
        regions = {r: v for (r, kk), v in fit.items() if kk == k}
        worst = max(regions, key=lambda r: regions[r][0])
        out[name] = {
            "section_layer_opening_MPa": regions[worst][0],
            "where": worst,
            "at_mm": regions[worst][1],
            "local_peak_layer_opening_MPa": top(s[:, 1]),
            "local_peak_region": region(model.centers[hot]),
            "local_peak_principal_MPa": top(first),
            "local_peak_if_layers_stacked_along_back_MPa": top(s[:, 2]),
            "local_peak_if_layers_stacked_across_MPa": top(s[:, 0]),
            "by_region_MPa": {
                r: v[0]
                for r, v in sorted(regions.items())
                if v[0] > 0.1 * regions[worst][0]
            },
        }
    return out


def section_table(solid, lo, mesh):
    """Weakest printed layer outline in each region, straight from the mesh."""
    rows = {}
    f = fe.FINE
    for j in range(int(12.9 / f), solid.shape[1]):
        lab, n = ndimage.label(solid[:, j], np.ones((3, 3)))
        y = (j + 0.5) * f
        for i in range(1, n + 1):
            p = np.argwhere(lab == i) * f
            area = len(p) * f * f
            if area < 6:  # tips of features that are only just starting
                continue
            q = p - p.mean(0)
            I = q.T @ q * f * f + np.eye(2) * area * f * f / 12
            val, vec = np.linalg.eigh(I)
            reach = np.abs(q @ vec).max(0) + f / 2
            c = np.array([lo[0], 0, lo[2]]) + [p[:, 0].mean(), y, p[:, 1].mean()]
            row = {
                "area_mm2": area,
                "least_section_modulus_mm3": (val / reach).min(),
                "center_mm": c,
            }
            name = region(c)
            if (
                name not in rows
                or row["least_section_modulus_mm3"]
                < rows[name]["least_section_modulus_mm3"]
            ):
                rows[name] = row
    return dict(sorted(rows.items()))


def tidy(x):
    if isinstance(x, dict):
        return {k: tidy(v) for k, v in x.items()}
    if isinstance(x, (list, tuple, np.ndarray)):
        return [tidy(v) for v in x]
    if isinstance(x, (float, np.floating)):
        return float(f"{x:.4g}")
    return x.item() if isinstance(x, np.generic) else x


def run_case(name):
    t = time.time()
    mesh, joints, tips, lines = load_inputs()
    opt = BASE | CASES[name]
    model, seat, u, C, solid, lo = build(mesh, joints, opt)
    raw = fe.coarsen(solid.astype(np.float32), opt["k"])
    model.raw = raw[tuple(model.cells.T)]
    cases = load_cases(lines, tips, seat)
    stress = stress_report(model, u, cases, seat, joints)
    full = name == "nominal"
    run = {
        "changed": CASES[name],
        "cubes": len(model.cells),
        "relative_residual": model.residual,
        # 40 % infill by weight; compare the sliced part_grams
        "modelled_mass_g": float(
            fe.scale_field(solid, opt["wall"], 0.4).sum() * fe.FINE**3 * 0.00127
        ),
        "tip_per_1N": tip_table(C, seat, tips),
        "knuckle_and_tip_motion_mm": {
            k: {
                n: [
                    np.linalg.norm(motion(C, w, n, at, seat[n][1]))
                    for at in (seat[n][1], tips["rest"][n])
                ]
                for n in DIGITS
            }
            for k, w in cases.items()
            if k.startswith("bench") or (full and "line" in k)
        },
        "stress": stress
        if full
        else {
            k: {
                q: v[q]
                for q in (
                    "section_layer_opening_MPa",
                    "where",
                    "local_peak_layer_opening_MPa",
                )
            }
            for k, v in stress.items()
            if "straight" in k or "bench" in k
        },
    }
    extra = {}
    if full:
        extra["mesh_volume_mm3"] = mesh.volume
        extra["voxel_volume_mm3"] = solid.sum() * fe.FINE**3
        extra["weakest_layer_outline"] = section_table(solid, lo, mesh)
        piv = {n: np.array(joints[n]["pivot"]) for n in network.LONG}
        beam = network.compliance(
            opt["E"] * opt["ratio"], opt["E"], opt["wall"], opt["core"], piv
        )
        extra["beam_check_tip_mm_per_N_straight"] = {
            n: {
                a: {
                    "beams": float(w @ beam[n] @ w),
                    "solid": run["tip_per_1N"][f"straight/{n}"][f"tip_mm_{a}"],
                }
                for a, k in AXES.items()
                for w in [wrench(np.eye(3)[k], tips["straight"][n], piv[n])]
            }
            for n in network.LONG
        }
    else:
        run["tip_per_1N"] = {
            k: {q: v[q] for q in ("tip_mm_across", "tip_mm_back")}
            for k, v in run["tip_per_1N"].items()
            if k.startswith("straight")
        }
    s = run["tip_per_1N"]
    print(
        name,
        len(model.cells),
        f"{model.residual:.1e}",
        f"{time.time() - t:.0f}s",
        {
            n: tidy([s["straight/" + n]["tip_mm_" + a] for a in ("across", "back")])
            for n in DIGITS
        },
        flush=True,
    )
    return run, extra


def main():
    names = sys.argv[1:] or list(CASES)
    lines = load_inputs()[3]
    report = {"nominal_inputs": BASE, "runs": {}}
    # Four at a time: the nominal run needs about 8 GB, the rest 1 to 6 GB.
    with ProcessPoolExecutor(4) as pool:
        for name, (run, extra) in zip(names, pool.map(run_case, names)):
            report.update(extra)
            report["runs"][name] = run
    report["whatif_tie_center_to_nearest_line_mm"] = {
        f"{l}-{r}": min(
            (
                float(
                    to_segment(
                        a + np.linspace(0, 1, 400)[:, None] * (b - a), g[1], g[2]
                    ).min()
                ),
                k,
            )
            for k, g in lines.items()
        )
        for (l, r), (a, b) in zip(zip(network.LONG, network.LONG[1:]), tie_segments())
    }
    out = (
        HERE / "results.json"
        if names == list(CASES)
        else Path("/tmp/stiffness_partial.json")
    )
    # One line per innermost record keeps the diff readable and the file small.
    text = json.dumps(tidy(report), indent=1)
    out.write_text(
        re.sub(r"[\[{][^\[\]{}]*[\]}]", lambda m: re.sub(r"\n\s*", " ", m[0]), text)
        + "\n"
    )


if __name__ == "__main__":
    main()
