"""Release force of the coupler: field solution, loads by hand calculation, settings chart.

    python force.py              writes force.json and setting.png, about 20 s

The magnet and bolt head are solved as bodies of revolution (finite elements, saturating steel; the hexagon is a disc of
equal area). A magnet maker's own calculator gives about 0.85 of this for the same magnets, so NOMINAL uses that.
None of this replaces the pull test: a real coupler is expected between LOW and HIGH times the solution.
"""

import json
from concurrent.futures import ProcessPoolExecutor
from math import exp, pi

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sl
from shapely.geometry import Point
from shapely.geometry import box as rect

import release as r

MU0 = 4e-7 * pi
BR_N45, BR_N42 = 1.345, 1.305                    # middle of supermagnete's ranges, 1.32-1.37 and 1.29-1.32 T
LOW, HIGH = 0.55, 1.0                            # LOW reaches down to VENDOR_DIAGRAM
# supermagnete adhesive force calculator, 20 mm iron plate, read 2026-12-29: (diameter, length, Br): {gap mm: N}
VENDOR = {
    (10, 5, BR_N42): {0.3: 18.247, 0.61: 13.901, 1.24: 8.809, 2.5: 3.944, 5.0: 1.128},
    (10, 10, BR_N45): {0.3: 28.302, 0.61: 22.229, 1.24: 14.872, 2.5: 7.201, 5.0: 2.345},
    (12, 6, BR_N45): {0.3: 29.695, 0.61: 23.466, 1.24: 15.686, 2.5: 7.966, 5.0: 2.786},
}
VENDOR_DIAGRAM = {1.0: 0.70 * 9.81}              # 10 x 5 N42, read off the FAQ picture: lower than their calculator
BOLT_HEAD = (r.BOLT_AF * (3**0.5 / 2 / pi) ** 0.5, r.BOLT_K, 2.7, r.BOLT_L)  # head radius and height, shank radius and length
PLATE = (30.0, 20.0, 0.0, 0.0)


def axis(marks, h, far):
    marks = sorted(set(np.round(marks, 6)))
    pts = [np.array(marks[:1])] + [np.linspace(a, b, max(2, int(np.ceil((b - a) / h))) + 1)[1:] for a, b in zip(marks, marks[1:])]
    up, down, s, t = [marks[-1]], [marks[0]], h, h
    while up[-1] < far:
        s *= 1.25
        up.append(up[-1] + s)
    while down[-1] > -far:
        t *= 1.25
        down.append(down[-1] - t)
    return np.concatenate([down[:0:-1], *pts, up[1:]])


def field(gap, mag=(r.MAG_D / 2, r.MAG_L), br=BR_N45, arm=BOLT_HEAD, h=0.2):
    """Pull in N from the Maxwell stress half way across the gap, and the field there on the axis in T."""
    (mr, ml), (ar, at, sr, sh) = mag, arm
    rs = axis([0, mr, ar, mr + 1] + ([sr] if sr else []), h, 60.0)
    rs = np.concatenate([[0.0], rs[rs > 1e-9]])
    zs = axis([-ml - 1, -ml, 0, gap / 2, gap, gap + at, gap + at + sh, gap + at + sh + 1], h, 60.0)
    dr, dz = np.diff(rs)[:, None] * 1e-3, np.diff(zs)[None, :] * 1e-3
    R, Z = np.meshgrid((rs[1:] + rs[:-1]) / 2, (zs[1:] + zs[:-1]) / 2, indexing="ij")
    rr = R * 1e-3
    magnet = (R < mr) & (Z > -ml) & (Z < 0)
    steel = ((R < ar) & (Z > gap) & (Z < gap + at)) | ((R < sr) & (Z > gap) & (Z < gap + at + sh))
    mu = np.where(magnet, 1.05 * MU0, np.where(steel, 2000 * MU0, MU0))
    nr, nz = len(rs), len(zs)
    i, j = np.meshgrid(np.arange(nr - 1), np.arange(nz - 1), indexing="ij")
    n = [i * nz + j, (i + 1) * nz + j, (i + 1) * nz + j + 1, i * nz + j + 1]
    kr = np.array([[2, -2, -1, 1], [-2, 2, 1, -1], [-1, 1, 2, -2], [1, -1, -2, 2]]) / 6
    kz = np.array([[2, 1, -1, -2], [1, 2, -2, -1], [-1, -2, 2, 1], [-2, -1, 1, 2]]) / 6
    load = np.zeros(nr * nz)
    for k, s in enumerate((-1, 1, 1, -1)):
        np.add.at(load, n[k].ravel(), (np.where(magnet, br / (1.05 * MU0), 0) * s * dz / 2).ravel())
    edge = np.zeros((nr, nz), bool)
    edge[[0, -1]] = edge[:, [0, -1]] = True
    free = np.flatnonzero(~edge.ravel())
    rows = np.concatenate([n[a].ravel() for a in range(4) for _ in range(4)])
    cols = np.concatenate([n[b].ravel() for _ in range(4) for b in range(4)])
    for _ in range(200):                         # small damped steps: saturated steel diverges with large ones
        nu = 1 / (mu * rr)
        vals = np.concatenate([(nu * (kr[a, b] * dz / dr + kz[a, b] * dr / dz)).ravel() for a in range(4) for b in range(4)])
        K = sp.csr_matrix((vals, (rows, cols)), shape=(nr * nz,) * 2)[free][:, free].tocsc()
        psi = np.zeros(nr * nz)
        psi[free] = sl.spsolve(K, load[free])
        P = psi.reshape(nr, nz)
        bz = (P[1:, :-1] + P[1:, 1:] - P[:-1, :-1] - P[:-1, 1:]) / 2 / dr / rr
        bi = -(P[:-1, 1:] + P[1:, 1:] - P[:-1, :-1] - P[1:, :-1]) / 2 / dz / rr
        B = np.maximum(np.hypot(bz, bi), 1e-9)
        want = B / (B / (2000 * MU0) + 4000 * (B / 2.0) ** 14)  # mild steel, saturating near 2 T
        change = np.abs(want[steel] / mu[steel] - 1).max()
        mu = np.where(steel, mu * (want / mu) ** 0.12, mu)
        if change < 0.02:
            break
    else:
        raise RuntimeError(f"steel did not converge at gap {gap}")
    k = np.searchsorted(zs, gap / 2)
    pull = [np.sum((bz[:, q] ** 2 - bi[:, q] ** 2) / (2 * MU0) * 2 * pi * rr[:, 0] * dr[:, 0]) for q in (k - 1, k)]
    return float(np.mean(pull)), float((bz[0, k - 1] + bz[0, k]) / 2)


def vendor_job(row):
    (d, length, br), gap, want = row
    return {"magnet": f"{d} x {length}", "gap": gap, "maker_n": want, "solution_n": round(field(gap, (d / 2, length), br, PLATE)[0], 2)}


def solve(gap):
    return field(gap)[0]


# ---------------------------------------------------------------- hand calculations
# 6 V stall plus 10 percent. Upper screening load, never a setpoint.
STALL_NMM = 16.5 * 98.0665 * 1.10
PORTS = json.loads((r.HERE.parent / "desk/rack.json").read_text())["ports"]
RACK_RADIUS = {"curl": PORTS["index_flex"]["radius"], "splay": PORTS["index_side"]["radius"]}


def loads(trip):
    stall = {k: STALL_NMM / v for k, v in RACK_RADIUS.items()}
    slot = r.LINE_SLOT / 2                       # the open slot behind the sheath end takes away part of its ring
    hole = Point(0, 0).buffer(slot, 64).union(rect(-slot, 0, slot, 5))
    ledge = Point(0, 0).buffer(r.SHEATH_OD / 2, 64).difference(Point(0, 0).buffer(r.SHEATH_ID / 2, 64)).difference(hole).area
    seat = 2 * (r.PIN_L / 2 - r.TUNNEL) * r.PIN_D
    span = 2 * r.TUNNEL + (r.PIN_L / 2 - r.TUNNEL) / 2
    wall = (r.W - 2 * r.TUNNEL) * (r.BELOW + r.TOP)
    m = BR_N45 / MU0 * pi / 4 * r.MAG_D**2 * r.MAG_L * 1e-9
    side = lambda d: 3 * MU0 * m * m / (4 * pi * (d * 1e-3) ** 4)
    arm = r.TOTAL_H + 0.6 * r.TAB_UP - r.AXIS_Z  # push point above the magnet axis
    mu = 0.35
    push = lambda f: f / (1 - 2 * mu * arm / r.HAND_L)
    return {
        "servo_stall_n": {k: round(v) for k, v in stall.items()},
        "stall_on_drive_shuttle": {
            k: {"dowel_bending_mpa": round(f * span / 4 / (pi * r.PIN_D**3 / 32)), "plastic_under_dowel_mpa": round(f / seat, 1),
                "shuttle_on_end_wall_mpa": round(f / wall, 1)} for k, f in stall.items()},
        "sheath_end": {"area_mm2": round(ledge, 2), "mpa_at_trip": round(trip / ledge, 1), "mpa_at_12n": round(12 / ledge, 1), "mpa_at_20n": round(20 / ledge, 1)},
        "tab": {"friction": mu, "push_n_no_line_tension": round(push(trip), 1), "jams_above_friction": round(r.HAND_L / 2 / arm, 2),
                "root_mpa": round(push(trip) * (r.TOTAL_H + 0.6 * r.TAB_UP - r.AXIS_Z - r.TOP) / (2 * r.POST_X * r.SHOULDER**2 / 6), 1)},
        "magnet_moment_am2": round(m, 2),
        "stray_field_mt": {str(d): round(2e-7 * m / (d * 1e-3) ** 3 * 1e3, 2) for d in (50, 100, 150)},
        "neighbour_magnet_n": {str(d): {"sideways": round(side(d), 2), "along_line_max": round(0.643 * side(d), 2)} for d in (22, 28)},
        "hand_tension_if_finger_is_forced_open": {f"mu {q}, 180 deg": round(trip * exp(q * pi), 1) for q in (0.04, 0.12, 0.21)},
    }


def chart(data, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ink, soft, grid, blue = "#191919", "#666666", "#e4e4e4", "#257de0"
    plt.rcParams.update({"font.family": "Helvetica", "font.size": 11, "text.color": ink, "axes.labelcolor": soft, "xtick.color": soft, "ytick.color": soft})
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.6), dpi=150, sharey=True)
    rows = data["settings"]
    x = [q["flats"] for q in rows]
    a, b = axes
    a.fill_between(x, [q["low_n"] for q in rows], [q["high_n"] for q in rows], color=blue, alpha=0.14, lw=0)
    a.plot(x, [q["nominal_n"] for q in rows], color=blue, lw=2, solid_capstyle="round")
    a.annotate("best estimate", (12, rows[12]["nominal_n"]), (13, 6.6), color=ink, arrowprops={"arrowstyle": "-", "color": soft, "lw": 0.8})
    a.annotate("where a real one may land", (4, rows[4]["high_n"] - 0.6), (5.6, rows[4]["high_n"] + 1.4), color=ink, arrowprops={"arrowstyle": "-", "color": soft, "lw": 0.8})
    for y, t in ((8, "8 N  highest expected working pull"), (12, "12 N  ceiling until parts are tested")):
        a.axhline(y, color=soft, lw=1.5, dashes=(4, 2.7), zorder=1)
        a.text(19, y + 0.25, t, ha="right", va="bottom", color=soft, fontsize=10, bbox={"facecolor": "white", "edgecolor": "none", "pad": 1, "alpha": 0.85})
    a.set_xlim(0, 19)
    a.set_xticks(range(0, 19, 3))
    a.set_xlabel("bolt screwed in from flush, in flats (6 flats = 1 turn = 1 mm)")
    a.set_ylabel("release force, N")
    a.set_title("Setting the release force", loc="left", color=ink, fontsize=13, fontweight="bold")
    gone = data["after_release"]
    b.plot([q["apart_mm"] for q in gone], [q["pull_n"] for q in gone], color=blue, lw=2, solid_capstyle="round")
    for q in gone:
        if q["apart_mm"] in (1.0, 3.0, 6.0):
            b.plot(q["apart_mm"], q["pull_n"], "o", ms=8, color=blue, mec="white", mew=2)
            b.annotate(f"{q['pull_n']:.1f} N at {q['apart_mm']:.0f} mm", (q["apart_mm"], q["pull_n"]), (q["apart_mm"] + 0.35, q["pull_n"] + 0.7), color=ink)
    b.set_xlim(0, 8)
    b.set_xlabel("distance the shuttles have moved apart, mm")
    b.set_title("Pull left after a release set to 10 N", loc="left", color=ink, fontsize=13, fontweight="bold")
    for q in axes:
        q.set_ylim(0, 20)
        q.set_yticks(range(0, 21, 5))
        q.grid(axis="y", color=grid, lw=1)
        q.set_axisbelow(True)
        q.tick_params(length=0)
        for s in ("top", "right", "left"):
            q.spines[s].set_visible(False)
        q.spines["bottom"].set_color(grid)
    b.tick_params(labelleft=True)
    fig.text(0.01, 0.01, "Calculated, not measured. Set every coupler with a pull test.", color=soft, fontsize=10)
    fig.tight_layout(rect=(0, 0.04, 1, 1), w_pad=3)
    fig.savefig(path)


def main():
    gaps = [r.LIP + k / 6 * r.PITCH_M6 for k in range(20)]
    far = list(np.round(np.arange(4.5, 13.1, 0.5), 2))
    with ProcessPoolExecutor(4) as pool:
        maker = list(pool.map(vendor_job, [(m, g, n) for m, t in VENDOR.items() for g, n in t.items()]))
        near, tail = list(pool.map(solve, gaps)), list(pool.map(solve, far))
        fine = pool.submit(field, 1.8, h=0.1).result()[0]
    scale = float(np.mean([q["maker_n"] / q["solution_n"] for q in maker]))
    pull = lambda g: float(np.exp(np.interp(g, gaps + far, np.log(near + tail)))) * scale
    target = 10.0
    grid = np.linspace(gaps[0], gaps[-1], 2000)
    at = float(grid[np.argmin([abs(pull(g) - target) for g in grid])])
    data = {
        "status": "calculated, not measured",
        "maker_check": maker, "maker_over_solution": round(scale, 3), "mesh_check_1p8mm": {"h_0.2": round(solve(1.8), 3), "h_0.1": round(fine, 3)},
        "settings": [{"flats": k, "recess_mm": round(k / 6, 2), "air_gap_mm": round(g, 2), "low_n": round(LOW * f, 1),
                      "nominal_n": round(scale * f, 1), "high_n": round(HIGH * f, 1)} for k, (g, f) in enumerate(zip(gaps, near))],
        "target_n": target, "nominal_recess_for_target_mm": round(at - r.LIP, 2),
        "n_per_flat_at_target": round((pull(at - 1 / 12) - pull(at + 1 / 12)), 2),
        "after_release": [{"apart_mm": float(d), "pull_n": round(pull(at + d), 2)} for d in np.arange(0, 8.01, 0.25)],
        "loads": loads(target),
    }
    (r.HERE / "force.json").write_text(json.dumps(data, indent=1) + "\n")
    chart(data, r.HERE / "setting.png")
    print("scale", data["maker_over_solution"], [round(q["maker_n"] / q["solution_n"], 2) for q in maker])
    print(*data["settings"][::3], sep="\n")
    print(data["mesh_check_1p8mm"], "recess", data["nominal_recess_for_target_mm"], "per flat", data["n_per_flat_at_target"])
    print(json.dumps(data["loads"], indent=1))


if __name__ == "__main__":
    main()
