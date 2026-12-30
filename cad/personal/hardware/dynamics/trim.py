"""Find printable trial returns for all six gravity directions, no device commands.

The solver works in mm, radians and N. The check cord is tied just taut at
rest, without changing its route. Fit locally about both requested postures,
quantize to practical clamp marks and widths, then solve the full nonlinear
static balance from loaded.py to assess the result.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import sys
import tempfile

import numpy as np
from scipy.optimize import least_squares

from loaded import C, M, MU, STIFFNESS, Loaded, strap, write

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "elastic"))
import tune  # noqa: E402

sys.path.remove(str(HERE.parent / "elastic"))

S = tune.S
POSES = ("rest", "fist")
GRAVITY = tuple(M.GRAVITY)
# Keep a slack 0.5 mm braid clear of the closing jaw (wear/report.json).
# These are goals in the local fit. The nonlinear sweep has the last word.
SOFT_LIMIT = np.array([84.8, 94.5, 68.5])
# Under the example linear fit, keep 1.5 degrees clear of a 0.5 mm
# slack-line pinch on closure. Refit these offsets after a coupon test.
BACKOFF = {"index": 0.3, "middle": 0.4, "ring": 0.4}
# Centre the worst up/down posture error at the index PIP.
REST_BIAS = {"index": 0.17}


class Linearized:
    def __init__(self, f, label):
        self.f = f
        self.label = label
        self.s = f.s[label]
        q = self.q = f.q[label]
        self.to_curl = f.ref - f.path(self.s, tuple(q))[0]
        self.arc = f.path(self.s, tuple(q))[1]
        self.ideal_pull = f.at(label, MU)[1]

        def obs(a):
            _, lever, wrap = f.path(self.s, tuple(a))
            _, arms = f.returns(a)
            return np.vstack(
                [
                    lever * np.exp(-MU * wrap),
                    arms,
                    *(f.bias(self.s, a, up) for up in GRAVITY),
                ]
            )

        def tip(a):
            return C.analytic(f.g, self.s, a)[1]

        def grad(fn):
            step = 0.12
            return np.stack(
                [
                    (fn(q + h) - fn(q - h)) / (2 * np.radians(step))
                    for h in np.eye(len(q)) * step
                ],
                axis=-1,
            )

        self.pull, self.arm, *grav = obs(q)
        self.grav = np.array(grav)
        self.dp, self.da, *dgrav = grad(obs)
        self.dg = np.array(dgrav)
        self.dx = grad(tip)
        self.u = f.tie.arms(q) if len(q) == 3 else np.zeros_like(q)
        self.h = f.tie(q) - f.l0 if len(q) == 3 else 0.0

    def residual(self, tension, force, rate):
        # Equilibrium linearized at q. Eliminate the three rotation changes
        # and solve the piecewise series braid/spring extension exactly.
        K = (
            STIFFNESS * np.outer(self.pull, self.arc)
            - tension * self.dp
            + self.da * force[:, None]
            + np.diag(self.arm**2 * rate)
            + self.dg
        )
        rhs = tension * self.pull - self.arm * force - self.grav
        ab = np.linalg.solve(
            K, np.stack((rhs, np.broadcast_to(self.u, rhs.shape)), axis=2)
        )
        a, b = ab[:, :, 0], ab[:, :, 1]
        room = b @ self.u + 1 / strap.BRAID_K
        dist = self.h + a @ self.u
        spring = strap.spring_for(self.f.n)
        knee, rate_sp = spring["initial"], spring["rate"]
        check = np.where(
            dist <= knee * room,
            np.maximum(dist, 0) / room,
            knee + (dist - knee * room) / (room + 1 / rate_sp),
        )
        dq = a - check[:, None] * b
        tip = dq @ self.dx.T
        # Approximations are useful close to the pose. Reject the attractive
        # but unachievable solutions beyond stops or near a soft mode.
        ang = np.degrees(dq)
        hi = SOFT_LIMIT if len(self.q) == 3 else self.f.hi
        beyond = self.q + ang - np.clip(self.q + ang, self.f.lo, hi)
        weight = 1.35 if self.label == "rest" else 1.0
        return np.r_[
            weight * tip.ravel() / 3,
            ang.ravel() / 5,
            beyond.ravel(),
            np.maximum(check - knee, 0),
            4 * (tension / self.ideal_pull - 1),
        ]


def quantize(area):
    # The wider legacy shapes can nearly fill a nominal 1.49 mm sliced
    # return passage. Restrict section dimensions at lands AND tapers.
    for layers in (4, 3, 2):
        width = S.EDGE + area / (layers * S.LAYER)
        if 0.70 - 1e-6 <= width <= (1.03 if layers == 2 else 0.94) + 1e-6:
            return layers, round(width, 2)
    raise ValueError("no printable section", area)


def fitted_forces(specs, gaps, secs, curve):
    """Exact series compliance of the stepped prism the slicer actually sees.

    Integrate 1/A over constant-height, linearly tapered runs. Split each
    one across clamp marks before taking the log mean. The rigid knot and
    the part to trim off have zero working length.
    """
    if not np.isinf(curve.c) or curve.dead or curve.E <= 0:
        raise ValueError("the print fit assumes a positive linear modulus")
    prof, marks = S.profile(gaps, secs)
    if len(specs) != len(secs) or len(marks) != len(specs):
        raise ValueError("wrong number of clamp stations")
    out = []
    for spec, start, end in zip(specs, [0] + marks[:-1], marks, strict=True):
        total, length = 0.0, 0.0
        for (a, w0, n), (b, w1, m) in zip(prof, prof[1:]):
            x, y = max(a, start), min(b, end)
            if b < a or (a != b and m != n):
                raise ValueError("nonphysical layer transition")
            if x >= y:
                continue
            k = (S.area(w1, n) - S.area(w0, n)) / (b - a)
            area = S.area(w0, n) + k * (x - a)
            total += (
                (y - x) / area if abs(k) < 1e-10 else np.log1p(k * (y - x) / area) / k
            )
            length += y - x
        if abs(length - (end - start)) > 1e-6 or total <= 0:
            raise ValueError("incomplete span")
        out.append(np.maximum(0, np.array(spec["length"]) - length) * curve.E / total)
    return np.asarray(out)


def sections(rows):
    return [(r["layers"], r["width_mm"]) for r in rows]


def fit(f, curve):
    specs = S.spans(f.n)
    targets = [Linearized(f, label) for label in POSES]
    init = np.array([t.ideal_pull for t in targets])
    length = np.array([s["length"] for s in specs])
    straight = np.array([s["straight"] for s in specs])
    n = len(specs)
    # At full payout each unloaded return must resist gravity on its own.
    # Add clearance to avoid a nearly slack span at the clamp.
    seat = f.q["straight"]
    straight_len, straight_arm = f.returns(seat)
    grav = np.max([-f.bias(f.s["straight"], seat, u) for u in GRAVITY], axis=0)
    need = grav / straight_arm + 0.12

    sec = None

    def residual(x):
        gaps, areas, pulls = x[:n], x[n : 2 * n], x[-2:]
        if sec is None:
            forces = tune.achieved(specs, gaps, areas, curve)
        else:
            profile = [(k, a / (k * S.LAYER) + S.EDGE) for (k, _), a in zip(sec, areas)]
            forces = fitted_forces(specs, gaps, profile, curve)
        rate = np.diff(forces, axis=1).ravel() / np.diff(length, axis=1).ravel()
        return np.r_[
            *(
                t.residual(p, force, rate)
                for t, p, force in zip(targets, pulls, forces.T)
            ),
            8
            * np.maximum(need - forces[:, 0] + rate * (length[:, 0] - straight_len), 0),
            10 * np.maximum(straight / gaps - 1.16, 0),
            4 * np.maximum(forces[:, 1] - 9.0, 0),
        ]

    lo = np.r_[0.76 * straight, np.full(n, S.area(0.70, 2)), init * 0.65]
    hi = np.r_[straight - 0.4, np.full(n, S.area(0.94, 4)), init * 1.15]
    L, A, _ = S.solve(specs, curve, bounds=(S.area(0.70, 2), S.area(0.94, 4)))
    x0 = np.clip(np.r_[L, A, init], lo, hi)
    x = least_squares(residual, x0, bounds=(lo, hi), max_nfev=80, x_scale="jac").x
    sec = [quantize(a) for a in x[n : 2 * n]]
    x[n : 2 * n] = [S.area(w, k) for k, w in sec]
    x[:n] = np.clip(
        np.round(x[:n], 1), np.ceil(10 * lo[:n]) / 10, np.floor(10 * hi[:n]) / 10
    )

    # Optimize the remaining settings with actual quantized sections.
    def adjust(z):
        return residual(np.r_[x[:-2], z])

    x[-2:] = least_squares(adjust, x[-2:], bounds=(lo[-2:], hi[-2:])).x
    for _ in range(3):
        for i in range(2 * n):
            b = 0.1 if i < n else 0.01 * S.LAYER * sec[i - n][0]
            tries = [x.copy() + b * np.eye(len(x))[i] * v for v in (-1, 0, 1)]
            if i >= n:
                layer = sec[i - n][0]
                tries = [
                    t
                    for t in tries
                    if S.area(0.70, layer) - 1e-8
                    <= t[i]
                    <= S.area(1.03 if layer == 2 else 0.94, layer) + 1e-8
                ]
            x = min(
                (t for t in tries if np.all(t >= lo - 1e-6) and np.all(t <= hi + 1e-6)),
                key=lambda t: np.linalg.norm(residual(t)),
            )
        x[-2:] = least_squares(adjust, x[-2:], bounds=(lo[-2:], hi[-2:])).x
    secs = [
        (k, round(a / (k * S.LAYER) + S.EDGE, 2))
        for (k, _), a in zip(sec, x[n : 2 * n])
    ]
    gaps = x[:n].round(1)
    areas = np.array([S.area(w, k) for k, w in secs])
    if not all(
        0.70 <= w <= (1.03 if k == 2 else 0.94) and k in (2, 3, 4) for k, w in secs
    ):
        raise ValueError("Oversize strand", secs)
    F = fitted_forces(specs, gaps, secs, curve).T
    f.set_forces(*F)
    rows = []
    for i, (k, w) in enumerate(secs):
        rows.append(
            dict(
                span=specs[i]["span"],
                layers=k,
                width_mm=w,
                mark_gap_mm=float(gaps[i]),
                laid_mm2=round(areas[i], 4),
                straight_extension_mm=round(straight[i] - gaps[i], 3),
                strain_at_stop=round(specs[i]["stop"] / gaps[i] - 1, 3),
                rest_N=round(F[0, i], 3),
                fist_N=round(F[1, i], 3),
            )
        )
    position = {
        t.label: round(t.to_curl + p / STIFFNESS, 3) for t, p in zip(targets, x[-2:])
    }
    position["fist"] = round(position["fist"] - BACKOFF.get(f.n, 0), 3)
    position["rest"] = round(position["rest"] + REST_BIAS.get(f.n, 0), 3)
    position["straight"] = round(f.at("straight", MU)[3] - 0.6, 3)
    return rows, position


def design(args):
    name, mod, output, save, slicer = args
    f = Loaded(name)
    rows, position = fit(f, S.Curve(mod))
    cord = strap.fitted_for(name) if name != "thumb" else strap.NONE
    modes = {}
    for label, p in position.items():
        cases = {u: f.settle(label, p, u, MU, cord) for u in GRAVITY}
        modes[label] = dict(
            spring_displacement_mm=p,
            results=cases,
            worst_tip_error_mm=max(r["tip_error_mm"] for r in cases.values()),
            worst_angle_deg=round(
                max(max(abs(r["angles_deg"] - f.q[label])) for r in cases.values()), 3
            ),
            peak_N=max(r["desk_N"] for r in cases.values()),
        )
    other = {
        str(mu): f.settle("rest", position["rest"], "palm_down", mu, cord)
        for mu in (-MU, 0.04, 0.21)
    }
    # Keep the geometry and the desk positions fixed while changing a
    # single unknown. These are sensitivity checks, not tolerance ratings.
    gaps = np.array([r["mark_gap_mm"] for r in rows])
    sensitivity = {}
    for factor, shift in [(1.0, 0.2), (1.0, -0.2), (0.9, 0), (1.1, 0)]:
        marks = gaps.copy()
        if shift:
            marks[0] += shift
            marks[1] -= shift
        forces = fitted_forces(
            S.spans(name), marks, sections(rows), S.Curve(mod * factor)
        )
        f.set_forces(*forces.T)
        cases = [
            f.settle(label, position[label], u, MU, cord)
            for label in POSES
            for u in ("palm_down", "palm_up")
        ]
        sensitivity[f"modulus_x{factor:g}__first_mark_{shift:+g}_mm"] = dict(
            rest_error_mm=[r["tip_error_mm"] for r in cases[:2]],
            fist_error_mm=[r["tip_error_mm"] for r in cases[2:]],
            peak_N=max(r["desk_N"] for r in cases),
        )
    report = dict(
        spans=rows,
        spring=strap.spring_for(name)["part"] if name != "thumb" else None,
        cases=modes,
        other_friction_palm_down=other,
        sensitivity_palm_down_up=sensitivity,
    )
    print(
        name,
        [
            (k, m["worst_tip_error_mm"], m["worst_angle_deg"], m["peak_N"])
            for k, m in modes.items()
        ],
        [v["tip_error_mm"] for v in other.values()],
        flush=True,
    )
    if save:
        tune.OUT = output
        stem = f"balanced_{name}"
        tune.save(
            stem,
            name,
            rows,
            f"BENCH STUDY   /   Assumes {mod:g} MPa, linear. Verify coupons before fitting.",
        )
        if slicer:
            sys.path.insert(0, str(HERE.parent / "elastic"))
            import slicing

            slicing.HERE = output
            prof = S.profile(
                [r["mark_gap_mm"] for r in rows],
                [(r["layers"], r["width_mm"]) for r in rows],
            )[0]
            with tempfile.TemporaryDirectory(prefix="tune_") as tmp:
                rep = slicing.plate(stem, {output / (stem + ".stl"): prof}, Path(tmp))
            actual = rep["strands"][stem]
            diagonal = max(np.hypot(w, n * S.LAYER) for _, w, n in prof)
            actual["largest_diagonal_mm"] = round(float(diagonal), 4)
            if (
                not rep["project_clean"]
                or rep["settings_not_taken"]
                or diagonal > 1.24
                or actual["weakest_vs_thinner_side"] < 0.95
                or actual["constant_sections"]["worst_error_pct"] > 5
            ):
                raise ValueError(rep)
            report["slicer"] = rep
    return name, report


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--slope", type=float, default=62.0)
    ap.add_argument("--output", type=Path, default=HERE.parent / "elastic/balanced")
    ap.add_argument("--cad", action="store_true")
    ap.add_argument("--slice", action="store_true")
    ap.add_argument("digits", nargs="*")
    o = ap.parse_args()
    if not 20 <= o.slope <= 100:
        ap.error("the trial fit covers measured slopes of 20 to 100 MPa")
    if o.output == ap.get_default("output") and (
        o.slope != 62 or o.digits or not o.slice
    ):
        o.output = HERE.parents[1] / "out" / "return_study"
    names = o.digits or M.NAMES
    if not set(names) <= set(M.NAMES) or len(set(names)) != len(names):
        ap.error("unknown or duplicate digit")
    out = o.output.resolve()
    out.mkdir(exist_ok=True, parents=True)
    args = [(n, o.slope, out, o.cad or o.slice, o.slice) for n in names]
    with ProcessPoolExecutor(max_workers=min(4, len(names))) as pool:
        results = dict(pool.map(design, args))
    write(
        out / "screen.json",
        dict(
            scope="Alternate returns with just-taut passive cords on the four long fingers. Side angles held. Smooth sliding during closure. No load, glove, hinge friction or bench data.",
            assumed_linear_MPa=o.slope,
            sliding_mu=MU,
            stiffness_N_per_mm=STIFFNESS,
            backoff_mm=BACKOFF,
            rest_bias_mm=REST_BIAS,
            digits=results,
        ),
    )


if __name__ == "__main__":
    main()
