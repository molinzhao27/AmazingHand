"""Quasi-static screen of a tensioned finger, including guide-edge contact.

Run directly from cad/personal. Complements the independent MuJoCo forward
model. One measured or assumed setting per digit, only one long flexor,
the real mass distribution and a separate elastic return span at each pin.
Side axis held at the specified angle. No motor commands are generated.
"""

from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
import sys

import mujoco
import numpy as np
from scipy.optimize import root, least_squares

import model as M
import acceptance as A
import check as C
from hardware.anchors import extension_limit
from hardware.frames import JOINT_LIMITS, ROOT, write
from hardware.synchronizer import strap
from hardware.wear import paths, travel
from hardware.cords import length
from rig import apply

MU = 0.12  # nominal assumption during motion, not an assertion about a material
STIFFNESS = 2.5  # effective N/mm at the desk incl. sleeve and braid
G = 9.81
POSES = A.POSES
BEND_TARGETS = ("rest", "fist", "straight")
SLEEVE = json.loads((ROOT / "layout/layout.json").read_text())["lines"]


class Loaded:
    def __init__(self, name):
        self.n = name
        self.key = name + "_flex"
        self.b = A.trimmed(A.REFERENCE_K)
        self.g = self.b.geo[name]
        self.h = travel.kin()
        self.rims = paths.rounded(self.h, self.key)
        self.sleeve = SLEEVE[self.key]["turn_deg"]
        self.d = self.g.dims
        self.joints = M.hinges(name)
        self.indices = np.array([self.b.m.joint(j).dofadr[0] for j in self.joints])
        self.lo = np.array([extension_limit(name, j) for j in range(self.d.n)])
        self.hi = JOINT_LIMITS[name].astype(float)
        self.q = {p: POSES[p][name][1:] for p in BEND_TARGETS}
        self.s = {p: POSES[p][name][0] for p in BEND_TARGETS}
        self.ref = self.path(self.s["rest"], tuple(self.q["rest"]))[0]
        self.el0 = np.array(
            [
                self.b.d.tendon(t + "_elastic").length[0] / M.MM
                - M.digit.elastic_at(self.d, i, a)[0]
                for i, (t, a) in enumerate(zip(self.joints, self.q["rest"]))
            ]
        )
        self.trial = json.loads(
            (ROOT / "elastic/out" / f"trial_{name}.json").read_text()
        )["spans"]
        self.trial_force = [
            np.array([row[p + "_n"][1] for row in self.trial]) for p in ("rest", "fist")
        ]
        if self.d.n == 3:
            self.tie = strap.Path3(self.d)
            self.l0 = self.tie(self.q["rest"])
        self.set_forces(*self.trial_force)

    def set_forces(self, t0, t1):
        a, z = (self.returns(self.q[k])[0] for k in ("rest", "fist"))
        self.rate = (t1 - t0) / (z - a)
        self.free = a - t0 / self.rate
        if self.rate.min() <= 0 or self.free.min() <= 0:
            raise ValueError((self.n, "unusable elastic", self.rate, self.free))

    def returns(self, q):
        v, arm = np.array([M.digit.elastic_at(self.d, i, a) for i, a in enumerate(q)]).T
        return self.el0 + v, arm

    def bias(self, side, q, direction):
        b = self.b
        b.m.opt.gravity[:] = np.array(M.GRAVITY[direction]) * G
        b.d.joint(self.n + "_side").qpos[0] = np.radians(side)
        b.d.qpos[self.indices] = np.radians(q)
        mujoco.mj_forward(b.m, b.d)
        return b.d.qfrc_bias[self.indices] / M.MM

    @lru_cache(maxsize=4096)
    def path(self, side, angles):
        # The physical extension stop can be one degree beyond the visual open
        # angle. This solver stays within that stop even for a slack cable.
        q = np.asarray(angles)
        if np.any(q < self.lo - 1e-6) or np.any(q > self.hi + 1.0e-6):
            raise ValueError((self.n, q))
        pose = {**self.h.rest, self.n: np.r_[side, q]}
        T = self.h.world(pose) @ self.h.neutral_inv
        rr = self.rims
        centers = np.array([apply(T[r.bone], r.center) for r in rr])
        axes = np.array([T[r.bone, :3, :3] @ r.axis for r in rr])
        p, _ = paths.taut(centers, axes, np.array([r.radius - paths.LINE for r in rr]))
        arms, turns = travel.moment_arms(self.h, pose, self.key, rr, p)
        if np.min(arms[1:]) <= 0:
            raise ValueError((self.n, angles, "reversed moment"))
        return length(p), arms[1:], np.radians(self.sleeve + turns[1:])

    def at(self, label, mu):
        """The desk force each hinge separately wants at the same target."""
        q, s = self.q[label], self.s[label]
        bias = self.bias(s, q, "palm_down")
        arc, lever, wrap = self.path(s, tuple(q))
        span, arm = self.returns(q)
        at = lever * np.exp(-mu * wrap)
        resist = self.rate * np.maximum(span - self.free, 0.0) * arm + bias
        # Least squares in moments. Negative solutions would require pushing.
        pull = max(0.0, resist @ at / (at @ at))
        return resist / at, pull, (pull * at - bias) / arm, self.ref - arc

    def settle(self, label, stroke, up, mu, cord=strap.NONE, stiffness=STIFFNESS):
        """Close the moment balances with unilateral contact at both stops.

        The unknowns are the three joint angles and one desk force. The
        projected torque residual vanishes at a stop only for the correct
        direction of the contact reaction. mu>0 screens the pulling branch,
        mu<0 the return branch. These are sliding cases, not a stiction law.
        """
        s = self.s[label]
        q0 = self.q[label]

        def equations(x, report=False):
            q = np.clip(x[:-1], self.lo, self.hi)
            arc, lever, wrap = self.path(s, tuple(q))
            distance = stroke + arc - self.ref
            fn = max(0.0, x[-1])
            line = max(0.0, distance * stiffness)
            t = fn * np.exp(-mu * wrap)
            span, arm = self.returns(q)
            ret = self.rate * np.maximum(span - self.free, 0.0)
            bias = self.bias(s, q, up)
            torque = t * lever - ret * arm - bias
            extra = 0.0
            if cord is not strap.NONE:
                extra = cord.force(self.tie(q) - self.l0)
                torque -= extra * self.tie.arms(q)
            if report:
                desired = C.analytic(self.g, s, q0)[1]
                tip = C.analytic(self.g, s, q)[1]
                return dict(
                    angles_deg=q.round(3),
                    tip_error_mm=round(np.linalg.norm(tip - desired), 3),
                    desk_N=round(fn, 3),
                    check_N=round(extra, 3),
                )
            return np.r_[
                x[:-1] - np.clip(q + 2 * torque, self.lo, self.hi), (x[-1] - line) * 5.0
            ]

        x0 = np.r_[
            q0, max(0.0, (stroke + self.path(s, tuple(q0))[0] - self.ref) * stiffness)
        ]
        out = root(equations, x0, options=dict(eps=1.0e-8, xtol=1.0e-6, maxfev=80))
        err = np.linalg.norm(equations(out.x), np.inf)
        if not np.isfinite(err) or err > 0.001:
            candidates = [(err, out.x)]
            for seed in (np.r_[self.lo, 0.0], np.r_[self.lo[0], out.x[1:]], out.x, x0):
                for eps in (1e-4, 1e-6):
                    v = root(
                        equations, seed, options=dict(eps=eps, xtol=1e-7, maxfev=110)
                    )
                    candidates.append((np.linalg.norm(v.fun, np.inf), v.x))
                    if candidates[-1][0] < 0.001:
                        break
                if candidates[-1][0] < 0.001:
                    break
                # Pin down the active set in the presence of stop transitions.
                v = least_squares(equations, seed, diff_step=2e-3, max_nfev=45)
                candidates.append((np.linalg.norm(v.fun, np.inf), v.x))
                if candidates[-1][0] < 0.001:
                    break
            err, x = min(candidates, key=lambda item: item[0])
        else:
            x = out.x
        if not np.isfinite(err) or err > 0.005:
            raise ValueError(
                ("Check residual", self.n, label, up, mu, stroke, err, x, equations(x))
            )
        return equations(x, True) | {"residual": round(float(err), 6)}


def screen(name):
    f = Loaded(name)
    page = {}
    for tag, mu, refit in [
        ("frictionless", 0.0, False),
        ("pulling", MU, False),
        ("retuned", MU, True),
    ]:
        f.set_forces(*f.trial_force)
        pred = {k: f.at(k, mu) for k in BEND_TARGETS}
        if refit:
            f.set_forces(*[pred[k][2] for k in ("rest", "fist")])
        results = page[tag] = {}
        for label in BEND_TARGETS:
            joint, force, revised, travel_mm = pred[label]
            # Straight is reached by paying out extra, never by negative force.
            position = (
                travel_mm + force / STIFFNESS
                if label != "straight"
                else travel_mm - 0.6
            )
            row = results[label] = dict(
                original_joint_desk_N=joint.round(4),
                assumed_travel_mm=round(position, 4),
                revised_return_N=revised.round(4)
                if refit and label != "straight"
                else None,
            )

            def solve(direction, coeff=mu, **kw):
                return f.settle(label, position, direction, coeff, **kw)

            row["free"] = {d: solve(d) for d in M.GRAVITY}
            if name != "thumb":
                row["cord"] = {d: solve(d, cord=strap.fitted_for(name)) for d in M.GRAVITY}
            if tag == "retuned" and label == "rest":
                row["easing"] = solve("palm_down", -mu)
                row["mu_sensitivity"] = {
                    str(m): solve("palm_down", m) for m in (0.04, 0.21)
                }
            if (
                refit
                and label != "straight"
                and row["free"]["palm_down"]["tip_error_mm"] > 0.02
            ):
                raise ValueError("Could not recover calibrated endpoint")
            print(
                name,
                tag,
                label,
                {k: round(float(v["tip_error_mm"]), 1) for k, v in row["free"].items()},
                round(float(force), 2),
                flush=True,
            )
    return name, page


def main():
    names = sys.argv[1:] or M.NAMES
    with ProcessPoolExecutor(max_workers=min(5, len(names))) as pool:
        rows = dict(pool.map(screen, names))
    if len(names) == 5:
        write(
            M.HERE / "loaded.json",
            dict(
                scope="Static balance at fixed side angles. Nominal CAD, sliced mass and trial strand secants. No glove, object, hinge friction or bench data.",
                effective_N_per_mm=STIFFNESS,
                sliding_mu=MU,
                calibration="Frictionless and pulling use trial strand forces and a desk setting fitted to minimize moment errors. Retuned fits independent two-point return forces for pulling. Optional check cords use each digit's guide radii and spring type. Verify spring and cord seating on each print.",
                digits=rows,
            ),
        )


if __name__ == "__main__":
    main()
