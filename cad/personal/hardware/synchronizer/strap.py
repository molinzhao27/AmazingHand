"""Passive check cord across all three index joints: length law, statics, MuJoCo copy. Units mm, N, deg.

One 0.5 mm braid is knotted in the finger base, passes PALMAR of the MCP pin, climbs diagonally through the
proximal bone, then passes DORSAL of the PIP and DIP pins to a screw in the fingertip bone. Opening the MCP or
bending the PIP or DIP lengthens its path, so it blocks the exchange a single flexor line allows. A small
extension spring in the braid stays shut below its initial tension and opens when an object blocks the MCP.

Masses, guides, dorsal cords, line stiffness and commands are read from ../dynamics, unchanged.
"""

import json
import sys
from functools import lru_cache
from math import acos, hypot, radians, sqrt, tan
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import minimize

HERE = Path(__file__).resolve().parent
PERSONAL = HERE.parents[1]
sys.path[:0] = [str(PERSONAL), str(PERSONAL / "digits"), str(HERE.parent / "dynamics")]
import acceptance as A  # noqa: E402
import check as C  # noqa: E402
import model as M  # noqa: E402
from digits import digit  # noqa: E402

G = 9.81
BRAID = 0.5
CORD_X = 2.3  # sideways, towards the middle finger. Clamp screws of the dorsal cords come from the other side
DIP_Z, DIP_FLOOR = 2.4, 1.75  # cord height either side of the DIP pin, and its groove floor radius
CHILD_DEG = digit.DORSAL_SPLIT + 1  # where a dorsal line enters the next bone, from +Z

# Lee Spring LEM050AB 03 M, music wire. Catalogue values read on 29 Dec 2026. initial = tension at which the coils part.
SPRING = dict(part="Lee Spring LEM050AB 03 M", od=3.51, wire=0.48, free=16.99, max_length=27.79, max_load=12.01,
              rate=0.94, initial=1.77, initial_tol=0.36)
# The little finger has no room for that one. Lee catalogue page 245 (PDF page 10): 1.60 lb, 0.20 lb, 4.10 lb/in, 0.840 in.
# Lee gives +-10 % on the rate and +-0.13 mm on the outside. initial_tol is assumed, in the same proportion as above.
LITTLE_SPRING = dict(part="Lee Spring LE 016A 002 M", od=3.18, wire=0.41, free=12.70, max_length=21.34, max_load=7.12,
                     rate=0.718, initial=0.89, initial_tol=0.18)
BRAID_K = 40.0  # N/mm for 80 mm of braid and its knots. EA 3000 to 8000 N (../transmission) gives 37 to 98 without knots


@lru_cache
def hand():
    b = A.trimmed(A.REFERENCE_K)
    return b, A.targets(b)


def poses(n="index"):
    return {k: np.array(v["angles_deg"][n][1:]) for k, v in A.POST.items()}


class Path3:
    """Cord length for one digit. joints: how many joints it spans (2 = MCP and PIP only)."""

    def __init__(self, d, joints=3):
        self.d, self.joints = d, joints
        self.pip = (d.line_r[1], d.line_r[1] - digit.CHANNEL_D / 2 + BRAID / 2)
        self.dip = (DIP_Z, DIP_FLOOR + BRAID / 2)

    def exit(self, j, z):
        """Mouth of the tunnel on the near side of a dorsal crossing, from the pin."""
        return -sqrt((self.d.R[j] + digit.RADIAL_GAP) ** 2 - z * z), z

    def crossing(self, j, a):
        if j == 0:
            return digit.flexor_at(self.d, 0, a)  # shares the flexor's guide radius
        z, r = self.pip if j == 1 else self.dip
        return digit._span(self.exit(j, z), digit._turn((z * tan(radians(CHILD_DEG)), z), a), r)

    def __call__(self, q):
        return sum(self.crossing(j, q[j])[0] for j in range(self.joints))

    def arms(self, q):
        """d(length)/d(angle), mm per rad. MCP negative: bending it gives slack."""
        return np.array([(-1 if j == 0 else 1) * self.crossing(j, q[j])[1] if j < self.joints else 0.0 for j in range(3)])

    def bone_runs(self):
        """Straight runs inside the proximal and middle bones."""
        d = self.d
        a = (digit._guide_y(d, 0)[1], -d.line_r[0]), (d.piv[1] + self.exit(1, self.pip[0])[0], self.pip[0])
        b = (d.piv[1] + self.pip[0] * tan(radians(CHILD_DEG)), self.pip[0]), (d.piv[2] + self.exit(2, DIP_Z)[0], DIP_Z)
        return (a, b)[: self.joints - 1]


class Cord:
    """Pull-only element. slack: mm loose at rest (negative = already stretched)."""

    def __init__(self, k=BRAID_K, initial=np.inf, rate=0.0, slack=0.0):
        self.k, self.t0, self.rate, self.slack = k, initial, rate, slack

    def force(self, s):
        s = s - self.slack
        if s <= 0 or self.k == 0:
            return 0.0
        knee = self.t0 / self.k
        return self.k * s if s <= knee else self.t0 + (s - knee) / (1 / self.k + 1 / self.rate)

    def energy(self, s):
        s = s - self.slack
        if s <= 0 or self.k == 0:
            return 0.0
        knee = min(s, self.t0 / self.k)
        e = self.k * knee**2 / 2
        if s > knee:
            e += self.t0 * (s - knee) + (s - knee) ** 2 / (1 / self.k + 1 / self.rate) / 2
        return e


NONE = Cord(0.0)


def fitted(**kw):
    return Cord(BRAID_K, SPRING["initial"], SPRING["rate"], **kw)


def spring_for(n):
    return LITTLE_SPRING if n == "little" else SPRING


def fitted_for(n, **kw):
    """The cord with the spring that finger really has. Same as fitted() for the index, middle and ring."""
    s = spring_for(n)
    return Cord(BRAID_K, s["initial"], s["rate"], **kw)


class Statics:
    """Energy of the three joints: flexor line, dorsal cords, check cord and weight. Lowest energy = rest."""

    def __init__(self, cord=NONE, n="index", joints=3, dorsal=1.0, line_k=None, free_mm=0.0):
        self.b, self.cmd = hand()
        self.n, self.cord = n, cord
        self.g, self.cal = self.b.geo[n], self.b.cal[n]
        self.path = Path3(self.g.dims, joints)
        self.rest = np.array(self.g.rest)
        self.l0 = self.path(self.rest)
        self.line_k = line_k or self.b.a.line_n_per_mm
        self.lo = np.array([M.extension_limit(n, j) for j in range(3)])
        self.hi = np.array(self.g.dims.flex_max) + digit.STOP_GAP
        d = self.b.d
        d.qpos[:] = self.b.m.key_qpos[0]
        mujoco.mj_forward(self.b.m, d)
        self.el0 = np.array([d.tendon(j + "_elastic").length[0] / M.MM - digit.elastic_at(self.g.dims, i, a)[0]
                             for i, (j, a) in enumerate(zip(M.hinges(n), self.rest))])
        self.dorsal_k = np.array(self.cal["elastic_n_mm"]) * dorsal
        self.dorsal_free = np.array(self.cal["elastic_free_mm"]) + free_mm
        self.mass = [(self.b.m.body(f"{n}_{x}").mass[0], self.b.m.body(f"{n}_{x}").ipos / M.MM) for x in digit.names(3)]
        self.reel0 = self.flexor_length(self.rest)

    def flexor_length(self, q):
        return sum(digit.flexor_at(self.g.dims, j, q[j])[0] for j in range(3))

    def flexor(self, q, u):
        return max(0.0, self.g.hold_n + self.line_k * (u - self.reel0 + self.flexor_length(q)))

    def tension(self, q):
        return self.cord.force(self.path(q) - self.l0)

    def energy(self, q, u, up):
        e = self.flexor(q, u) ** 2 / 2 / self.line_k + self.cord.energy(self.path(q) - self.l0)
        for (m, c), (r, p) in zip(self.mass, C.analytic(self.g, 0.0, q)[0][1:]):
            e += m * G * float(np.dot(p + r @ c, up))
        for j in range(3):
            s = self.el0[j] + digit.elastic_at(self.g.dims, j, q[j])[0] - self.dorsal_free[j]
            e += self.dorsal_k[j] * max(0.0, s) ** 2 / 2
        return e

    def settle(self, u, orientation="palm_down", start=None, mcp=None):
        """mcp: hold this joint still, as an object against the proximal bone would."""
        up = -np.array((M.GRAVITY | M.WEIGHTLESS)[orientation], float)
        lo, hi = self.lo.copy(), self.hi.copy()
        q = np.array(self.rest if start is None else start, float)
        if mcp is not None:
            lo[0] = hi[0] = q[0] = mcp
        for _ in range(3):
            q = minimize(lambda x: self.energy(x, u, up), np.clip(q, lo, hi), bounds=list(zip(lo, hi)), method="L-BFGS-B",
                         options=dict(ftol=1e-14, gtol=1e-7, eps=1e-5, maxiter=500)).x
        return q

    def tip(self, q):
        return C.analytic(self.g, 0.0, q)[1]

    def drift(self, q, target):
        return float(np.linalg.norm(self.tip(q) - self.tip(target)))


def into_mujoco(b, cord, n="index"):
    """Add the cord to an unchanged ten-line hand as a pull-only tendon. Below its initial tension the spring is
    shut, so the braid stiffness alone is exact as long as the reported tension stays under SPRING['initial']."""
    g = b.geo[n]
    d, path = g.dims, Path3(g.dims)
    (a0, a1), (b0, b1) = path.bone_runs()
    x, mm = CORD_X, M.MM
    names = [f"{n}_{k}" for k in ("base", "proximal", "middle", "distal")]
    spec = mujoco.MjSpec.from_string(b.text)

    def site(body, name, y, z):
        spec.body(names[body]).add_site(name=name, pos=np.array([x, y, z]) * mm)

    site(0, "check0", digit._guide_y(d, 0)[0], -d.line_r[0])
    site(1, "check1", *a0)
    site(1, "check2", *a1)
    site(2, "check3", b0[0] - d.piv[1], b0[1])
    site(2, "check4", b1[0] - d.piv[1], b1[1])
    site(3, "check5", DIP_Z * tan(radians(CHILD_DEG)), DIP_Z)
    for body, j, r in ((1, 1, path.pip[1]), (2, 2, path.dip[1])):
        y = d.piv[j] - d.piv[j - 1]
        spec.body(names[body]).add_geom(
            name=f"check_drum{j}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[r * mm, 0, 0],
            fromto=np.array([x - 1, y, 0, x + 1, y, 0]) * mm, contype=0, conaffinity=0, mass=0)
        site(body, f"check_side{j}", y, 12)
    t = spec.add_tendon(name="check", stiffness=cord.k / mm)
    t.wrap_site("check0"); t.wrap_site("check1"); t.wrap_site("check2")
    t.wrap_geom("check_drum1", "check_side1")
    t.wrap_site("check3"); t.wrap_site("check4")
    t.wrap_geom("check_drum2", "check_side2")
    t.wrap_site("check5")
    runs = sum(hypot(p[0] - q[0], p[1] - q[1]) for p, q in path.bone_runs())
    t.springlength = [0, (path(g.rest) + runs + cord.slack) * mm]
    b.m = spec.compile()
    b.d = mujoco.MjData(b.m)
    C.rest(b)
    worst = 0.0  # the tendon must follow the same length law everywhere, not only at rest
    for q in np.random.default_rng(0).uniform([9.5, 0, 0], [90, 100, 75], (200, 3)):
        for j, a in zip(M.hinges(n), q):
            b.d.joint(j).qpos[0] = radians(a)
        mujoco.mj_forward(b.m, b.d)
        worst = max(worst, abs(b.d.tendon("check").length[0] / mm - path(q) - runs))
    C.rest(b)
    return b, worst
