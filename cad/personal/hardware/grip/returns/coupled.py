"""Free-air balance of one finger pulled by two coupled lines and opened by three returns.

A desk splitter shares one carriage pull F between the assist line (first joint only) and the
main line (all three joints). The shares fix the FORCES. The carriage travel fixes only the
weighted sum of the two line travels, so the joints settle where forces, returns, weight and stops agree.

Built on dynamics/loaded.py: same masses, stops, rounded main-line path and return path.
Units: mm, N, N mm, degrees outside and radians for derivatives. No device commands.
"""

import json
import sys
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np
from scipy.interpolate import CubicSpline, PchipInterpolator, RegularGridInterpolator

HERE = Path(__file__).resolve().parent
HW = HERE.parents[1]
sys.path[:0] = [p for p in (str(HW / "dynamics"), str(HW.parent)) if p not in sys.path]

import loaded  # noqa: E402
from hardware.frames import ASM, ROOT, Kinematics  # noqa: E402
from hardware.grip.distal import route  # noqa: E402
from hardware.synchronizer import strap  # noqa: E402
from hardware.wear import travel  # noqa: E402

FINGERS = ("index", "middle", "ring", "little")
JOINTS = ("mcp", "pip", "dip")
ORIENTATIONS = tuple(loaded.M.GRAVITY)
POSTURES = json.loads((ASM / "postures.json").read_text())
BOTTLE = json.loads((ROOT / "grip/target.json").read_text())["angles_deg"]


def _kinematics():
    """The committed tables, so no CAD build cache is needed."""
    side = json.loads((ROOT / "interfaces.json").read_text())
    guides = json.loads((ASM / "guide_paths.json").read_text())
    return Kinematics({n: v | guides[n] for n, v in side.items()})


KIN = _kinematics()
travel.kin = lambda: KIN


def read(path=HERE / "inputs.json"):
    d = json.loads(Path(path).read_text())
    e = d["equalizer"]
    if not 0 < e["assist_share"] < 1 or not 0 < e["efficiency"] <= 1 or e["multiplier"] <= 0:
        raise ValueError("equalizer: share and efficiency must lie between 0 and 1")
    if set(d["fingers"]) != set(FINGERS):
        raise ValueError(f"fingers must be exactly {FINGERS}")
    for n, f in d["fingers"].items():
        for k, v in f.items():
            a = np.array(v, float)
            if not np.isfinite(a).all() or not (a.ndim == 0 or (a.ndim == 2 and a.shape[1] == 2 and len(a) > 1)):
                raise ValueError(f"{n} {k}: one number or a table of [degrees, value]")
            if a.ndim and np.any(np.diff(a[:, 0]) <= 0):
                raise ValueError(f"{n} {k}: angles must rise")
            if (a.min() if not a.ndim else a[:, 1].min()) < 0:
                raise ValueError(f"{n} {k}: negative")
    return d


def curve(v):
    """One number or a table as a smooth function of degrees, held flat beyond the table."""
    if np.ndim(v) == 0:
        return lambda q: float(v) + 0.0 * np.asarray(q, float)
    t = np.array(v, float)
    p = PchipInterpolator(t[:, 0], t[:, 1])
    return lambda q: p(np.clip(q, t[0, 0], t[-1, 0]))


def _bare(name, new):
    """The digit with no sheath turn, on the present or the grip/distal fingertip route."""
    f = loaded.Loaded(name)
    f.sleeve = 0.0  # the old desk fan. The new one is in the inputs
    if new:
        f.rims = route.rims(name)
    loaded.Loaded.path.cache_clear()  # it may hold the rest path of the other route or fan
    return f


PIP_FREE = 12.0  # deg. Above this PIP angle each joint's leverage depends on that joint alone


@lru_cache(maxsize=None)
def main_line(name):
    """Leverage and turn of the main line on the grip/distal route.

    With the PIP nearly straight the line passes its guides without touching some of them, and the leverage of
    every joint then depends on its neighbours. The table holds that difference: three arms, three turns, travel.
    """
    base = np.array(POSTURES["rest"]["angles_deg"][name][1:], float)
    f = _bare(name, False)
    dip = np.linspace(f.lo[2], f.hi[2], 81)
    old = np.array([f.path(0.0, (*base[:2], g))[1][2] for g in dip])
    f = _bare(name, True)
    s0, _, w0 = f.path(0.0, tuple(base))
    grid, arm, turn, cut = [], [], [], []
    for j in range(3):
        g = np.unique(np.r_[np.linspace(f.lo[j], f.hi[j], 81), np.arange(f.lo[j], PIP_FREE, 0.5)]) if j < 2 else dip
        rows = [f.path(0.0, tuple(np.where(np.arange(3) == j, v, base))) for v in g]
        grid.append(g)
        arm.append(np.array([r[1][j] for r in rows]))
        turn.append(np.array([r[2] - w0 for r in rows]))
        cut.append(CubicSpline(np.radians(g), arm[j]))
    pulled = [a.antiderivative() for a in cut]
    turned = [CubicSpline(np.radians(g), t) for g, t in zip(grid, turn)]
    lo = f.lo
    mcp = np.array([0, 1, 2, 4, 6, 9, 13, 21.0])
    axes = (np.r_[lo[0], mcp[mcp > lo[0]]], np.r_[lo[1], np.arange(0, 7, 1.0), 8.0, 10.0, PIP_FREE],
            np.r_[lo[2], 0, 1.5, 3, 6, 9, 12, 16, 20, 25, 30, 37, 45, 60, f.hi[2]])
    miss = np.zeros([len(a) for a in axes] + [7])
    r0 = np.radians(base)
    for i, q0 in enumerate(axes[0]):
        for k, q1 in enumerate(axes[1][:-1]):
            for m, q2 in enumerate(axes[2]):
                q = (q0, q1, q2)
                r = np.radians(q)
                s, a, w = f.path(0.0, q)
                miss[i, k, m] = np.r_[a - [c(v) for c, v in zip(cut, r)], w - w0 - sum(t(v) for t, v in zip(turned, r)),
                                      s0 - s - sum(p(v) - p(z) for p, v, z in zip(pulled, r, r0))]
    near = RegularGridInterpolator(axes, miss)
    top = [a[-1] for a in axes]
    return old, dict(grid=grid, arm=arm, turn=turn, turn_at_rest=w0), lambda q: near(np.minimum(q, top))[0] if q[1] < PIP_FREE else np.zeros(7)


class Finger:
    def __init__(self, name, inputs, mu=None):
        self.n, self.inputs = name, inputs
        self.f = f = _bare(name, True)
        x, e = inputs["fingers"][name], inputs["equalizer"]
        self.share = np.array([1 - e["assist_share"], e["assist_share"]])  # main, assist
        self.per_drum = e["multiplier"] * e["efficiency"]
        self.mu = inputs["friction"]["mu"] if mu is None else mu
        self.k = np.array([inputs["line_N_per_mm"][i] for i in ("main", "assist")])
        self.lo, self.hi = f.lo, f.hi
        self.q = {p: np.array(POSTURES[p]["angles_deg"][name][1:], float) for p in ("straight", "rest", "curl", "fist")}
        self.q["bottle"] = np.array(BOTTLE[name][1:], float)
        self.sheath = np.radians([x["main_sheath_turn_deg"], x["assist_sheath_turn_deg"]])

        # Main line: one sweep per joint through the rest pose, plus a table of what the sweeps miss
        # near straight. test_returns.py compares the sum with the full 3-D path.
        old, new, self.near = main_line(name)
        ratio = curve(x["dip_arm_ratio"])
        w0 = new["turn_at_rest"]
        self.arm, self.pulled, self.turn = [], [], []
        for j in range(3):
            grid = new["grid"][j]
            arm = CubicSpline(np.radians(grid), old * ratio(grid) if j == 2 else new["arm"][j])
            self.arm.append(arm)
            self.pulled.append(arm.antiderivative())  # travel is the integral of the arm, so energy is consistent
            self.turn.append(CubicSpline(np.radians(grid), new["turn"][j]))
        self.w0 = w0
        fine = np.linspace(self.lo[0], self.hi[0], 81)
        self.assist = CubicSpline(np.radians(fine), curve(x["assist_arm_mm"])(fine))
        self.assisted = self.assist.antiderivative()
        self.assist_turn = CubicSpline(np.radians(fine), np.radians(curve(x["assist_turn_deg"])(fine)))
        self.x0 = self._pulls(np.radians(self.q["rest"]))
        self.rate = self.free = None

    # ------------------------------------------------------------ returns
    def returns(self, q):
        return self.f.returns(q)

    def set(self, rate, free):
        self.rate, self.free = np.array(rate, float), np.array(free, float)
        return self

    def fit(self, at_rest, at_fist):
        """Straight-line springs through two torques per joint."""
        (a, ra), (z, rz) = (self.returns(self.q[p]) for p in ("rest", "fist"))
        f0, f1 = at_rest / ra, at_fist / rz
        rate = (f1 - f0) / (z - a)
        return self.set(rate, a - f0 / rate)

    def force(self, q):
        return self.rate * np.maximum(self.returns(q)[0] - self.free, 0.0)

    def resist(self, q):
        """Opening torque of each return, N mm."""
        return self.force(q) * self.returns(q)[1]

    # ------------------------------------------------------------ lines
    def _pulls(self, r):
        return np.array([sum(p(a) for p, a in zip(self.pulled, r)) + self.near(np.degrees(r))[6], self.assisted(r[0])])

    def pulls(self, q):
        """Main and assist line drawn in at the hand, from the rest pose."""
        return self._pulls(np.radians(q)) - self.x0

    def lever(self, q, mu=None):
        """Closing torque at each joint per newton of carriage pull at the desk."""
        mu = self.mu if mu is None else mu
        r = np.radians(q)
        near = self.near(q)
        wrap = self.w0 + sum(t(a) for t, a in zip(self.turn, r)) + near[3:6]
        out = self.share[0] * np.exp(-mu * (self.sheath[0] + wrap)) * (np.array([a(v) for a, v in zip(self.arm, r)]) + near[:3])
        out[0] += self.share[1] * np.exp(-mu * (self.sheath[1] + self.assist_turn(r[0]))) * self.assist(r[0])
        return out

    def weight(self, q, up):
        """Torque needed to carry the finger's own weight. Negative: the weight closes the joint."""
        return np.zeros(3) if up == "neutral" else self.f.bias(0.0, np.asarray(q), up)

    # ------------------------------------------------------------ balance
    def travel(self, q, F):
        """Carriage travel from the unloaded rest pose, with stretch of both lines."""
        return float(self.share @ (self.pulls(q) + self.share * F / self.k))

    def solve(self, up="neutral", *, F=None, x=None, mu=None, cord=strap.NONE, start=None, extra=0.0, report=True):
        """Settle at a carriage pull F or at a carriage travel x. Raises if no balance is found.

        mu < 0 is the pay-out stroke. extra: any further closing torque per joint, N mm."""
        if (F is None) == (x is None):
            raise ValueError("give either F or x")
        give = float(self.share @ (self.share / self.k))

        def pull(q):
            return F if x is None else max(0.0, (x - float(self.share @ self.pulls(q))) / give)

        def net(q, f):
            t = f * self.lever(q, mu) - self.resist(q) - self.weight(q, up) + extra
            if cord is not strap.NONE:
                t = t - cord.force(self.f.tie(q) - self.f.l0) * self.f.tie.arms(q)
            return t

        def residual(q, t):
            """Torque left over once the stops push back."""
            stop = ((q <= self.lo + 1e-9) & (t < 0)) | ((q >= self.hi - 1e-9) & (t > 0))
            return np.where(stop, 0.0, t), stop

        def relax(q):
            """Implicit relaxation from the start pose, so it lands on a balance the finger can hold."""
            tau, h = 0.5, 1e-4
            t = net(q, pull(q))
            for _ in range(600):
                r, stop = residual(q, t)
                err = np.abs(r).max()
                if err < 1e-5:
                    break
                J = np.empty((3, 3))
                for i in range(3):
                    v = q.copy()
                    s = h if q[i] + h < self.hi[i] else -h
                    v[i] += s
                    J[:, i] = (net(v, pull(v)) - t) / s
                on = ~stop
                dq = np.zeros(3)
                K = -J[np.ix_(on, on)]
                # Where the pose is unstable, damp enough to roll downhill, not onto the unstable balance.
                damp = max(1 / tau, -2.0 * np.linalg.eigvals(K).real.min())
                dq[on] = np.linalg.solve(damp * np.eye(on.sum()) + K, t[on])
                dq *= min(1.0, 6.0 / max(np.abs(dq).max(), 1e-12))
                q2 = np.clip(q + dq, self.lo, self.hi)
                t2 = net(q2, pull(q2))
                e2 = np.abs(residual(q2, t2)[0]).max()
                if e2 < 3 * err + 0.5:
                    q, t = q2, t2
                    tau = min(tau * 1.6, 1e6) if e2 < 1.5 * err else max(tau * 0.3, 1e-4)  # shrinks if a cord snaps between slack and taut
                else:
                    tau = max(tau * 0.25, 1e-4)
            return q, float(np.abs(residual(q, t)[0]).max())

        first = self.q["rest"] if start is None else np.asarray(start, float)
        best = (np.inf, None)
        for s in (first, self.q["rest"], self.q["bottle"], self.q["fist"]):
            q, err = relax(np.clip(np.array(s, float), self.lo, self.hi))
            if err < best[0]:
                best = err, q
            if err < 1e-3:
                break
        if best[0] > 1e-3:
            raise ValueError((self.n, "no balance", up, F, x, best))
        q = best[1]
        f = pull(q)
        if not report:
            return q, f
        return dict(angles_deg=q, carriage_N=f, travel_mm=self.travel(q, f), residual_Nmm=best[0],
                    check_N=0.0 if cord is strap.NONE else cord.force(self.f.tie(q) - self.f.l0))

    def tip(self, q):
        return loaded.C.analytic(self.f.g, 0.0, q)[1]

    def off(self, q, pose):
        """Fingertip distance from a posture, mm."""
        return float(np.linalg.norm(self.tip(np.asarray(q)) - self.tip(self.q[pose])))

    def stiffness(self, q, F, held=False, up="neutral"):
        """Lowest eigenvalue of the restoring stiffness, N mm per degree. held: carriage travel fixed. Positive is stable."""
        h, J = 0.05, []
        fixed = self.travel(q, F)
        give = float(self.share @ (self.share / self.k))

        def net(v):
            f = (fixed - float(self.share @ self.pulls(v))) / give if held else F
            return f * self.lever(v) - self.resist(v) - self.weight(v, up)

        for e in np.eye(3) * h:
            J.append(-(net(q + e) - net(q - e)) / (2 * h))
        return float(np.linalg.eigvals(np.array(J).T).real.min())


def mujoco_springs(finger):
    """Values for the existing <joint>_elastic tendons in dynamics/trimmed.xml, in SI."""
    return {f"{finger.n}_{j}_elastic": dict(stiffness_N_per_m=float(k * 1000), springlength_m=[0.0, float(l / 1000)])
            for j, k, l in zip(JOINTS, finger.rate, finger.free)}


def mujoco_settle(finger, F, up="neutral", start="straight", seconds=4.0):
    """Independent forward check. MuJoCo integrates weight, springs and stops. Only the line torque comes from here."""
    b, f = loaded.A.trimmed(loaded.A.REFERENCE_K), finger
    m, d = b.m, b.d
    m.opt.gravity[:] = 0.0 if up == "neutral" else np.array(loaded.M.GRAVITY[up]) * loaded.G
    m.actuator_gainprm[:], m.actuator_biasprm[:] = 0, 0
    for name, v in mujoco_springs(f).items():
        i = m.tendon(name).id
        m.tendon_stiffness[i] = v["stiffness_N_per_m"]
        m.tendon_lengthspring[i] = v["springlength_m"]
    m.dof_frictionloss[:] = 0
    side = m.joint(f.n + "_side")
    m.dof_damping[:] = np.maximum(m.dof_damping, 2e-4)
    m.jnt_stiffness[side.id] = 50.0  # hold the spread angle, as everywhere in this study
    m.qpos_spring[side.qposadr[0]] = 0.0
    ids = f.f.indices
    d.qpos[ids] = np.radians(np.clip(f.q[start], f.lo, f.hi))
    d.qvel[:] = 0
    for _ in range(round(seconds / m.opt.timestep)):
        q = np.clip(np.degrees(d.qpos[ids]), f.lo, f.hi)
        d.qfrc_applied[ids] = F * f.lever(q) * 1e-3
        mujoco.mj_step(m, d)
    return np.degrees(d.qpos[ids]), float(np.degrees(np.abs(d.qvel[ids]).max()))
