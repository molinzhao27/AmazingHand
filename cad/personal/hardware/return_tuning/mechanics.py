"""Force and travel each digit needs from a passive flexor bias, from digits/digit.py. Units: mm, N, deg.

    python mechanics.py            # prints the tables, writes requirements.json and requirements.csv

Frictionless line geometry comes from digit.flexor_at() / elastic_at(). Everything in ASSUMED is a
placeholder to be replaced by bench data (calibrate.py). Angles are joint angles measured from the digit's tab,
so the index MCP reads 10 deg more here than in the hand (digits/README.md).
"""

import csv
import json
import sys
from functools import lru_cache
from math import cos, exp, pi, radians, sin
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
PERSONAL = HERE.parents[1]
sys.path.insert(0, str(PERSONAL))
from digits import digit  # noqa: E402
from mechanism import dimensions  # noqa: E402

G = 9.80665
BIAS = 2.0  # N on the flexor at the finger, the nominal example of digits/README.md
# Lee Spring LE 016B 03 M, music wire, catalogue values: rate, initial tension, max load, free length inside loops
SPRING = dict(part="Lee Spring LE 016B 03 M", rate=0.0806, initial=0.356, max_load=5.34, free=25.40, max_length=87.12,
              od=4.78, wire=0.41)
ASSUMED = dict(
    sheath_mu=(0.04, 0.15),  # PTFE sheath on braid: value used in arXiv 2604.20893, and a cautious one
    sheath_bend_deg=180.0,  # total bend of the sheath between its two stops
    core_density=1.27e-3 * 0.9,  # g/mm3, PETG with 4 walls and 40 % infill
    pin_g=0.30,
)


class Finger:
    """One digit's lines as smooth tables, plus the quasi-static balance of its joints."""

    def __init__(self, spec):
        self.spec, self.name = spec, spec.name
        self.d = digit.Dims(spec.lengths, spec.widths)
        self.n, self.max = self.d.n, np.array(self.d.flex_max)
        self.rest, self.curl = np.array(spec.rest, float), np.array(spec.curl, float)
        self.grid = np.linspace(0, 1, 201)
        rows = []
        for j in range(self.n):
            t = self.grid * self.max[j]
            f, e = (np.array([fn(self.d, j, x) for x in t]) for fn in (digit.flexor_at, digit.elastic_at))
            rows.append((t, f[0, 0] - f[:, 0], f[:, 1], e[:, 0] - e[0, 0], e[:, 1]))
        self.rows = rows
        names = digit.names(self.n)
        vol = [trimesh.load(PERSONAL / f"assembly/stl/{self.name}_{k}.stl").volume for k in names]
        self.mass = np.array(vol) * ASSUMED["core_density"] + ASSUMED["pin_g"]
        self.span = [float(v) for v in spans(self.d)]

    def at(self, what, j, deg):
        return float(np.interp(deg, self.rows[j][0], self.rows[j][{"pull": 1, "arm_f": 2, "stretch": 3, "arm_e": 4}[what]]))

    def pull(self, angles):
        """Flexor line drawn in from straight."""
        return sum(self.at("pull", j, a) for j, a in enumerate(angles))

    def ratio(self, j, deg):
        """Elastic tension per newton of flexor tension that balances joint j."""
        return self.at("arm_f", j, deg) / self.at("arm_e", j, deg)

    def kappa(self, j, deg, h=1.0):
        """Least d(ln T)/dx of the elastic, 1/mm: below it the balance at `deg` is unstable at constant flexor tension."""
        up, dn = min(deg + h, self.max[j]), max(deg - h, 0)
        slope = (self.ratio(j, up) - self.ratio(j, dn)) / (self.at("stretch", j, up) - self.at("stretch", j, dn))
        return slope / self.ratio(j, deg)

    def height(self, angles, up):
        """Potential energy of the three links, N*mm, with the palm as reference (seat pitch taken out)."""
        total, p, a = 0.0, np.zeros(2), -radians(self.spec.seat_deg)
        for j in range(self.n):
            a += radians(angles[j])
            u = np.array([cos(a), -sin(a)])
            total += self.mass[j] * 1e-3 * G * float(np.dot(p + u * self.d_len(j) / 2, up))
            p = p + u * self.spec.lengths[j]
        return total

    def d_len(self, j):
        return self.spec.lengths[j] - (digit.SKIN if j == self.n - 1 else 0)

    def gravity(self, angles, up):
        """Closing torque of the core's own weight at each joint, N*mm. up = vertical as (distal, dorsal) of the
        hand: (0, 1) palm down, (0, -1) palm up, (0, 0) hinge axes vertical, so no torque."""
        if not any(up):
            return np.zeros(self.n)
        base = self.height(angles, up)
        step = np.eye(self.n) * 0.1
        return np.array([-(self.height(angles + s, up) - base) / radians(0.1) for s in step])

    def settle(self, tension, k, stretch0, rate=0.0, up=(0, 0), loss=None):
        """Where the joints creep to from the rest pose: line, elastics and gravity, no friction.

        tension: flexor N at the rest pose, falling by `rate` N per mm drawn in beyond it. k, stretch0: each cord
        span's N/mm and its stretch with the joint straight. loss: factor on flexor tension at each joint.
        """
        loss = np.ones(self.n) if loss is None else np.array(loss)
        a, x0, idx = self.rest.copy(), self.pull(self.rest), range(self.n)
        for i in range(4000):
            t = max(tension - rate * (self.pull(a) - x0), 0.0)
            cord = [k[j] * max(stretch0[j] + self.at("stretch", j, a[j]), 0) for j in idx]
            torque = np.array([t * loss[j] * self.at("arm_f", j, a[j]) - cord[j] * self.at("arm_e", j, a[j]) for j in idx])
            if i % 5 == 0:
                grav = self.gravity(a, up)
            new = np.clip(a + np.degrees(torque + grav) * (0.02 if rate < 1 else 0.002), 0, self.max)
            if abs(new - a).max() < 1e-6:
                break
            a = new
        return a

    def cords(self, bias, stretch):
        """Linear cord spans that balance `bias` at rest while stretched by `stretch` mm there."""
        need = [bias * self.ratio(j, a) for j, a in enumerate(self.rest)]
        k = [t / stretch for t in need]
        return k, [stretch - self.at("stretch", j, a) for j, a in enumerate(self.rest)]


def spans(d):
    """Cord length between its fixings, joints straight: base knot seat, then the set screw of each segment."""
    pts = [(digit.TAB_Y[0] + 3, d.line_r[0])] + [digit._clamp(d, j) for j in range(d.n)]
    out = []
    for j, (a, b) in enumerate(zip(pts, pts[1:])):
        p = d.piv[j]
        mouth_in, mouth_out = digit._guide_y(d, j)[0], d.line_r[j] * np.tan(radians(digit.DORSAL_SPLIT + 1))
        out.append((p + mouth_in - a[0]) + digit.elastic_at(d, j, 0)[0] + (b[0] - p - mouth_out))
    return out


@lru_cache
def fingers():
    return {n: Finger(s) for n, s in dimensions().items()}


def spring_force(length, s=SPRING):
    return max(0.0, s["initial"] + s["rate"] * (length - s["free"])) if length > s["free"] else 0.0


def requirement(f):
    x = {k: f.pull(a) for k, a in (("rest", f.rest), ("curl", f.curl), ("full", f.max))}
    mu, phi = ASSUMED["sheath_mu"], radians(ASSUMED["sheath_bend_deg"])
    s = SPRING
    ext = (BIAS - s["initial"]) / s["rate"]
    at = lambda pull: s["initial"] + s["rate"] * (ext - pull + x["rest"]) if ext - pull + x["rest"] > 0 else 0.0
    joints, grav = [], f.gravity(f.rest, (0, 1))
    for j, a in enumerate(f.rest):
        r, kap = f.ratio(j, a), f.kappa(j, a)
        joints.append(dict(
            joint=j, rest_deg=float(a), curl_deg=float(f.curl[j]), max_deg=float(f.max[j]),
            flexor_arm_mm=round(f.at("arm_f", j, a), 2), elastic_arm_mm=round(f.at("arm_e", j, a), 2),
            cord_n_at_rest=round(BIAS * r, 2), cord_n_per_flexor_n=round(r, 3),
            cord_span_straight_mm=round(f.span[j], 1),
            stretch_straight_to_rest_mm=round(f.at("stretch", j, a), 2),
            stretch_straight_to_full_mm=round(f.at("stretch", j, f.max[j]), 2),
            least_k_n_per_mm=round(BIAS * r * kap, 3), most_stretch_at_rest_mm=round(1 / kap, 1),
            cord_n_extra_palm_down=round(float(grav[j]) / f.at("arm_e", j, a), 2)))
    k, s0 = f.cords(BIAS, 3.0)
    over = [at(0) * f.at("arm_f", j, 0) - k[j] * s0[j] * f.at("arm_e", j, 0) for j in range(f.n)]
    return dict(
        straighten=dict(  # bias left on: what a second, extending line would have to add; bias carried by a servo: line to pay out
            extra_cord_n_3mm_cords=round(max(o / f.at("arm_e", j, 0) for j, o in enumerate(over)), 2),
            payout_locked_line_mm=round(x["rest"], 1), payout_through_spring_mm=round(x["rest"] + ext, 1)),
        line_straight_to_rest_mm=round(x["rest"], 2), line_rest_to_curl_mm=round(x["curl"] - x["rest"], 2),
        line_straight_to_full_mm=round(x["full"], 2),
        finger_n_at_rest=BIAS,
        desk_n_direct=BIAS, desk_n_sheathed=[round(BIAS * exp(m * phi), 2) for m in mu],
        finger_n_band_if_desk_held_at_2N=[round(BIAS * exp(s_ * mu[1] * phi), 2) for s_ in (-1, 1)],
        spring_n=dict(straight=round(at(0), 2), rest=round(at(x["rest"]), 2), curl=round(at(x["curl"]), 2), full=round(at(x["full"]), 2)),
        core_mass_g=[round(float(m), 1) for m in f.mass], joints=joints)


LOCKED = 40.0  # N/mm, a braided line held at a fixed length instead of by a spring


def pose_study(f, bias=BIAS, stretches=(3.0, 4.0, 6.0)):
    """What cord stiffness buys: the rest pose against gravity and bias error, for linear cord spans."""
    out = {}
    for stretch in stretches:
        k, s0 = f.cords(bias, stretch)

        def pose(t=bias, rate=SPRING["rate"], up=(0, 0)):
            return [round(float(v), 1) for v in f.settle(t, k, s0, rate, up)]

        out[f"{stretch:.0f} mm"] = dict(
            cord_k=[round(v, 2) for v in k], cord_ea_n=[round(v * (f.span[j] + f.at("stretch", j, f.rest[j]) - stretch), 1) for j, v in enumerate(k)],
            taut_when_straight=min(s0) > 0, on_its_side=pose(),
            bias_minus_20pc=pose(t=0.8 * bias), bias_plus_20pc=pose(t=1.2 * bias),
            palm_down_spring=pose(up=(0, 1)), palm_up_spring=pose(up=(0, -1)),
            palm_down_locked=pose(up=(0, 1), rate=LOCKED), palm_up_locked=pose(up=(0, -1), rate=LOCKED),
            flexor_n_to_hold_full=round(max((s0[j] + f.at("stretch", j, f.max[j])) * k[j] / f.ratio(j, f.max[j]) for j in range(f.n)), 2))
    return out


def main():
    rep = dict(bias_n=BIAS, spring=SPRING, assumed=ASSUMED, digits={n: requirement(f) for n, f in fingers().items()},
               index_poses={f"{b:g} N": pose_study(fingers()["index"], b) for b in (2.0, 4.0)})
    (HERE / "requirements.json").write_text(json.dumps(rep, indent=1) + "\n")
    with open(HERE / "requirements.csv", "w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        for i, (n, r) in enumerate(rep["digits"].items()):
            for q in r["joints"]:
                row = dict(digit=n, **q, **{k: v for k, v in r.items() if isinstance(v, float)})
                if i == 0 and q["joint"] == 0:
                    w.writerow(row)
                w.writerow(row.values())
    for n, r in rep["digits"].items():
        print(n, {k: v for k, v in r.items() if k != "joints"})
        for q in r["joints"]:
            print("   ", q)
    for b, cases in rep["index_poses"].items():
        for c, v in cases.items():
            print("index", b, "cord stretched", c, v)


if __name__ == "__main__":
    main()
