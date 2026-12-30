"""Fit the 65 mm cylinder and cache the glove and tendon geometry for each pose.

Run from cad/personal after generating the slim skin and hand mesh cache. The
cached samples are enough for the statics and dynamics, even on a clean clone.
No fitted pose or line tension is a hardware command.
"""

import json
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.optimize import brentq, least_squares

from hardware.frames import LINKS, NAMES, Kinematics, write
from rig import apply

from ..sim.model import BASE, BONES, CACHE, HW, TARGET

HERE = Path(__file__).resolve().parent
RADIUS = TARGET["diameter_mm"] / 2
BASELINE = json.loads((HW / "assembly/postures.json").read_text())
PRESETS = {
    key: {n: np.array(a) for n, a in val["angles_deg"].items()}
    for key, val in BASELINE.items()
}


def unit(v):
    return np.asarray(v) / np.linalg.norm(v)


def cylinder(param):
    y, z, sy, sz = param
    c = np.array([0.0, y, z])
    down = unit([1.0, sy, sz])
    e = unit(np.cross([0, 0, 1], down))
    return c, down, np.array([e, np.cross(down, e)])


def gap(vertices, frame):
    """Closest sampled surface point to a cylinder of infinite length."""
    center, _, basis = frame
    s = (vertices - center) @ basis.T
    d2 = np.sum(s * s, axis=1)
    k = d2.argmin()
    return np.sqrt(d2[k]) - RADIUS, vertices[k]


def face_gap(vertices, faces, frame):
    """Exact radial clearance of the projected mesh, including face interiors."""
    center, _, basis = frame
    xy = (vertices - center) @ basis.T
    p = xy[faces]
    u = p[:, [1, 2, 0]] - p
    cross = p[:, :, 0] * u[:, :, 1] - p[:, :, 1] * u[:, :, 0]
    if np.any((cross > 0).all(1) | (cross < 0).all(1)):
        return -RADIUS
    t = (-(p * u).sum(2) / np.maximum((u * u).sum(2), 1e-15)).clip(0, 1)
    return np.sqrt(np.sum((p + t[:, :, None] * u) ** 2, axis=2)).min() - RADIUS


def closing(n, t):
    if n == "thumb":
        return (1 - t) * PRESETS["clear"][n] + t * np.r_[36.0, 32.0, 45.0]
    path = ("straight", "rest", "curl", "folded")
    k = max(0, min(2, int(t)))
    return PRESETS[path[k]][n] * (1 + k - t) + PRESETS[path[k + 1]][n] * (t - k)


class Surface:
    def __init__(self, hand):
        self.hand = hand
        with np.load(CACHE / "slim.npz") as skin:
            vertices, weights = skin["vertices"], skin["weights"]
            self.faces = skin["faces"]
        self.owner = weights.argmax(1)
        self.indexes = [self.owner == 0] + [
            (self.owner >= 3 * i + 1) & (self.owner <= 3 * i + 3) for i in range(5)
        ]
        # Compress zero weights so least squares only moves the active finger.
        local = np.concatenate([np.eye(4)[None], hand.flat_inv])
        pts = np.column_stack([vertices, np.ones(len(vertices))])
        self.packs = []
        for mask in self.indexes:
            w = weights[mask]
            q = np.flatnonzero(w.max(0) > 1e-8)
            matrix = np.einsum(
                "pi,rij,pr->prj", pts[mask], local[q].transpose(0, 2, 1), w[:, q]
            )
            self.packs.append((q, matrix.reshape(len(w), -1)))

    def section(self, pose, i):
        q, b = self.packs[i]
        return b @ self.hand.world(pose)[q, :3, :].transpose(0, 2, 1).reshape(-1, 3)

    def posed(self, pose):
        v = np.empty((len(self.owner), 3))
        for i, idx in enumerate(self.indexes):
            v[idx] = self.section(pose, i)
        return v

    def fit(self, frame):
        """Find the first touch then distribute bend. The posture is a target only."""
        pose = PRESETS["clear"].copy()
        for i, n in enumerate(NAMES):

            def distance(t, n=n, i=i):
                pose[n] = closing(n, t)
                return gap(self.section(pose, i + 1), frame)[0]

            end = 1.0 if n == "thumb" else 2.2
            t = (
                0
                if distance(0) < 0
                else end
                if distance(end) > 0
                else brentq(distance, 0, end, xtol=1e-6)
            )
            pose[n] = closing(n, t)
        for i, n in enumerate(NAMES[:4]):
            sub = self.owner[self.indexes[i + 1]]
            reference = pose[n][1:].copy()

            def residual(z, n=n, i=i, sub=sub, reference=reference):
                pose[n] = np.r_[0, z]
                v = self.section(pose, i + 1)
                gaps = np.array([gap(v[sub == j], frame)[0] for j in LINKS[n]])
                return np.r_[
                    np.minimum(gaps * 0.8, 0) * 12 + gaps, 0.005 * (z - reference)
                ]

            limits = ([10 if i == 0 else 0, 0, 0], [90, 100, 75])
            opt = least_squares(
                residual, reference, bounds=limits, diff_step=1e-4, max_nfev=30
            )
            pose[n] = np.r_[0, opt.x]
        self.hand.validate(pose)
        return pose


def rigid(hand, pose, frame):
    transforms = hand.transforms(pose)
    output = []
    manifest = json.loads((HW / "assembly/hand_10.json").read_text())["parts"]
    for name, part in manifest.items():
        with np.load(CACHE / "hardware/meshes" / (name + ".npz")) as mesh:
            vertices = apply(transforms[part["bone"]], mesh["v"])
            d = face_gap(vertices, mesh["f"], frame)
            output.append((round(float(d), 4), name))
    return sorted(output)


def contacts(frame, pose, vertices, owner, model):
    center, down, _ = frame
    model.opt.gravity[:] = down * 9.81
    data = mj.MjData(model)
    data.qpos[:] = np.radians(np.concatenate([pose[n] for n in NAMES]))
    mj.mj_forward(model, data)
    out = []
    for j in range(16):
        g, p = gap(vertices[owner == j], frame)
        axial = (p - center) @ down
        radial = unit(p - center - axial * down)
        pt = center + axial * down + RADIUS * radial
        directions = np.column_stack([-radial, np.cross(radial, down), -down])
        jac = np.zeros((3, model.nv))
        if j:
            mj.mj_jac(model, data, jac, None, pt * 0.001, model.body(BONES[j]).id)
        # Columns are inward normal, around cylinder, opposite gravity.
        jacobian = jac.T @ directions * 1000.0
        out.append(
            {
                "bone": j,
                "gap_mm": float(g),
                "skin_mm": p,
                "contact_mm": pt,
                "axis_mm": float(axial),
                "directions": directions,
                "levers_mm": jacobian,
            }
        )
    return out, data.qfrc_bias.copy() * 1000.0


def load_digit_models():
    """Run historic quasistatic models in their own command-line import layout."""
    sys.path[:0] = [
        str(HW / "dynamics"),
        str(HW / "wear"),
        str(HW.parent / "shopping" / "budget"),
    ]
    import loaded
    import motion

    routes, _ = motion.routes()
    digits = {n: loaded.Loaded(n) for n in NAMES}
    for model in digits.values():
        model.sleeve = routes[model.key]["wrap_deg"]
    return digits


def forces(digits, pose):
    values = {}
    for n, model in digits.items():
        side, q = pose[n][0], pose[n][1:]
        arc, arm, turn = model.path(side, tuple(q))
        span, elastic = model.returns(q)
        spring = model.rate * np.maximum(span - model.free, 0.0) * elastic
        values[n] = {
            "arc_mm": float(arc),
            "lever_mm": arm,
            "wrap_rad": turn,
            "sleeve_deg": model.sleeve,
            "spring_nmm": spring,
            "return_rate_nmm_rad": model.rate * elastic**2,
        }
    return values


def main():
    hand = Kinematics()
    surface = Surface(hand)
    model = mj.MjModel.from_xml_path(str(BASE))
    digits = load_digit_models()
    records = []
    for index, param in enumerate(
        [TARGET["fit_parameters"], *TARGET["alternative_fits"]]
    ):
        frame = cylinder(param)
        pose = surface.fit(frame)
        if index == 0:
            for key, val in pose.items():
                np.testing.assert_allclose(val, TARGET["angles_deg"][key], atol=0.002)
            pose = {n: np.array(q) for n, q in TARGET["angles_deg"].items()}
        distances = rigid(hand, pose, frame)
        verts = surface.posed(pose)
        sampled, bias = contacts(frame, pose, verts, surface.owner, model)
        records.append(
            {
                "parameters": param,
                "angles_deg": pose,
                "center_mm": frame[0],
                "axis_down": frame[1],
                "supports": sampled,
                "bias_nmm": bias,
                "lines": forces(digits, pose),
                "closest_rigid_mm": distances[:4],
            }
        )
        print(index, param, distances[0], flush=True)
    write(HERE / "fits.json", records)


if __name__ == "__main__":
    main()
