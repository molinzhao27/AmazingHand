"""contacts.json: where each pad meets the 65 mm bottle and how the foam gives, for the MuJoCo grip study.

    python contacts.py      # seconds. Run after check.py

Foam is a bed of independent springs with an assumed modulus (soft 0.2, middle 0.4, firm 0.8 MPa). Not measured.
"""
import json

import numpy as np

from check import FOAM, FORCE, INFO, PADS, bed, plain, setup, squeeze, travel_for
from geometry import AXIS, CENTER, CONTACT, FILM, HERE, KIN, POSES, RADIUS, TARGET, face, from_pad

USABLE, LIMIT = 0.4, 0.5   # peak strain: comfortable, and the most I would plan for


def strain_travel(f, target):
    """Bottle travel from first foam contact until the worst spring reaches this strain."""
    lo, hi = f["free"], f["free"] + 6
    for _ in range(50):
        x = (lo + hi) / 2
        lo, hi = (x, hi) if squeeze(f, x, 1.0)[2].max() < target else (lo, x)
    return x


def one(n):
    b = PADS[n][0]
    f = bed(n)
    k = f["k"]
    w = KIN.world(POSES["bottle"])
    x = travel_for(f, FOAM["middle"], FORCE[b])
    p = squeeze(f, x, FOAM["middle"])[0]
    uv = (f["g"][k] * p[:, None]).sum(0) / p.sum()
    # A real foam spot nearest the centre of load: the fingertip pads are U-shaped, the plain mean can fall in the slot.
    loaded = np.flatnonzero(k)[p > 0]
    spot = loaded[np.argmin(((f["g"][loaded] - uv) ** 2).sum(1))]
    top_uvn = np.r_[f["g"][spot], f["top"][spot]]
    top_world = from_pad(top_uvn[None], b, w)[0]
    r = top_world - CENTER
    axial = float(r @ AXIS)
    radial = r - axial * AXIS
    out = radial / np.linalg.norm(radial)                      # from the bottle axis into the finger
    on_bottle = CENTER + axial * AXIS + RADIUS * out
    # Same column order as study/fit.py: into the bottle, around it, up.
    frame = np.column_stack([-out, np.cross(out, AXIS), -AXIS])
    rot = w[b][:3, :3]
    loc = lambda q: (q - w[b][:3, 3]) @ rot
    crown = INFO[n]["crown"]["coefficients_1_u_v_-uu_-vv_per_5mm"]
    stop = f["bare"] - f["free"]
    curves, limits = {}, {}
    ends = {str(s): strain_travel(f, s) for s in (USABLE, LIMIT)}
    for name, e in FOAM.items():
        force = lambda q, e=e: float(squeeze(f, q, e)[0].sum() * f["dA"])
        steps = np.linspace(0, ends[str(LIMIT)] - f["free"], 9)
        curves[name] = {"squash_mm": steps, "force_n": [force(f["free"] + q) for q in steps]}
        at = travel_for(f, e, FORCE[b])
        limits[name] = {"force_n_at_strain": {s: force(q) for s, q in ends.items()}, "squash_mm_at_design_force": at - f["free"],
                        "stiffness_n_per_mm_at_design_force": (force(at + 0.05) - force(at - 0.05)) / 0.1,
                        "within_limit_at_design_force": bool(at <= ends[str(LIMIT)])}
    return n, {
        "bone": b, "body": CONTACT[b][0], "design_force_n": FORCE[b],
        "local_mm": {"foam_top": loc(top_world), "film_outside": loc(top_world - FILM * out), "inward_normal": rot.T @ -out, "pad_face_normal": face(b)[:, 2]},
        "bottle_pose_hand_mm": {"foam_top": top_world, "contact_mm": on_bottle, "axis_mm": axial, "directions": frame},
        "load_centre_uv_mm": uv, "contact_spot_uv_mm": f["g"][spot],
        "foam_thickness_mm": float((f["top"] - f["low"])[spot]),
        "crown_radius_mm": {"across": 12.5 / crown[3] if crown[3] > 1e-3 else None, "along": 12.5 / crown[4] if crown[4] > 1e-3 else None},
        "gap_before_foam_mm": f["free"], "available_squash_mm": {"strain_" + s: q - f["free"] for s, q in ends.items()},
        "hard_stop_mm": stop, "force_curves": curves, "foam": limits}


def main():
    setup([])
    pads = dict(one(n) for n in PADS)
    data = {"units": "mm, N", "pose": "../target.json angles_deg", "target_angles_deg": TARGET["angles_deg"], "bottle_radius_mm": RADIUS, "film_mm": FILM,
            "foam_modulus_assumed_mpa": FOAM,
            "notes": ["Body frames equal the xpos/xmat of the same body in hardware/grip/sim and dynamics/trimmed.xml.",
                      "directions: columns are inward normal, around the bottle, up, as in study/fit.py. That order is left-handed: do not turn it into a quaternion as it stands.",
                      "squash is bottle travel along its own radius after it first presses film on foam; add gap_before_foam_mm from the fitted pose.",
                      "hard_stop_mm is the same travel until bottle and film reach plastic.",
                      "Curves stop at 50 % peak strain. Beyond that the estimate is not usable."],
            "contacts": pads}
    (HERE / "contacts.json").write_text(json.dumps(plain(data), indent=1) + "\n")
    print(f"{'pad':20}{'gap':>5} {'40%':>5} {'50%':>5} {'stop':>5} | N at 50 % soft/mid/firm | N/mm at load | shift from load centre")
    for n, r in pads.items():
        a, m = r["available_squash_mm"], r["foam"]
        print(f"{n:20}{r['gap_before_foam_mm']:5.2f} {a['strain_0.4']:5.2f} {a['strain_0.5']:5.2f} {r['hard_stop_mm']:5.2f} | "
              + " / ".join(f"{m[e]['force_n_at_strain']['0.5']:.1f}" for e in FOAM) + " | " + " / ".join(f"{m[e]['stiffness_n_per_mm_at_design_force']:.1f}" for e in FOAM)
              + f" | {np.linalg.norm(np.subtract(r['load_centre_uv_mm'], r['contact_spot_uv_mm'])):.1f}  ok {[m[e]['within_limit_at_design_force'] for e in FOAM]}")


if __name__ == "__main__":
    main()
