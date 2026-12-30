"""Generate reproducible held-object runs and a standard portable MuJoCo scene."""

import csv
import json
import tempfile
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

import mujoco as mj
import numpy as np

from ..sim.model import TARGET, package
from .contact import FITS, HERE, PRELOAD, Case, M, build, scene, settle, trial
from .statics import NOMINAL, ORIGINAL, encode


def cases():
    config = Case()
    for key, params in [
        ("nominal", {}),
        ("low_friction", {"mu": 0.4}),
        ("moderate_friction", {"mu": 0.6}),
        ("better_grip", {"mu": 1.0}),
        ("double_mass", {"mass": M * 2}),
        ("narrow", {"diameter_error_mm": -1.0}),
        ("wide", {"diameter_error_mm": 1.0}),
        ("one_mm_palm_shim", {"palm_backing_mm": 1.0}),
        ("shim_and_mu06", {"palm_backing_mm": 1.0, "mu": 0.6}),
        ("shim_and_double_mass", {"palm_backing_mm": 1.0, "mass": 2 * M}),
        ("slightly_off", {"step_out_mm": 1.0}),
        ("com_down", {"offset_mm": 15.0}),
        ("more_compliant", {"contact_time": 0.003}),
        ("stiffer", {"contact_time": 0.001}),
        ("dry_threshold", {"mu": 0.7}),
        ("poor_grip", {"mu": 0.3}),
        ("abrupt_release", {"transfer_s": 0.0}),
        ("unsupported_start", {"seat_s": 0.0, "transfer_s": 0.0}),
        ("joint_ramp", {"staged": False, "seat_s": 0.2}),
        ("single_site", {"probes": 0, "patch_radius_mm": 4.5}),
        ("first_contact", {"probes": 1}),
        ("fewer_probes", {"probes": 12}),
        ("smaller_probes", {"patch_radius_mm": 0.5}),
        ("bigger_probes", {"patch_radius_mm": 2.0}),
        ("less_foam", {"foam": "middle"}),
        ("soft_foam", {"foam": "soft"}),
        ("rigid_foam", {"foam": "rigid"}),
        ("thin_film", {"film_mm": 0.07}),
        ("one_spring_rate", {"directional": False}),
        ("open_spread", {"free_side": True}),
        ("rigid_side_stops", {"rigid_limits": True}),
        ("less_stiff_drive", {"line_n_mm": 0.8}),
        ("stiffer_drive", {"line_n_mm": 3.5}),
        ("no_compliance_bias", {"line_n_mm": 0.0}),
        ("solver10", {"impratio": 10.0}),
        ("solver100", {"impratio": 100.0}),
        ("solver500", {"impratio": 500.0}),
        ("solver1000", {"impratio": 1000.0}),
        ("solver4000", {"impratio": 4000.0}),
        ("solver10000", {"impratio": 10000.0}),
        ("noslip", {"impratio": 100.0, "noslip": 5}),
        ("noslip_low_mu", {"mu": 0.4, "impratio": 100.0, "noslip": 5}),
        ("old_drive", {}),
        ("high_drag_film", {}),
        ("tight_web", {}),
        ("less_pretension", {}),
        ("coupon_limit", {}),
        ("half_timestep", {"dt": 0.000125}),
        ("twice_timestep", {"dt": 0.0005}),
        ("no_palm", {"missing": (0,)}),
        ("no_thumb_tip", {"missing": (15,)}),
        ("perfectly_smooth", {"mu": 0.0001}),
        ("no_pull", {"no_pull": True}),
        ("more_cable_drag", {}),
    ]:
        yield key, replace(config, **params)
    for index in range(1, 6):
        yield "fit_" + str(index), replace(config, pose=index)


def run(task):
    label, case = task
    rig = {
        "old_drive": ORIGINAL,
        "more_cable_drag": replace(NOMINAL, cable_mu=0.21),
        "high_drag_film": replace(NOMINAL, film="high"),
        "tight_web": replace(NOMINAL, web="seated"),
    }.get(label, NOMINAL)
    args = {}
    if label in ("less_pretension", "coupon_limit"):
        args["ctrl"] = [8.0 if label == "less_pretension" else 5.0 / 0.9] * 4 + [
            PRELOAD[4]
        ]
    data = trial(
        case, rig, detail=label in {"nominal", "low_friction", "double_mass"}, **args
    )
    trace = data.pop("trace", None)
    if trace:
        with (HERE / (label + ".csv")).open("w", newline="") as fp:
            writer = csv.writer(fp, lineterminator="\n")
            writer.writerow(
                [
                    "time_s",
                    "slip_mm",
                    "tilt_deg",
                    "normal_n",
                    "contacts",
                    "x_mm",
                    "y_mm",
                    "z_mm",
                    "qw",
                    "qx",
                    "qy",
                    "qz",
                    "thumb_seat_nmm",
                ]
            )
            for time, slip, tilt, normal, count, q, forces, motor, seat in trace:
                writer.writerow(
                    np.r_[
                        time,
                        slip,
                        tilt,
                        normal,
                        count,
                        q[19:22] * 1000,
                        q[22:],
                        seat[-1],
                    ].round(6)
                )
    return {"label": label, "case": asdict(case), "rig": asdict(rig), "result": data}


def portable():
    wall = HERE / "hold.zip"
    case = Case()
    # Load the *seated* screws in the portable hold model, not the backed-off
    # variants in the joint studio. Give it the actual release velocity.
    with tempfile.TemporaryDirectory() as tmp:
        scene_zip = package(Path(tmp) / "seated.zip", seated=True)
        xml, assets = scene(with_mesh=scene_zip)
    root = ET.fromstring(xml)
    m0, d0 = build()
    state = settle(case, NOMINAL, FITS[0], PRELOAD, m0, d0)
    assert state["transfer_end_support_n"] < 1.0e-6
    key = root.find("keyframe/key")
    for name in ("qpos", "qvel", "ctrl"):
        key.set(name, " ".join(format(x, ".17g") for x in getattr(d0, name)))
    # The visual and fast versions must have identical dynamic parameters,
    # despite the extra static mount and decorative geometry in the former.
    xml = ET.tostring(root, encoding="unicode")
    with ZipFile(wall, "w") as out:
        for name, dat in {"hold.xml": xml, **assets}.items():
            out.writestr(
                ZipInfo(name), dat, compress_type=ZIP_DEFLATED, compresslevel=9
            )
    with ZipFile(wall) as pack:
        m = mj.MjModel.from_xml_string(
            pack.read("hold.xml").decode(),
            {k: pack.read(k) for k in pack.namelist() if k != "hold.xml"},
        )
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, 0)
    np.testing.assert_allclose(m.qpos0, m0.qpos0, atol=1e-10)
    np.testing.assert_allclose(d.qpos, d0.qpos, atol=1e-10)
    np.testing.assert_allclose(d.qvel, d0.qvel, atol=1e-10)
    assert not np.any(m.geom_contype[m.geom_group == 1])
    assert m.nmesh == 93 and m.nmocap == 0 and m.neq == 0
    mj.mj_step(m, d, nstep=round(TARGET["hold_seconds"] / m.opt.timestep))
    assert d.ncon > 0 and not d.warning.number.any()
    final_mm = d.body("bottle").xpos * 1000
    ref = np.loadtxt(HERE / "nominal.csv", delimiter=",", skiprows=1)[-1, 5:8]
    np.testing.assert_allclose(final_mm, ref, atol=0.05, rtol=0.0)
    return wall


def main():
    data = []
    with ProcessPoolExecutor(max_workers=4) as pool:
        for row in pool.map(run, cases()):
            data.append(row)
            r = row["result"]
            print(
                row["label"],
                f"{r['simulated_s']:.1f} s, {r['max_travel_mm']:.2f} mm travel, {r['max_axial_mm']:.2f} mm slip, {r['max_tilt_deg']:.2f} deg tilt, screen {r['screen']}",
                flush=True,
            )
    (HERE / "trials.json").write_text(
        json.dumps(data, indent=2, allow_nan=False, default=encode) + "\n"
    )
    print(portable())


if __name__ == "__main__":
    main()
