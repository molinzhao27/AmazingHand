"""Export print geometry and reslice the PETG bottle-hand plates in Anycubic Slicer Next.

No printer connection. Use a private temporary directory per build and keep only
clean project files. The tall internal saddle is already sliced under ../pad.
"""

import argparse
import json
import tempfile
from pathlib import Path

import numpy as np
import trimesh as tm

from printing import check_slicing as slicer

from ...assist.geometry import PORTS
from ...build import print_orientation
from ...frames import write
from ...parts import Part
from ...wear.solids import mesh as step_mesh
from ..sim.model import GRIP, HW
from .assembly import BUILD, HERE, REFERENCE, make, manifest, rigid_items
from .exact import shapes

PRINT = HERE / "print"
PLATES = HERE / "plates"
NAMES = ("links", "carriers", "palm_14")


def prepare():
    parts = make()
    groups = {k: [] for k in NAMES}
    info = manifest(parts)
    steel = 0.0
    PRINT.mkdir(exist_ok=True)
    for name, kind, bone, m in rigid_items(parts):
        if kind in ("steel", "pin"):
            steel += m.volume * 0.00785
            continue
        if name == "palm_core":
            info[name]["part_stl"] = "pad/stl/palm_core_print.stl"
            continue
        if kind == "frame":
            # Preserve the analytic tunnel walls on STL export. Direct mesh Boolean
            # cuts leave coincident float32 vertices in the heel.
            exact = step_mesh("palm_14", shapes(HERE / "right_hand_14.step")[0])
            if (
                abs(exact.volume - m.volume) > 0.001 * m.volume
                or np.linalg.norm(exact.center_mass - m.center_mass) > 0.03
            ):
                raise ValueError("surface mismatch between assembly and STEP")
            m = exact
        if name in REFERENCE:
            mat = np.linalg.inv(REFERENCE[name]["print_to_hand"])
            oriented = m.copy().apply_transform(mat)
            shift = -np.r_[oriented.bounds.mean(0)[:2], oriented.bounds[0, 2]]
            oriented.apply_translation(shift)
            mat[:3, 3] += shift
            back = np.linalg.inv(mat)
        else:
            oriented, back = print_orientation(Part(name, None, kind, bone), m)
        tag = "palm_14" if kind == "frame" else name
        basename = PRINT / (tag + ".stl")
        oriented.export(basename)
        test = tm.load_mesh(basename)
        if (
            not test.is_volume
            or test.body_count != 1
            or abs(test.volume - m.volume) > max(0.04, m.volume * 0.0005)
        ):
            raise ValueError(
                (
                    name,
                    "STL reload",
                    test.is_volume,
                    test.body_count,
                    m.volume,
                    test.volume,
                )
            )
        if abs(test.bounds[0, 2]) > 0.002 or not np.allclose(
            test.apply_transform(back).bounds, m.bounds, atol=1.0e-4
        ):
            raise ValueError((name, "pose"))
        group = {"frame": "palm_14", "link": "links", "carrier": "carriers"}[kind]
        groups[group].append(tag)
        info[name].update(
            part_stl=str(basename.relative_to(GRIP)), print_to_hand=back, plate=group
        )
    assert [len(names) for names in groups.values()] == [14, 7, 1]
    out = {
        "units": "mm",
        "steel_envelope_g": round(steel, 2),
        "parts": info,
        "groups": groups,
    }
    write(HERE / "parts.json", out)
    return out


def ports(folder, report, part):
    """Resliced support centre samples, 1 mm max spacing, including new assist ports."""
    origin = tm.load_mesh(PRINT / "palm_14.stl")
    here = tm.load_mesh(folder / "in/palm_14.stl")
    t = np.linalg.inv(part["print_to_hand"])
    t[:3, 3] += here.bounds[0] - origin.bounds[0]
    (gcode,) = (folder / "again").glob("plate_*.gcode")
    support = slicer.read_gcode(gcode.read_text(errors="ignore"))[1]
    p = np.vstack(
        [np.c_[points, np.full(len(points), z)] for z, points in support.items()]
    )
    on_face = p[p[:, 2] <= 11.4, :2]
    guides = json.loads((HW / "assembly/hand_10.json").read_text())["approach"][
        "guides"
    ]
    pts = {n: g["path_mm"][0] for n, g in guides.items()}
    pts.update({n + "_assist": [x, 0, z] for n, (x, z) in PORTS.items()})
    assert len(pts) == 14
    gaps = {}
    for name, xyz in pts.items():
        xy = tm.transform_points(np.array([xyz]), t)[0, :2]
        dist = np.linalg.norm(on_face - xy, axis=1)
        gaps[name] = round(float(dist.min()), 3) if dist.size else None
    report["heel_support_spacings_mm"] = gaps
    report["checks"]["all_14_heel_axes_clear"] = all(
        x is None or x > 2.05 for x in gaps.values()
    )


def heel_mask(src, dst, meshes):
    """Block tree branches beneath the four open half-channels in the heel."""
    here = meshes["palm_14"]
    translate = here.bounds[0] - tm.load_mesh(PRINT / "palm_14.stl").bounds[0]
    part = json.loads((HERE / "parts.json").read_text())["parts"]["palm_10"]
    t = np.linalg.inv(part["print_to_hand"])
    point = tm.transform_points(np.array([[0, 7, -3.6]]), t)[0] + translate
    box = tm.creation.box(extents=[18.0, 6.0, 14.0]).apply_translation(point)
    keep = [box]
    for x in (-24.0, 24.0):
        mid = tm.transform_points(np.array([[x, 9, 0]]), t)[0] + translate
        keep.append(tm.creation.box(extents=[11, 26, 18]).apply_translation(mid))
    slicer.add_support_region(src, dst, tm.util.concatenate(keep))


def plate(key, info):
    files = [PRINT / (n + ".stl") for n in info["groups"][key]]
    support = key == "palm_14"
    loops = 4 if key == "links" else 6
    with tempfile.TemporaryDirectory(dir=BUILD) as tmp:
        root = Path(tmp)
        old = slicer.SETTINGS.copy()
        try:
            slicer.SETTINGS["wall_loops"] = str(loops)
            if support:
                slicer.SETTINGS.update(
                    support_threshold_angle="35",
                    support_remove_small_overhang="0",
                    raft_first_layer_expansion="0.5",
                    tree_support_auto_brim="0",
                    tree_support_brim_width="0.5",
                    support_object_first_layer_gap="0.7",
                )
            row = slicer.job(
                key, files, support, root, False, blocker=heel_mask if support else None
            )
        finally:
            slicer.SETTINGS.clear()
            slicer.SETTINGS.update(old)
        if support:
            ports(root / key, row, info["parts"]["palm_10"])
        row["part_grams"] = round(
            row["grams_total"] - row["grams_brim"] - row["grams_support"], 2
        )
        bad = [n for n, v in row["checks"].items() if not v]
        print(
            key,
            row["time"],
            row["part_grams"],
            "g",
            bad,
            row["slicer_warnings"],
            flush=True,
        )
        if bad:
            write(BUILD / (key + "_error.json"), row)
            raise ValueError((key, bad))
        PLATES.mkdir(exist_ok=True)
        write(PLATES / (key + ".json"), row)
        (PLATES / (key + ".3mf")).write_bytes((root / key / "clean.3mf").read_bytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reuse", action="store_true")
    parser.add_argument("--prepare-only", action="store_true")
    parser.add_argument("plates", nargs="*")
    args = parser.parse_args()
    BUILD.mkdir(parents=True, exist_ok=True)
    info = json.loads((HERE / "parts.json").read_text()) if args.reuse else prepare()
    if args.prepare_only:
        return
    for key in args.plates or NAMES:
        plate(key, info)


if __name__ == "__main__":
    main()
