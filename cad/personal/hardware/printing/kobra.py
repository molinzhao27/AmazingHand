"""Prepare the ten-line hand's PETG plates using Anycubic Slicer Next.

From cad/personal: python -m hardware.printing.kobra [one_plate ...]
Uses the network-disabled slicer. No printer connection or G-code in the output.
"""

import json
import tempfile
import sys
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import trimesh as tm
from printing import check_slicing as slicer
from hardware.frames import ROOT, ASM, write
from rig import HERE

DEST = Path(__file__).resolve().parent
PLATES = DEST / "plates"


def jobs():
    items = json.loads((ASM / "hand_10.json").read_text())["parts"]
    groups = {
        group: [HERE / o["stl"] for o in items.values() if o["group"] == group]
        for group in ("frame", "link", "carrier")
    }
    assert [len(group) for group in groups.values()] == [1, 14, 6]
    assert len(set(p.stem for g in groups.values() for p in g)) == 21
    jig = ROOT / "return_tuning/stl"
    bench = ROOT / "bench/stl"
    return {
        "links": (groups["link"], False),
        "carriers": (groups["carrier"], False),
        "palm_10": (groups["frame"], True),
        "passive_jig": (
            [p for p in sorted(jig.glob("*.stl")) if "tpu" not in p.stem],
            False,
        ),
        "sheath_fit": ([bench / "port_coupon.stl", bench / "sheath_cap.stl"], False),
        "wrist_fit": (
            [
                bench / "sheath_adapter.stl",
                bench / "sheath_cap.stl",
                bench / "sheath_cap_copy.stl",
            ],
            False,
        ),
        "stand": ([bench / "stand_upright.stl", bench / "stand_base.stl"], False),
        **{k: slicer.JOBS[k] for k in ("coupon", "bench_index_coupon")},
    }


def port_check(job_folder, project):
    """Test the resliced support extrusions against each line, in print coordinates."""
    manifest = json.loads((ASM / "hand_10.json").read_text())
    t = np.linalg.inv(np.array(manifest["parts"]["palm_10"]["print_to_hand"]))
    arranged = tm.load(job_folder / "in/palm_10.stl")
    t[:3, 3] += arranged.bounds[0] - tm.load(ASM / "stl/palm_10.stl").bounds[0]
    (gcode,) = (job_folder / "again").glob("plate_*.gcode")
    support = slicer.read_gcode(gcode.read_text(errors="ignore"))[1]
    p = np.vstack(
        [np.c_[points, np.full(len(points), z)] for z, points in support.items()]
    )
    # Points along a support extrusion are sampled at <=1 mm. The heel holes
    # have 1.3 mm radius. Allow 0.25 extra for bead width and 0.5 for sampling.
    on_face = p[p[:, 2] <= 11.4, :2]
    out = {}
    for name, row in manifest["approach"]["guides"].items():
        origin = tm.transform_points(np.array(row["path_mm"]), t)[0, :2]
        d = np.linalg.norm(on_face - origin, axis=1)
        out[name] = round(float(d.min()), 3)
    project["support_to_heel_axis_mm"] = out
    project["checks"]["ten_ports_have_no_support"] = min(out.values()) > 2.05


def make(name):
    files, supports = jobs()[name]
    with tempfile.TemporaryDirectory() as temp:
        base = Path(temp)
        # The fitting uses two identical caps. Object names must stay unique.
        if name == "wrist_fit":
            copy = base / files[-1].name
            copy.write_bytes(files[-2].read_bytes())
            files[-1] = copy
        project = slicer.job(name, files, supports, base, False)
        folder = base / name
        if name == "palm_10":
            port_check(folder, project)
        project["part_grams"] = round(
            project["grams_total"] - project["grams_brim"] - project["grams_support"], 2
        )
        bad = [c for c, v in project["checks"].items() if not v]
        print(
            name,
            project["time"],
            project["part_grams"],
            "checks failed",
            bad,
            project["slicer_warnings"],
            flush=True,
        )
        write(PLATES / (name + ".json"), project)
        if not bad:
            (PLATES / (name + ".3mf")).write_bytes((folder / "clean.3mf").read_bytes())
        return not bad


def main():
    PLATES.mkdir(parents=True, exist_ok=True)
    names = sys.argv[1:] or list(jobs())
    with ProcessPoolExecutor(max_workers=3) as pool:
        outcomes = list(pool.map(make, names))
    if not all(outcomes):
        raise SystemExit(
            "An invalid project was withheld. See individual plate reports."
        )
    if set(names) == set(jobs()):
        data = {n: json.loads((PLATES / (n + ".json")).read_text()) for n in jobs()}
        items = json.loads((ASM / "hand_10.json").read_text())["parts"]
        steel = (
            sum(
                item["volume_mm3"]
                for item in items.values()
                if item["group"] in ("pin", "steel")
            )
            * 0.00785
        )
        petg = sum(data[k]["part_grams"] for k in ("links", "carriers", "palm_10"))
        write(
            DEST / "report.json",
            dict(
                plates=data,
                petg_g=round(petg, 2),
                steel_envelopes_g=round(steel, 2),
                dry_hand_g=round(petg + steel, 2),
                wrist_fitting_petg_g=data["wrist_fit"]["part_grams"],
            ),
        )
        print(f"Bare hand parts: {petg:.1f} g PETG and approx {steel:.1f} g steel")


if __name__ == "__main__":
    main()
