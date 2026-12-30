"""Slice the PETG bench interface, controller supports and optional supported slip test."""

import argparse
import shutil
import tempfile
from pathlib import Path

import trimesh

from printing import check_slicing as slicer

from ...frames import write
from ..sim.model import GRIP, HW

ASSETS = {
    "stand_base": (HW / "bench", {"stand_base": 1}),
    "heel_adapter": (HW / "bench", {"sheath_adapter": 1, "sheath_cap": 2}),
    "port_coupon": (HW / "bench", {"port_coupon": 1}),
    "panel": (GRIP / "power", {"control_panel": 1, "board_spacer": 4}),
    "sled": (GRIP / "fixture", {"saddle": 2, "post": 2}),
    "first_wheel": (GRIP / "fixture", {"fork": 1, "wheel": 1}),
    "idler_batch": (GRIP / "fixture", {"fork": 5, "wheel": 5}),
}


def slice_one(name):
    folder, items = ASSETS[name]
    with tempfile.TemporaryDirectory() as stage:
        t = Path(stage)
        sources = []
        for key, count in items.items():
            source = folder / "stl" / f"{key}.stl"
            m = trimesh.load_mesh(source)
            assert m.is_volume, source
            for i in range(count):
                path = t / (key + ("_" + str(i + 1) if count > 1 else "") + ".stl")
                shutil.copyfile(source, path)
                sources.append(path)
        row = slicer.job(name, sources, False, t, False)
        failures = [k for k, v in row["checks"].items() if not v]
        print(name, row["time"], row["grams_total"], "g", failures, flush=True)
        if failures:
            print(row["overhangs_reaching_2mm_or_starting_in_air"][:3], flush=True)
            return False
        dest = folder / ("grip_plates" if folder == HW / "bench" else "plates")
        if folder == HW / "bench":
            dest = GRIP / "kit" / "bench"
        dest.mkdir(exist_ok=True)
        write(dest / (name + ".json"), row)
        shutil.copyfile(t / name / "clean.3mf", dest / (name + ".3mf"))
    return True


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("names", nargs="*")
    args = parser.parse_args()
    results = [slice_one(key) for key in (args.names or ASSETS)]
    if not all(results):
        raise SystemExit("one or more projects failed")
