"""Make reslice-tested Kobra X projects for desk hardware missing from the hand plates."""

from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import tempfile
from printing import check_slicing as slicer
from hardware.frames import write
from .paths import HW, HERE

OUT = HERE / "plates"
JOBS = {
    "dummy_drum_mount": [HW / "drum_test/dummy_servo.stl"],
    "wear_pair": sorted((HW / "wear/stl").glob("*.stl")),
    "sheath_test": sorted((HW / "sheaths/stl").glob("*.stl")),
    "rear_comb": [HERE / "stl/rear_comb.stl"],
    "front_comb": [HERE / "stl/front_comb.stl"],
    "spring_module": sorted((HW / "splay/stl").glob("*.stl")),
    "one_release": sorted((HW / "release/stl").glob("*.stl")),
    "first_shuttles": sorted((HW / "release/stl").glob("*_*.stl")),
    **{
        f"{digit}_check_cord": [
            HW / f"synchronizer/stl/{digit}_{part}_trial.stl"
            for part in ("base", "proximal", "middle", "distal")
        ]
        for digit in ("index", "middle", "ring", "little")
    },
}


def run(n, files=None, output=OUT):
    with tempfile.TemporaryDirectory() as d:
        path = Path(d)
        files = list(JOBS[n] if files is None else files)
        if n in ("one_release", "line_test"):
            other = path / "seat_b.stl"
            other.write_bytes((HW / "release/stl/seat.stl").read_bytes())
            files.append(other)
        if n == "sheath_test":
            gate = path / "gate_b.stl"
            gate.write_bytes((HW / "sheaths/stl/gate.stl").read_bytes())
            files.append(gate)
        project = slicer.job(n, files, False, path, False)
        bad = [k for k, v in project["checks"].items() if not v]
        project["part_grams"] = round(
            project["grams_total"] - project["grams_brim"] - project["grams_support"], 2
        )
        print(
            n,
            project["time"],
            project["part_grams"],
            project["slicer_warnings"],
            "failures",
            bad,
            flush=True,
        )
        if bad:
            raise RuntimeError(f"Withholding {n} because {bad}")
        (output / (n + ".3mf")).write_bytes((path / n / "clean.3mf").read_bytes())
        return project


if __name__ == "__main__":
    assert all(
        len(JOBS[k]) == v
        for k, v in zip(JOBS, [1, 2, 3, 1, 1, 5, 7, 4, 4, 4, 4, 4], strict=True)
    )
    OUT.mkdir(exist_ok=True)
    with ProcessPoolExecutor(3) as pool:
        projects = dict(zip(JOBS, pool.map(run, JOBS)))
    write(HERE / "printing.json", projects)
