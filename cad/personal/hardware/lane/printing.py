"""Two optional project files for the unpowered transmission check."""

from hardware.layout.printing import run
from hardware.frames import write
from .riser import HERE

HW = HERE.parent
JOBS = {
    "line_test": [
        HERE / "stl/lane_riser.stl",
        *(HW / f"release/stl/{n}.stl" for n in ("base", "lid", "seat")),
    ],
    "middle_only": [
        HW / f"assembly/stl/middle_{n}.stl"
        for n in ("splay_base", "proximal", "middle", "distal")
    ],
}


def main():
    plates = HERE / "plates"
    plates.mkdir(exist_ok=True)
    write(
        HERE / "printing.json", {n: run(n, parts, plates) for n, parts in JOBS.items()}
    )


if __name__ == "__main__":
    main()
