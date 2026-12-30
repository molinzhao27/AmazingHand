"""Render the empty housing and removable riser from the tested solids."""

import shutil
import sys

import numpy as np
from .riser import HERE, P, R, X, check, riser
from hardware.trials.preview import mesh_of

sys.path.insert(0, str(HERE.parent / "build_guide"))
from render import View  # noqa: E402


def main():
    key = "middle_flex"
    parts, _ = check(riser(), key)
    parts["lid"] = R.lid().translate((X[key], P.y_release, P.plate_top))
    view = View((-0.45, 0.37, -0.80), (0, 0, 1))
    for name, part in parts.items():
        tone = {
            "riser": "#77b1b0",
            "base": "#667e88",
            "lid": "#ecebe3",
            "board_cutaway": "#e8dfce",
        }.get(name, "steel")
        view.add(mesh_of(part), tone)
    axis = X[key], P.z
    view.tube([[axis[0], y, axis[1]] for y in (151, 312)], "curl", 1.15)
    view.tube(
        P.paths(np.linspace(312, 378, 201), P.lift)[P.keys.index(key)], "spread", 2.0
    )
    file, _ = view.png("lane", dpi_mm=8, line=0.16)
    shutil.copyfile(file, HERE / "preview.png")


if __name__ == "__main__":
    main()
