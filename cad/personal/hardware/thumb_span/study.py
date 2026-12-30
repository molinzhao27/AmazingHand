"""Which hinge axis gives both the open spread and the outside fist. About 20 s, prints a table.

    .venv/bin/python cad/personal/hardware/thumb_span/study.py

Every row keeps the rest pose exactly. One line bends the thumb, so the fist uses the coupled
bends of poses.opposition(). Outline gaps come from the tapered finger outlines, not the cores.
"""

import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.optimize import minimize_scalar

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from hardware import poses  # noqa: E402
from hardware.frames import Kinematics  # noqa: E402
from hardware.thumb_span import module as span  # noqa: E402
from hardware.thumb_span.check import pad  # noqa: E402

Q_MAX = 40.0
# phi, psi. The first is the approved axis with only the stop moved.
AXES = [(8, 0), (14, -6), (17, -3), (20, -6), (20, -3), (20, 0), (24, -3), (28, 0), (32, 0), (36, 10), (40, 10), (45, 5), (50, -10)]


def row(axis):
    span.configure(PHI=float(axis[0]), PSI=float(axis[1]))
    joint, direction, _ = span.frames()
    kin = Kinematics()
    kin.interfaces["thumb"].update(pivot=joint[:3, 3], axis=direction, limits=[-45.0, Q_MAX])
    target = kin.hand.landmarks("spread")["thumb"][1:]
    pose = lambda q: {**kin.rest, "thumb": np.array([q, 0.0, 0.0])}  # noqa: E731
    err = lambda q: np.linalg.norm(kin.points(pose(q))["thumb"] - target, axis=1)  # noqa: E731
    q = minimize_scalar(lambda x: np.sum(err(x) ** 2), bounds=(-45, 0), method="bounded").x
    a, b = kin.world(pose(q))[15, :3, :3], kin.hand.frames("spread")[4, 2, :3, :3]
    turn = np.degrees(np.arccos(np.clip((np.trace(a.T @ b) - 1) / 2, -1, 1)))
    fist = poses.presets(kin)["fist"]
    gap = poses.thumb_clearance(kin, fist)
    return (*axis, q, *err(q), turn, *fist["thumb"], gap["index"], gap["middle"], pad(kin, fist))


if __name__ == "__main__":
    print("| phi | psi | open q | MCP err | IP err | tip err | tip turn | fist q | MCP | IP | index gap | middle gap | pad facing |")
    print("|" + "---|" * 13)
    with ProcessPoolExecutor(5) as pool:
        for r in pool.map(row, AXES):
            print("|", " | ".join([f"{v:.0f}" for v in r[:2]] + [f"{v:.1f}" for v in r[2:-3]] + [f"{v:.2f}" for v in r[-3:]]), "|")
