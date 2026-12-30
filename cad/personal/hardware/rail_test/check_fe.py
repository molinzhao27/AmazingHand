"""Compare the bending formula with the palm's own finite-element solver (../stiffness/fe.py) on the coupon meshes.

    python check_fe.py     writes fe.json, about a minute

The foot is held three ways, from a full clamp to its lower half only, to show that skewer A removes the clamp.
"""

import json
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import trimesh

import rail

sys.path.insert(0, str(rail.HERE.parent / "stiffness"))
import fe  # noqa: E402

HOLDS = {"whole_foot": 17.0, "lower_half": 9.0, "bottom_face": 0.0}


def coupon(kind):
    D = fe.elasticity(rail.E_ACROSS / 0.8, 0.8)      # 1.8 GPa in the layer, 1.44 GPa across, as in screen.py
    mesh = trimesh.load(rail.HERE / f"stl/{kind}_1.stl")
    mesh.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))   # layers along y
    solid, lo = fe.fine_grid(mesh)
    scale = fe.coarsen(fe.scale_field(solid, rail.WALL, rail.CORE), 2)
    beam = rail.spread_per_newton(rail.section(*rail.RAILS[kind]))
    out = {"formula_mm_per_N": round(beam, 3)}
    for hold, height in HOLDS.items():
        m = fe.Model(scale, lo, 2 * fe.FINE, D, lambda p: p[:, 1] <= height + 1e-6)
        y, r = m.nodes[:, 1], lambda x: np.hypot(m.nodes[:, 0] - x, m.nodes[:, 2])
        tip, top = rail.FOOT[2] + rail.GAUGE, rail.FOOT[2] + rail.GAUGE + rail.HEAD
        spots = {"string": (abs(y - tip) < 1.0, [0, tip, 0]),
                 "B": ((y > top - rail.SOCKET) & (r(0) < 3.0), [0, tip, 0]),
                 "A": ((y > rail.FOOT[2] - rail.SOCKET) & (r(rail.SIDE) < 3.0), [rail.SIDE, rail.FOOT[2], 0])}
        wrench = {k: (np.flatnonzero(s), fe.spread_load(m.nodes[s], np.array(ref))) for k, (s, ref) in spots.items()}
        F = np.zeros((3 * len(m.nodes), 1))
        ids, W = wrench["string"]
        F[(3 * ids[:, None] + np.arange(3)).ravel(), 0] = W[:, 2]
        u = m.solve(F)[:, 0].reshape(-1, 3)
        move = {k: W.T @ u[ids].ravel() for k, (ids, W) in wrench.items()}
        reach = {"A": rail.SCALE_AT, "B": rail.SCALE_AT - rail.GAUGE}
        mark = {k: move[k][2] + move[k][3] * reach[k] for k in reach}    # rotation about +x lifts +y toward +z
        out[hold] = {"A": round(mark["A"], 3), "B": round(mark["B"], 3), "B_minus_A": round(mark["B"] - mark["A"], 3)}
    out["fe_over_formula"] = round(out["whole_foot"]["B_minus_A"] / beam, 3)
    return out


def main():
    with ProcessPoolExecutor(2) as pool:
        out = dict(zip(rail.RAILS, pool.map(coupon, rail.RAILS)))
    (rail.HERE / "fe.json").write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
