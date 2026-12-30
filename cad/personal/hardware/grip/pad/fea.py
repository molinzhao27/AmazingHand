"""Rough stiffness of the PETG saddle under the bottle. Linear voxel model, contact-only seats.

    python fea.py       # about half a minute. Writes fea.json

The seats can only push. The fork and the thread tie can only pull. Voxels of 0.8 mm put about three
elements through the plate, so read the result as an estimate, not a strength certificate.
"""
import json

import numpy as np
import scipy.sparse as sp
import trimesh as tm
from scipy.sparse.linalg import splu

from build import HERE, P, SURF

H, E, NU = 0.8, 1500.0, 0.38       # mm, MPa across printed layers (assumed), Poisson
LOAD = 6.0                         # N
SEAT_N_MM = 500.0                  # each seat corner, stands for local squash
FORK_N_MM, TIE_N_MM = 12.0, 20.0   # assumed holding stiffness


def hexa():
    """Eight-node brick with incompatible bending modes condensed out, so thin plates are not too stiff."""
    c = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
    D = np.zeros((6, 6))
    D[:3, :3] = NU
    D[range(3), range(3)] = 1 - NU
    D[range(3, 6), range(3, 6)] = (1 - 2 * NU) / 2
    D *= E / ((1 + NU) * (1 - 2 * NU))
    K = np.zeros((33, 33))
    for q in c / np.sqrt(3):
        g = np.array([[c[i, a] * np.prod([1 + c[i, b] * q[b] for b in range(3) if b != a]) / 8 for a in range(3)] for i in range(8)])
        g = np.vstack([g, np.diag(-2 * q)]) * 2 / H
        B = np.zeros((6, 33))
        for i, (x, y, z) in enumerate(g):
            B[:, 3 * i:3 * i + 3] = [[x, 0, 0], [0, y, 0], [0, 0, z], [y, x, 0], [0, z, y], [z, 0, x]]
        K += B.T @ D @ B * (H / 2) ** 3
    return K[:24, :24] - K[:24, 24:] @ np.linalg.solve(K[24:, 24:], K[24:, :24])


def model():
    m = tm.load_mesh(HERE / "stl/palm_core.stl")
    v = m.voxelized(H).fill()
    idx = v.sparse_indices
    mid = v.indices_to_points(idx)
    keep = m.contains(mid)
    idx = idx[keep] - idx[keep].min(0)
    mid = mid[keep]
    c = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)])
    corner = (idx[:, None] + c).reshape(-1, 3)
    node, inv = np.unique(corner, axis=0, return_inverse=True)
    el = inv.reshape(-1, 8)
    xyz = node * H + (mid - idx * H).mean(0) - H / 2
    dof = (el[:, :, None] * 3 + np.arange(3)).reshape(len(el), 24)
    k = hexa()
    K = sp.coo_matrix((np.tile(k.ravel(), len(el)), (np.repeat(dof, 24, 1).ravel(), np.tile(dof, (1, 24)).ravel()))).tocsr()
    return K, xyz, len(el) * H ** 3 / m.volume


def top_nodes(xyz, x0, x1, y0, y1, z):
    s = (xyz[:, 0] > x0) & (xyz[:, 0] < x1) & (xyz[:, 1] > y0) & (xyz[:, 1] < y1) & (np.abs(xyz[:, 2] - z) < 0.75)
    return np.where(s)[0]


def patches(xyz, ids):
    """Split a seat into four corners, each one spring."""
    q = xyz[ids, :2] > np.median(xyz[ids, :2], axis=0)
    return [g for a in (0, 1) for b in (0, 1) if len(g := ids[(q[:, 0] == a) & (q[:, 1] == b)])]


def solve(u0, flex, k, sign):
    """Reactions of one-way springs: sign +1 pushes back when the plate moves up, -1 when it moves down."""
    on = np.ones(len(k), bool)
    for step in range(60):
        i = np.where(on)[0]
        r = np.zeros(len(k))
        r[i] = np.linalg.solve(flex[np.ix_(i, i)] + np.diag(1 / k[i]), u0[i])
        w = u0 - flex @ r
        new = np.where(on, r * sign > 0, w * sign > 0)
        if (new == on).all():
            return r
        on = new
    raise SystemExit("contact did not settle")


def main():
    K, xyz, fill = model()
    info = json.loads((HERE / "build.json").read_text())
    n = len(xyz)
    groups = [(k, g) for k, z in info["seats_z"].items() for g in patches(xyz, top_nodes(xyz, *P["seats"][k], np.mean(z)))]
    h = P["heel_land"]
    groups += [("heel", g) for g in patches(xyz, top_nodes(xyz, *h["x"], *h["y"], h["heel_z"] - h["gap"]))]
    f = P["fork"]
    groups.append(("fork", np.argsort(np.linalg.norm(xyz - [f["x"], 56, -4], axis=1))[:12]))
    groups += [("tie", np.argsort(np.linalg.norm(xyz[:, :2] - q, axis=1))[:12]) for q in P["tie_holes"]["xy"]]
    names = [k for k, _ in groups]
    k = np.array([FORK_N_MM if m == "fork" else TIE_N_MM / 2 if m == "tie" else SEAT_N_MM for m in names])
    sign = np.array([-1 if m in ("fork", "tie") else 1 for m in names])

    skin = np.abs(xyz[:, 2] - SURF.ev(xyz[:, 0], xyz[:, 1]) - P["face_mm"]) < 0.7
    cases = {"bottle": ((27.0, 77.0), (7, 7)), "mid_palm": ((5.0, 38.0), (10, 10)), "hypothenar": ((27.0, 38.0), (8, 10))}
    loads = [np.where(skin & (np.linalg.norm((xyz[:, :2] - c) / r, axis=1) < 1))[0] for c, r in cases.values()]
    B = np.zeros((3 * n, len(groups) + len(loads)))
    for j, g in enumerate([g for _, g in groups] + loads):
        B[3 * g + 2, j] = 1 / len(g)
    # a trace of ground stiffness removes rigid motion, 0.04 N/mm in all
    U = splu((K + sp.eye(3 * n) * (0.04 / n)).tocsc(), permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0,
             options={"SymmetricMode": True}).solve(B)
    m = len(groups)
    flex = B[:, :m].T @ U[:, :m]
    out = {"voxels_to_cad_volume": round(fill, 3), "nodes": n, "assumed_E_MPa": E}
    for j, (name, (c, _)) in enumerate(cases.items()):
        for tie in (True, False) if name == "bottle" else (True,):
            use = np.array([tie or q != "tie" for q in names])
            u0 = B[:, :m].T @ U[:, m + j] * LOAD
            r = np.zeros(m)
            r[use] = solve(u0[use], flex[np.ix_(use, use)], k[use], sign[use])
            u = U[:, m + j] * LOAD - U[:, :m] @ r
            react = {q: round(float(np.abs(r[[i for i, z in enumerate(names) if z == q]]).sum()), 2) for q in dict.fromkeys(names)}
            out[name if tie else name + "_without_tie"] = {
                "newton": LOAD, "at_xy": list(c), "sag_at_load_mm": round(float(B[:, m + j] @ u), 3),
                "largest_sag_mm": round(float(np.abs(u[2::3]).max()), 3), "carried_by_N": react,
                "balance_N": round(float((r * 1).sum()), 2)}
    (HERE / "fea.json").write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
