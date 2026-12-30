"""Shortest taut string through an ordered set of circular guides.

Each guide point has two local coordinates constrained to the disc.
For each segment, add a length variable and bound its three-dimensional
norm by that length. Minimizing their sum is a sparse second-order cone
program. The endpoints have zero radius and are fixed, with no variables.
"""

from functools import lru_cache

import clarabel as cp
import numpy as np
import scipy.sparse as sp


@lru_cache(maxsize=16)
def _topology(n):
    variable_count = 2 * (n - 2)
    # Pad the (n - 2) variable pairs with two fixed endpoints.
    select = sp.eye(n - 2, n, k=1, format="csc").T
    difference = sp.diags(([-1.0] * (n - 1), [1.0] * (n - 1)), (0, 1), (n - 1, n))
    J = sp.kron(difference @ select, sp.eye(3), format="csc")
    t = sp.eye(n - 1, format="csc")
    disc_uv = sp.kron(sp.eye(n - 2), np.eye(3)[:, 1:], format="csc")
    cone_xyz = sp.kron(t, np.eye(4)[:, 1:], format="csc")
    cone_t = sp.kron(t, np.eye(4)[:, :1], format="csc")
    cones = [cp.SecondOrderConeT(3) for _ in range(n - 2)] + [
        cp.SecondOrderConeT(4) for _ in range(n - 1)
    ]
    q = np.r_[np.zeros(variable_count), np.ones(n - 1)]
    P = sp.csc_matrix((len(q), len(q)))
    settings = cp.DefaultSettings()
    settings.verbose = False
    settings.max_threads = 1
    settings.tol_feas = 1.0e-9
    settings.tol_gap_abs = 1.0e-9
    settings.tol_gap_rel = 1.0e-10
    return P, q, disc_uv, cone_xyz @ J, cone_t, cones, settings


def route(centers, u, v, radius):
    n = len(centers)
    if (
        len(radius) != n
        or n < 3
        or np.any(radius[1:-1] <= 0)
        or np.any(radius[[0, -1]] != 0)
    ):
        raise ValueError(
            "Expected a fixed endpoint at each end and positive guide radii"
        )
    P, q, disc, xyz, lengths, cones, options = _topology(n)
    B = np.stack([u[1:-1], v[1:-1]], axis=-1)
    basis = sp.bsr_matrix(
        (B, np.arange(n - 2), np.arange(n - 1)), shape=(3 * (n - 2), 2 * (n - 2))
    )
    A = sp.bmat([[disc, None], [xyz @ basis, lengths]], format="csc")
    b = np.zeros(A.shape[0])
    k = 3 * (n - 2)
    b[:k:3] = radius[1:-1]
    b[k:].reshape(-1, 4)[:, 1:] = np.diff(centers, axis=0)
    opt = cp.DefaultSolver(P, q, -A, b, cones, options).solve()
    if opt.status not in (cp.SolverStatus.Solved, cp.SolverStatus.AlmostSolved):
        raise ValueError(f"Taut path failed: {opt.status}")
    uv = np.array(opt.x[: 2 * (n - 2)]).reshape(-1, 2)
    nodes = centers.copy()
    nodes[1:-1] += np.einsum("nij,nj->ni", B, uv)
    arc = np.linalg.norm(np.diff(nodes, axis=0), axis=1).sum()
    check = np.max(np.linalg.norm(uv, axis=1) - radius[1:-1])
    if not np.isfinite(arc) or check > 2.0e-6 or abs(arc - opt.obj_val_dual) > 1.0e-4:
        raise ValueError(("Path residual", check, arc, opt.obj_val_dual))
    result = np.zeros((n, 2))
    result[1:-1] = uv / radius[1:-1, None]
    return nodes, result.ravel()
