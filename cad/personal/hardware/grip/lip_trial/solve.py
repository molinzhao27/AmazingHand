"""Small elastic solver on the sliced beads. One brick per printed layer, no extra packages.

It is linear and isotropic, so its numbers only rank places and versions of the same part. It is not a strength.
Coordinates are link x, link y and height above the bed, millimetres and newtons.
"""

import numba as nb
import numpy as np
from scipy import ndimage
from shapely import contains_xy

E, NU = 1700.0, 0.38  # MPa, a round PETG value. It scales movement, not stress


def brick(hx, hy, hz):
    """Stiffness of one eight-node brick, and the matrix from its nodes to stress at its centre."""
    c = E / (1 + NU) / (1 - 2 * NU)
    D = np.zeros((6, 6))
    D[:3, :3] = c * NU
    D[range(3), range(3)] = c * (1 - NU)
    D[range(3, 6), range(3, 6)] = E / 2 / (1 + NU)
    sign = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    size = np.array([hx, hy, hz])

    def B(p):
        d = np.array([[s[a] * np.prod([1 + s[b] * p[b] for b in range(3) if b != a]) / 8 * 2 / size[a] for a in range(3)] for s in sign])
        out = np.zeros((6, 24))
        for n, (x, y, z) in enumerate(d):
            out[:, 3 * n:3 * n + 3] = [[x, 0, 0], [0, y, 0], [0, 0, z], [y, x, 0], [0, z, y], [z, 0, x]]
        return out

    g = 3**-0.5
    K = sum(B((a, b, c)).T @ D @ B((a, b, c)) for a in (-g, g) for b in (-g, g) for c in (-g, g)) * size.prod() / 8
    return K, D @ B((0, 0, 0))


@nb.njit(parallel=True)
def _gather(K, near, nodes, kind, slot):
    """Each node's 27 neighbours and the 3x3 stiffness to each. near[n, c]: brick at corner c of node n, or -1."""
    to = np.full((len(near), 27), -1, np.int32)
    k = np.zeros((len(near), 27, 9), np.float32)
    for n in nb.prange(len(near)):
        for c in range(8):
            e = near[n, c]
            if e < 0:
                continue
            row = 7 - c  # brick on the high side of the node holds it as its low corner
            for m in range(8):
                s = slot[row, m]
                to[n, s] = nodes[e, m]
                for i in range(3):
                    for j in range(3):
                        k[n, s, 3 * i + j] += K[kind[e], 3 * row + i, 3 * m + j]
    return to, k


@nb.njit(parallel=True, fastmath=True)
def _times(u, out, to, k):
    for n in nb.prange(len(to)):
        a0 = a1 = a2 = 0.0
        for s in range(27):
            p = 3 * to[n, s]
            if p < 0:
                continue
            x, y, z, w = u[p], u[p + 1], u[p + 2], k[n, s]
            a0 += w[0] * x + w[1] * y + w[2] * z
            a1 += w[3] * x + w[4] * y + w[5] * z
            a2 += w[6] * x + w[7] * y + w[8] * z
        out[3 * n], out[3 * n + 1], out[3 * n + 2] = a0, a1, a2


class Block:
    def __init__(self, layers, lo, hi, cell):
        """layers: [(bottom, top, shapely area)] in the coordinates above."""
        self.cell = cell
        self.x, self.y = (np.arange(a + cell / 2, b, cell) for a, b in zip(lo, hi))
        self.z = np.array([(a, b) for a, b, _ in layers])
        X, Y = np.meshgrid(self.x, self.y, indexing="ij")
        solid = np.stack([contains_xy(g, X, Y) for *_, g in layers], 2)
        label, _ = ndimage.label(solid)
        self.solid = label == 1 + np.argmax(np.bincount(label.ravel())[1:])
        self.dropped = int(solid.sum() - self.solid.sum())
        shape = np.add(solid.shape, 1)
        cells = np.argwhere(self.solid)
        ids = np.full(shape, -1)
        corner = np.array([[i, j, k] for i in (0, 1) for j in (0, 1) for k in (0, 1)])
        for c in corner:
            ids[tuple((cells + c).T)] = 0
        at = np.argwhere(ids >= 0)
        ids[tuple(at.T)] = np.arange(len(at))
        self.nodes = np.stack([ids[tuple((cells + c).T)] for c in corner], 1)
        gx, gy = (np.r_[v - cell / 2, v[-1] + cell / 2] for v in (self.x, self.y))
        gz = np.r_[self.z[:, 0], self.z[-1, 1]]
        self.points = np.column_stack([gx[at[:, 0]], gy[at[:, 1]], gz[at[:, 2]]])
        brick_id = np.full(np.add(solid.shape, 2), -1)
        brick_id[tuple((cells + 1).T)] = np.arange(len(cells))
        # corner c of `near` is the brick on the low (0) or high (1) side of the node, which is that brick's node 7 - c
        self.near = np.stack([brick_id[tuple((at + c).T)] for c in corner], 1)
        heights, self.kind = np.unique(np.round(np.diff(self.z, axis=1)[:, 0], 4), return_inverse=True)
        made = [brick(cell, cell, h) for h in heights]
        self.K, self.S = np.stack([m[0] for m in made]), np.stack([m[1] for m in made])
        self.cells, self.kind = cells, self.kind[cells[:, 2]]
        slot = ((corner[None] - corner[:, None] + 1) * [9, 3, 1]).sum(2)
        self.stiff = _gather(self.K, self.near, self.nodes, self.kind, slot)

    def times(self, u):
        out = np.empty_like(u)
        _times(u, out, *self.stiff)
        return out

    def spread(self, points, forces, radius=0.25, side=None):
        """Nodal loads: each force is shared by the plastic nodes within `radius` of its point, or the nearest ones."""
        from scipy.spatial import cKDTree
        pick = np.arange(len(self.points)) if side is None else np.nonzero(side(self.points))[0]
        tree, f = cKDTree(self.points[pick]), np.zeros((len(self.points), 3))
        far = 0.0
        for p, v in zip(points, forces):
            hit = tree.query_ball_point(p, radius)
            if len(hit) < 4:
                d, hit = tree.query(p, 4)
                far = max(far, d.max())
            f[pick[hit]] += v / len(hit)
        if far > 0.5:
            raise ValueError(f"a load point is {far:.2f} mm from any plastic")
        return f

    def solve(self, f, fixed, tol=1e-4, most=12000):
        """fixed: (nodes, 3) booleans. Returns node movement."""
        free = (~fixed).ravel().astype(float)
        diag = self.stiff[1][:, 13, ::4].astype(float).ravel()
        b = f.ravel() * free
        u, r = np.zeros_like(b), b.copy()
        z = r / diag
        p, rz, stop = z.copy(), r @ z, tol * np.linalg.norm(b)
        for step in range(most):
            q = self.times(p) * free
            a = rz / (p @ q)
            u += a * p
            r -= a * q
            if np.linalg.norm(r) < stop:
                self.steps = step
                return u.reshape(-1, 3)
            z = r / diag
            rz, old = r @ z, rz
            p = z + rz / old * p
        raise RuntimeError(f"not converged: {np.linalg.norm(r) / np.linalg.norm(b):.1e}")

    def stress(self, u):
        """(cells x, y, z, 6) stress at brick centres: xx yy zz xy yz zx. NaN in air."""
        s = np.full((*self.solid.shape, 6), np.nan)
        ue = u[self.nodes].reshape(len(self.nodes), 24)
        s[tuple(self.cells.T)] = np.einsum("eij,ej->ei", self.S[self.kind], ue)
        return s

    def smooth(self, s, wide=0.36):
        """Mean over about one bead width in the layer, plastic only, so a voxel corner does not decide."""
        n = max(1, round(wide / self.cell))
        w = ndimage.uniform_filter(self.solid.astype(float), (n, n, 1))
        v = ndimage.uniform_filter(np.where(self.solid, np.nan_to_num(s), 0), (n, n, 1))
        return np.where(self.solid, v / np.maximum(w, 1e-9), np.nan)

    def smooth_all(self, s):
        return np.stack([self.smooth(s[..., i]) for i in range(6)], -1)
