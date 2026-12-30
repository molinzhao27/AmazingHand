"""Voxel finite elements for the printed palm. Units N, mm, MPa.

Cubes with incompatible bending modes, one stiffness scale per cube (wall, infill and
partly filled surface cubes averaged from a finer grid). y is the print direction.
Planes of nodes are eliminated from the fingertips to the wrist with dense Cholesky, so
all unit loads are solved directly and exactly, without an iterative tolerance.
"""

import numpy as np
import scipy.linalg as sl
import scipy.sparse as sp
import vtk
from scipy import ndimage
from scipy.sparse.csgraph import connected_components
from vtk.util import numpy_support as vn

FINE = 0.35
NU = 0.38
CORNERS = np.array(
    [[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)], dtype=int
)


def fine_grid(mesh, shift=0.0, pad=12):
    """Solid mask on FINE cells. Cell planes start exactly on the wrist face y = 0."""
    lo = mesh.bounds[0] - [pad * FINE, 0, pad * FINE] - np.array([shift, 0, shift])
    lo[1] = 0.0
    n = np.ceil((mesh.bounds[1] - lo) / FINE).astype(int) + [pad, 0, pad]
    n = (np.ceil(n / 12) * 12).astype(int)  # 12 divides into every tested element size
    poly = vtk.vtkPolyData()
    pts = vtk.vtkPoints()
    pts.SetData(vn.numpy_to_vtk(np.asarray(mesh.vertices), deep=True))
    cells = np.c_[np.full(len(mesh.faces), 3), mesh.faces].astype(np.int64).ravel()
    ca = vtk.vtkCellArray()
    ca.SetCells(len(mesh.faces), vn.numpy_to_vtkIdTypeArray(cells, deep=True))
    poly.SetPoints(pts)
    poly.SetPolys(ca)
    img = vtk.vtkImageData()
    img.SetSpacing(FINE, FINE, FINE)
    img.SetDimensions(*n.tolist())
    img.SetOrigin(*(lo + FINE / 2).tolist())
    img.AllocateScalars(vtk.VTK_UNSIGNED_CHAR, 1)
    vn.vtk_to_numpy(img.GetPointData().GetScalars())[:] = 1
    st = vtk.vtkPolyDataToImageStencil()
    st.SetInputData(poly)
    st.SetOutputOrigin(img.GetOrigin())
    st.SetOutputSpacing(img.GetSpacing())
    st.SetOutputWholeExtent(img.GetExtent())
    out = vtk.vtkImageStencil()
    out.SetInputData(img)
    out.SetStencilConnection(st.GetOutputPort())
    out.ReverseStencilOff()
    out.SetBackgroundValue(0)
    out.Update()
    a = vn.vtk_to_numpy(out.GetOutput().GetPointData().GetScalars())
    return a.reshape(n[::-1]).transpose(2, 1, 0).astype(bool), lo


def scale_field(solid, wall, core):
    """1 in the perimeters and skins, `core` in the sparse infill."""
    if core >= 1:
        return solid.astype(np.float32)
    # Pad at the wrist: the bed skin is an outside surface too.
    depth = ndimage.distance_transform_edt(np.pad(solid, 1))[1:-1, 1:-1, 1:-1] * FINE
    return np.where(solid, np.where(depth <= wall, 1.0, core), 0).astype(np.float32)


def coarsen(a, k):
    s = np.array(a.shape) // k
    return a.reshape(s[0], k, s[1], k, s[2], k).mean(axis=(1, 3, 5))


def elasticity(E, ratio):
    """Across-layer (y) Young's and shear stiffness are both `ratio` of in-plane."""
    S = np.zeros((6, 6))  # order xx yy zz yz xz xy
    S[0, 0] = S[2, 2] = 1 / E
    S[1, 1] = 1 / (ratio * E)
    S[0, 2] = S[2, 0] = S[0, 1] = S[1, 0] = S[1, 2] = S[2, 1] = -NU / E
    G = E / (2 * (1 + NU))
    S[4, 4] = 1 / G
    S[3, 3] = S[5, 5] = 1 / (ratio * G)
    D = np.linalg.inv(S)
    if np.linalg.eigvalsh(D).min() <= 0:
        raise ValueError("Non-physical elastic constants")
    return D


def strain_matrix(grad):
    B = np.zeros((6, 3 * len(grad)))
    for i, (x, y, z) in enumerate(grad):
        B[:, 3 * i : 3 * i + 3] = [
            [x, 0, 0], [0, y, 0], [0, 0, z], [0, z, y], [z, 0, x], [y, x, 0],
        ]  # fmt: skip
    return B


def shape_grad(p, h):
    s = 2 * CORNERS - 1
    f = 1 + s * p
    g = np.stack(
        [s[:, 0] * f[:, 1] * f[:, 2], s[:, 1] * f[:, 0] * f[:, 2], s[:, 2] * f[:, 0] * f[:, 1]],
        axis=1,
    )  # fmt: skip
    return g / 8 * 2 / h


def element(D, h):
    K = np.zeros((33, 33))
    q = 1 / np.sqrt(3)
    for p in np.array(np.meshgrid([-q, q], [-q, q], [-q, q])).reshape(3, -1).T:
        bubbles = np.diag(-2 * p) * 2 / h
        B = strain_matrix(np.vstack([shape_grad(p, h), bubbles]))
        K += B.T @ D @ B * (h / 2) ** 3
    a, b, c = K[:24, :24], K[:24, 24:], K[24:, 24:]
    return a - b @ np.linalg.solve(c, b.T)


class Model:
    def __init__(self, scale, lo, h, D, support):
        """support(points) -> mask of fully held nodes."""
        self.h, self.D, self.lo = h, D, lo
        keep = scale > 0.04
        lab, n = ndimage.label(keep)
        if n > 1:
            keep = lab == 1 + np.argmax(ndimage.sum(keep, lab, range(1, n + 1)))
        self.cells = np.argwhere(keep)
        self.scale = scale[keep]
        self.centers = lo + (self.cells + 0.5) * h
        dims = np.array(scale.shape) + 1
        corner = self.cells[:, None] + CORNERS
        # y first, so that nodes are numbered plane by plane
        key = (corner[..., 1] * dims[0] + corner[..., 0]) * dims[2] + corner[..., 2]
        ids, inv = np.unique(key, return_inverse=True)
        self.conn = inv.reshape(-1, 8)
        plane = ids // (dims[0] * dims[2])
        rest = ids % (dims[0] * dims[2])
        self.nodes = lo + np.c_[rest // dims[2], plane, rest % dims[2]] * h
        self.fixed = support(self.nodes)
        dof = (3 * self.conn[..., None] + np.arange(3)).reshape(-1, 24)
        ke = element(D, h)
        rows, cols = np.repeat(dof, 24, axis=1), np.tile(dof, (1, 24))
        size = 3 * len(ids)
        K = sp.csr_matrix(
            ((self.scale[:, None] * ke.ravel()).ravel(), (rows.ravel(), cols.ravel())),
            shape=(size, size),
        )
        self.free = np.repeat(~self.fixed, 3)
        self.K = K
        self.Kf = K[self.free][:, self.free].tocsr()
        free_plane = np.repeat(plane, 3)[self.free]
        self.cuts = np.r_[
            np.searchsorted(free_plane, np.unique(free_plane)), len(free_plane)
        ]
        self.dof = dof

    def solve(self, F):
        """Block elimination from the last plane back to the wrist. Fingers that are not
        joined further out are separate blocks, so their zero couplings cost nothing."""
        c, K = self.cuts, self.Kf
        rhs = F[self.free].copy()
        rhs0 = rhs.copy()
        order, open_blocks = [], []
        for j in range(len(c) - 2, -1, -1):
            here = np.arange(c[j], c[j + 1])
            m, n = len(open_blocks), len(here)
            links = [K[b["ids"]][:, here] for b in open_blocks]
            touch = (
                sp.csr_matrix((m, n))
                if not m
                else sp.csr_matrix(
                    np.vstack([np.diff(L.tocsc().indptr) > 0 for L in links]).astype(
                        float
                    )
                )
            )
            own = K[here][:, here]
            graph = sp.bmat([[own != 0, touch.T], [touch, sp.csr_matrix((m, m))]])
            _, label = connected_components(graph, directed=False)
            new = []
            for g in np.unique(label[:n]):
                pick = np.flatnonzero(label[:n] == g)
                S = own[pick][:, pick].toarray()
                r = rhs[here[pick]]
                for i in np.flatnonzero(label[n:] == g):
                    child = open_blocks[i]
                    L = links[i][:, pick].tocsc()
                    cols = np.flatnonzero(np.diff(L.indptr))
                    X = sl.solve_triangular(
                        child["low"],
                        L[:, cols].toarray(),
                        lower=True,
                        check_finite=False,
                    )
                    # Cholesky reads the lower half only
                    S[np.ix_(cols, cols)] -= sl.blas.dsyrk(1.0, X, trans=1, lower=1)
                    r[cols] -= X.T @ child["y"]
                    child["up"] = here[pick], L
                low = sl.cholesky(S, lower=True, overwrite_a=True, check_finite=False)
                y = sl.solve_triangular(low, r, lower=True)
                new.append({"ids": here[pick], "low": low, "y": y, "up": None})
            order += new
            open_blocks = new
        u = np.zeros_like(rhs)
        for b in reversed(order):
            y = b["y"]
            if b["up"]:
                ids, L = b["up"]
                y = y - sl.solve_triangular(b["low"], L @ u[ids], lower=True)
            u[b["ids"]] = sl.solve_triangular(b["low"], y, lower=True, trans="T")
        self.residual = float(np.linalg.norm(K @ u - rhs0) / np.linalg.norm(rhs0))
        full = np.zeros((len(self.free), F.shape[-1]))
        full[self.free] = u
        return full

    def stress(self, u):
        """Stress in the printed walls at each cube center. (cells, 6, cases)"""
        B = strain_matrix(shape_grad(np.zeros(3), self.h))
        return np.einsum("ij,ejk->eik", self.D @ B, u[self.dof], optimize=True)


def spread_load(points, ref):
    """Nodal forces that carry a unit wrench about `ref` without stiffening the part.
    The transpose gives the matching average motion of the same nodes."""
    r = points - ref
    G = np.zeros((len(points), 3, 6))
    G[:, :, :3] = np.eye(3)
    for i, e in enumerate(np.eye(3)):
        G[:, :, 3 + i] = np.cross(e, r)
    G = G.reshape(-1, 6)
    return G @ np.linalg.inv(G.T @ G)
