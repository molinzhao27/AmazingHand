"""Does the bare tube buckle, and what line travel does it cost? Quasi-static 3D model, mm and N.

    python rod.py            # about 15 s, writes rod.json

The tube is an elastic chain that starts on the centreline in layout/paths.py. The line is a second chain that carries a
fixed tension T and may touch the bore anywhere but not leave it. Nothing is loaded by an outside column force: the
thrust in the tube appears only because the line pulls against it. Tube ends push on fixed stops, can slide in their
straight seats, and each comb hole lets the tube move by its real clearance. Without friction, so T is the same all
along. That overstates the thrust, because friction lowers T towards the hand.
"""

import importlib
import json
import re
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy import sparse as sp
from scipy.sparse.linalg import splu

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[1])]  # cad/personal, as for the other hardware modules
P = importlib.import_module("hardware.layout.paths")

OD, ID, LINE = P.od, 1.0, 0.5  # LINE as in bench/bench.py
AREA, INERTIA = np.pi * (OD**2 - ID**2) / 4, np.pi * (OD**4 - ID**4) / 64
PLAY = (ID - LINE) / 2  # how far the line can sit off the tube axis
SEATS = (P.release["sheath_seat"]["depth"], P.y_wrist + P.wrist["ports"]["sheath_stop_y"] - P.y2)
STEP = 2.5
HARD = 3000.0  # N/mm per node, contact


def centreline(name, step=STEP):
    """Evenly spaced points from stop face to stop face, and which of them sit inside a seat."""
    y = np.linspace(P.y1, P.y2, 8001)
    q = P.paths(y, P.lift)[P.keys.index(name)]
    q = np.vstack([q[0] - [0, SEATS[0], 0], q, q[-1] + [0, SEATS[1], 0]])
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    t = np.linspace(0, s[-1], round(s[-1] / step) + 1)
    x = np.column_stack([np.interp(t, s, q[:, k]) for k in range(3)])
    return x, (t <= SEATS[0]) | (t >= s[-1] - SEATS[1])


def frames(x):
    """Two unit normals at every node."""
    t = np.gradient(x, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    a = np.cross(t, [0.0, 0.0, 1.0])
    a /= np.linalg.norm(a, axis=1)[:, None]
    return np.stack([a, np.cross(t, a)], axis=2)


def comb_stations(x):
    """Node nearest each comb with that comb's radial clearance."""
    return [(int(abs(x[:, 1] - y).argmin()), (P.guide_d - OD) / 2) for _, y, *_ in P.slides]


def clips(x, seat, pitch, gap):
    free = np.flatnonzero(~seat)
    ds = np.linalg.norm(x[1] - x[0])
    n = int(np.ceil((len(free) - 1) * ds / pitch))
    return [(int(i), gap) for i in np.linspace(free[0], free[-1], n + 1).round()[1:-1]]


class Tube:
    def __init__(self, x, seat, supports, E, set_curve=False, with_line=True, noise=0.02, far_end_slides=False):
        self.x0, self.n, self.E, self.with_line = x, len(x), E, with_line
        n, self.l = self.n, np.linalg.norm(np.diff(x, axis=0), axis=1)
        h = self.l.mean()
        eye = sp.identity(3, format="csr")
        chain = sp.kron(sp.diags([-np.ones(n), np.ones(n - 1)], [0, 1], shape=(n - 1, n)), eye, format="csr")
        bend = sp.kron(sp.diags([np.ones(n - 2), -2 * np.ones(n - 2), np.ones(n - 2)], [0, 1, 2], shape=(n - 2, n)), eye, format="csr")
        self.chain, self.bend, self.kb = chain, bend, E * INERTIA / h**3
        self.kappa0 = (bend @ x.ravel()) if set_curve else np.zeros(3 * (n - 2))  # natural shape: as routed, or straight
        self.N = frames(x)
        self.supports = supports
        fixed = np.zeros((n, 3), bool)
        fixed[seat] = [True, False, True]  # slides along the seat only
        fixed[[0, -1]] = True
        fixed[-1, 1] = not far_end_slides  # only for checks: the full line tension then pushes on the tube
        q_fixed = np.zeros((n, 2), bool)
        q_fixed[[0, -1]] = True  # line leaves on the axis at both stops
        if not with_line:
            q_fixed[:] = True
        self.free = np.flatnonzero(~np.r_[fixed.ravel(), q_fixed.ravel()])
        self.z = np.r_[x.ravel(), np.zeros(2 * n)]
        rng = np.random.default_rng(1)
        s = np.linspace(0, 1, n)
        for k in range(3, 26):  # small imperfection at every wavelength down to about 30 mm
            for c in (0, 2):
                self.z[c : 3 * n : 3] += np.where(seat, 0, noise * rng.normal() * np.sin(np.pi * k * s) / np.sqrt(23))

    def spread(self):
        """Matrix from unknowns to line points."""
        n, i, j, v = self.n, [], [], []
        for a in range(3):
            for b in range(2):
                i.append(3 * np.arange(n) + a), j.append(3 * n + 2 * np.arange(n) + b), v.append(self.N[:, a, b])
        q = sp.csr_matrix((np.concatenate(v), (np.concatenate(i), np.concatenate(j) - 3 * n)), shape=(3 * n, 2 * n))
        return sp.hstack([sp.identity(3 * n), q], format="csr")

    def terms(self, T):
        """Every energy term is f(|A z - b|). Yields A, b, size of b's vectors, f, f', f''."""
        n = self.n
        pad = sp.csr_matrix((3 * (n - 1), 2 * n))
        k = self.E * AREA / self.l
        yield sp.hstack([self.chain, pad], format="csr"), 0.0, 3, lambda r: (k * (r - self.l) ** 2 / 2, k * (r - self.l), k)
        kb = self.kb
        yield (sp.hstack([self.bend, sp.csr_matrix((3 * (n - 2), 2 * n))], format="csr"), self.kappa0, 3,
               lambda r: (kb * r**2 / 2, kb * r, kb + 0 * r))
        yield self.chain @ self.spread(), 0.0, 3, lambda r: (T * r, T + 0 * r, 0 * r)

        def wall(gap):
            def f(r):
                d = np.maximum(r - gap, 0)
                return HARD * d**2 / 2, HARD * d, HARD * (d > 0)
            return f
        yield sp.hstack([sp.csr_matrix((2 * n, 3 * n)), sp.identity(2 * n)], format="csr"), 0.0, 2, wall(PLAY)
        for i, gap in self.supports:
            A = sp.lil_matrix((2, 5 * n))
            A[:, 3 * i : 3 * i + 3] = self.N0[i].T
            yield A.tocsr(), self.N0[i].T @ self.x0[i], 2, wall(gap)

    def energy(self, z, T, full=False):
        e, g, H = 0.0, np.zeros(len(z)), sp.csr_matrix((len(z), len(z)))
        for A, b, m, f in self.terms(T):
            v = (A @ z - b).reshape(-1, m)
            r = np.linalg.norm(v, axis=1) + 1e-12
            w, d1, d2 = f(r)
            e += np.sum(w)
            if not full:
                continue
            u = v / r[:, None]
            g += A.T @ (d1[:, None] * u).ravel()
            s = d1 / r
            block = (d2 - s)[:, None, None] * u[:, :, None] * u[:, None, :] + s[:, None, None] * np.eye(m)
            K = sp.bsr_matrix((block, np.arange(len(block)), np.arange(len(block) + 1)), shape=(v.size, v.size)).tocsr()
            H = H + A.T @ K @ A
        return (e, g, H) if full else e

    def settle(self, T, tol=1e-6, tries=400):
        """Newton steps with a growing shift, so it always goes downhill. Only a stable balance counts as solved."""
        self.N0 = getattr(self, "N0", self.N)
        shift, f, rng = 1e-3, self.free, np.random.default_rng(2)

        def factor(Hf, shift):
            lu = splu(Hf + shift * sp.identity(len(f), format="csc"), permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0.0,
                      options=dict(SymmetricMode=True))
            return lu, bool((lu.U.diagonal() > 0).all())

        for _ in range(tries):
            e, g, H = self.energy(self.z, T, True)
            Hf = H[f][:, f].tocsc()
            if np.abs(g[f]).max() < tol * max(T, 1):
                if factor(Hf, 1e-9)[1]:
                    return True
                self.z[f] += 0.01 * rng.normal(size=len(f))  # balanced but unstable, like a pencil on its tip: push it off
                shift = 1e-3
                continue
            while True:
                lu, positive = factor(Hf, shift)
                step = -lu.solve(g[f])
                new = self.z.copy()
                new[f] += np.clip(step, -0.5, 0.5)
                if positive and self.energy(new, T) < e + 1e-13 * abs(e):
                    self.z, shift = new, max(shift / 6, 1e-9)
                    break
                shift = max(shift * 5, 1e-8)
                if shift > 1e9:
                    return False
        return False

    def reframe(self):
        """Turn the normals with the tube while each line point stays where it is."""
        n = self.n
        x, q = self.z[: 3 * n].reshape(n, 3), self.z[3 * n :].reshape(n, 2)
        off = np.einsum("nab,nb->na", self.N, q)
        self.N = frames(x)
        self.z[3 * n :] = np.einsum("nab,na->nb", self.N, off).ravel()

    def solve(self, T):
        ok = True
        for _ in range(3):
            ok = self.settle(T)
            self.reframe()
        return ok and self.settle(T)

    def shape(self):
        x = self.z[: 3 * self.n].reshape(-1, 3)
        p = (self.spread() @ self.z).reshape(-1, 3)
        return x, p


def turn(x):
    d = np.diff(x, axis=0)
    d /= np.linalg.norm(d, axis=1)[:, None]
    return float(np.degrees(np.arccos(np.clip((d[1:] * d[:-1]).sum(1), -1, 1)).sum()))


def length(x):
    return float(np.linalg.norm(np.diff(x, axis=0), axis=1).sum())


def run(name, supports, E=600.0, loads=(0.2, 1, 2, 4, 6, 8, 10, 12), set_curve=False, noise=0.02):
    x, seat = centreline(name)
    if supports == "combs":
        held = comb_stations(x)
    elif supports == "none":
        held = []
    else:
        held = clips(x, seat, *supports)
    t, rows, base = Tube(x, seat, held, E, set_curve, noise=noise), [], None
    for T in loads:
        ok = t.solve(T)
        tube, line = t.shape()
        base = length(line) if base is None else base
        off = tube - x
        along = np.gradient(x, axis=0)
        along /= np.linalg.norm(along, axis=1)[:, None]
        side = np.linalg.norm(off - (off * along).sum(1)[:, None] * along, axis=1)
        rows.append(dict(T_N=T, solved=ok, lost_mm=round(base - length(line), 3), squash_only_mm=round((T - loads[0]) * length(x) / E / AREA, 3),
                         sideways_mm=round(float(side.max()), 2), tube_turn_deg=round(turn(tube), 1),
                         line_turn_deg=round(turn(line), 1)))
    return rows


CASES = {
    **{n: dict(name=n, supports="combs") for n in ("index_flex", "middle_flex", "thumb_side")},
    "index, no combs": dict(name="index_flex", supports="none"),
    "index, PTFE 400 MPa": dict(name="index_flex", supports="combs", E=400.0),
    "index, tube already set to the curve": dict(name="index_flex", supports="combs", set_curve=True),
    "index, clips every 40 mm, 0.2 play": dict(name="index_flex", supports=(40.0, 0.2)),
    "index, clips every 20 mm, 0.1 play": dict(name="index_flex", supports=(20.0, 0.1)),
}


def case(key):
    return key, run(**CASES[key])


def main():
    with ProcessPoolExecutor(max_workers=4) as pool:
        out = dict(pool.map(case, CASES))
    assert all(r["solved"] for rows in out.values() for r in rows)
    text = json.dumps({"status": "calculated, nothing measured", "PTFE_MPa": 600, "cases": out}, indent=1)
    (HERE / "rod.json").write_text(re.sub(r"\{\s+(\"T_N[^}]*?)\s+\}", lambda m: "{" + " ".join(m[1].split()) + "}", text) + "\n")
    for k, rows in out.items():
        print(k)
        for r in rows:
            print("  ", *(f"{a}={b}" for a, b in r.items()))


if __name__ == "__main__":
    main()
