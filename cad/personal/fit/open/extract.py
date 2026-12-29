#!/usr/bin/env python3
"""Stage 1 (needs the private photos): photos -> observations.json, numbers only.

The table grain registers all six views; the plane is z = 0 with z up. Skin texture
seen in the three dorsal views (hand held still) is triangulated into heights.

  python extract.py --photos DIR      # DIR holds one file per PHOTO_KEYS prefix
"""
import argparse, itertools, json, pathlib
import cv2
import numpy as np
from scipy.optimize import least_squares

HERE = pathlib.Path(__file__).parent
PHOTO_KEYS = {"6876": "47683d34", "6877": "27a4858a", "6878": "d3d13ef8",
              "6879": "78e19a1a", "6880": "28756550", "6881": "fbc7cdfd"}
KS = list(PHOTO_KEYS)
C = np.array([460.5, 1000.0])
FOCALS = (1400.0, 1500.0, 1650.0)     # px; bracket, see README


def matches(fa, fb, thr):
    m = [x for x, y in cv2.BFMatcher().knnMatch(fa[1], fb[1], k=2) if x.distance < .75 * y.distance]
    pa = np.float64([fa[0][x.queryIdx].pt for x in m]); pb = np.float64([fb[0][x.trainIdx].pt for x in m])
    H, q = cv2.findHomography(pa, pb, cv2.USAC_MAGSAC, thr, maxIters=20000, confidence=.9999)
    q = q.ravel() > 0
    return [x for x, o in zip(m, q) if o], pa[q], pb[q], H


def table_tracks(img):
    sift = cv2.SIFT_create(8000, contrastThreshold=.01); cl = cv2.createCLAHE(3, (8, 8)); F = {}
    for k in KS:
        y = cv2.cvtColor(img[k], cv2.COLOR_BGR2YCrCb)[..., 0]
        m = ((y < 120) & (y > 25)).astype(np.uint8)
        m = cv2.erode(cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5))), np.ones((15, 15))); m[1480:] = 0
        F[k] = sift.detectAndCompute(cl.apply(cv2.cvtColor(img[k], cv2.COLOR_BGR2GRAY)), m * 255)
    par = {}
    def find(x):
        while par.setdefault(x, x) != x: x = par[x]
        return x
    H = {}
    for a, b in itertools.combinations(KS, 2):
        g, _, _, H[a, b] = matches(F[a], F[b], 3)
        for x in g: par[find((a, x.queryIdx))] = find((b, x.trainIdx))
    T = {}
    for x in list(par): T.setdefault(find(x), []).append(x)
    tr = [{k: F[k][0][i].pt for k, i in t} for t in T.values() if len({k for k, _ in t}) == len(t)]
    return sorted([t for t in tr if len(t) >= 3], key=lambda t: -len(t))[:260], H


def rot(r, X):
    th = np.linalg.norm(r, axis=1, keepdims=True) + 1e-12; k = r / th
    return X * np.cos(th) + np.cross(k, X) * np.sin(th) + k * (k * X).sum(1, keepdims=True) * (1 - np.cos(th))


def bundle(tr, H, f):
    """Planar bundle adjustment at fixed focal length; tick scale is applied in measure.py."""
    def toref(k, p):
        p = np.float64(p).reshape(1, 1, 2)
        if k == "6877": return p[0, 0]
        h = H[k, "6877"] if (k, "6877") in H else np.linalg.inv(H["6877", k])
        return cv2.perspectiveTransform(p, h)[0, 0]
    X0 = (np.array([np.mean([toref(k, p) for k, p in t.items()], 0) for t in tr]) - C) * [1, -1] * 193 / 698
    ci = np.array([KS.index(k) for t in tr for k in t]); pi = np.array([i for i, t in enumerate(tr) for _ in t])
    uv = np.array([p for t in tr for p in t.values()]); K = np.array([[f, 0, C[0]], [0, f, C[1]], [0, 0, 1.]]); x0 = []
    for j in range(6):
        m = ci == j
        _, r, t = cv2.solvePnP(np.c_[X0[pi[m]], np.zeros(m.sum())], uv[m], K, None)
        x0 += [*r.ravel(), *(t.ravel() / 100)]
    full = np.r_[x0, X0.ravel() / 100]; free = np.ones(len(full), bool)
    for i in (np.argmin(X0.sum(1)), np.argmax(X0.sum(1))): free[[36 + 2 * i, 37 + 2 * i]] = False   # gauge
    def ex(x): v = full.copy(); v[free] = x; return v
    def pr(v):
        cam = v[:36].reshape(6, 6); X = v[36:].reshape(-1, 2)
        P = rot(cam[ci, :3], np.c_[X[pi], np.zeros(len(pi))]) + cam[ci, 3:]
        return P[:, :2] / P[:, 2:] * f + C - uv
    rows = np.arange(len(ci))
    def jac(x):
        v = ex(x); h = 1e-6; J = np.zeros((2 * len(ci), len(v)))
        for sl, col in [(slice(c, 36, 6), 6 * ci + c) for c in range(6)] + [(slice(36 + c, None, 2), 36 + 2 * pi + c) for c in range(2)]:
            a, b = v.copy(), v.copy(); a[sl] += h; b[sl] -= h; g = (pr(a) - pr(b)) / (2 * h)
            J[2 * rows, col] = g[:, 0]; J[2 * rows + 1, col] = g[:, 1]
        return J[:, free]
    r = least_squares(lambda x: pr(ex(x)).ravel(), full[free], jac, loss="soft_l1", max_nfev=60)
    v = ex(r.x); cam = v[:36].reshape(6, 6).copy(); cam[:, 3:] *= 100
    return cam, float(r.cost), float(np.median(np.linalg.norm(pr(v), axis=1)))


def rays(f, c, p):
    p = np.atleast_2d(np.float64(p)); R = cv2.Rodrigues(c[:3])[0]
    d = np.c_[(p - C) / f, np.ones(len(p))] @ R
    return -R.T @ c[3:], d / np.linalg.norm(d, axis=1, keepdims=True)


def heights(pairs, f, cam):
    """Triangulate; return x, y, z, sigma_z (0.8 px matching noise) and epipolar gap."""
    out = []
    for a, b, pa, pb in pairs:
        ca, cb = cam[KS.index(a)], cam[KS.index(b)]; oa, da = rays(f, ca, pa); ob, db = rays(f, cb, pb)
        n = np.cross(da, db); s = np.linalg.norm(n, axis=1); gap = ((ob - oa) * n).sum(1) / s
        for i in range(len(da)):
            t = np.linalg.lstsq(np.c_[da[i], -db[i]], ob - oa, rcond=None)[0]
            P = (oa + da[i] * t[0] + ob + db[i] * t[1]) / 2
            out.append([*P, .8 / f * 1.4 * t[0] / max(s[i], 1e-4), gap[i]])
    return np.array(out)


def chord(img, p, q):
    """Finger edges at p, square to axis p->q: half-contrast luma crossing each side."""
    y = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2YCrCb)[..., 0], (3, 3), 0).astype(np.float32)
    p, q = np.float64(p), np.float64(q); u = (q - p) / np.linalg.norm(q - p); n = np.array([-u[1], u[0]]); ends = []
    s = np.arange(0, 75, .25)
    for sg in (1, -1):
        v = np.mean([cv2.remap(y, *(np.float32((p + u * o)[i] + sg * n[i] * s)[None] for i in (0, 1)), cv2.INTER_LINEAR)[0] for o in range(-3, 4)], 0)
        j = next((j for j in range(40, len(s) - 24) if v[j - 12] - v[j + 12] > 45 and v[j + 12] < 105), None)
        if j is None: return None
        w = slice(j - 12, j + 24); j = w.start + int(np.argmax(-np.gradient(v[w])))
        ends.append((p + sg * n * s[j]).round(1).tolist())
    return ends


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--photos", required=True, type=pathlib.Path)
    a = ap.parse_args(); cv2.setRNGSeed(1); img = {}
    for k, pre in PHOTO_KEYS.items():
        hit = [p for p in a.photos.iterdir() if pre in p.name]
        if len(hit) != 1: raise SystemExit(f"{k}: expected one photo with '{pre}' in its name, found {len(hit)}")
        img[k] = cv2.imread(str(hit[0]))
    L = json.loads((HERE / "landmarks.json").read_text()); tr, H = table_tracks(img)

    sift = cv2.SIFT_create(8000, contrastThreshold=.004, edgeThreshold=20); cl = cv2.createCLAHE(4, (16, 16)); F = {}
    for k in ("6876", "6877", "6878"):
        y = cv2.cvtColor(img[k], cv2.COLOR_BGR2YCrCb); m = ((y[..., 1] > 145) & (y[..., 0] > 110)).astype(np.uint8)
        m = cv2.erode(cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9))), np.ones((9, 9))); m[1560:] = 0; m[:500] = 0
        F[k] = sift.detectAndCompute(cl.apply(img[k][..., 1]), m * 255)
    skin = [(p, q, *matches(F[p], F[q], 6)[1:3]) for p, q in itertools.combinations(F, 2)]
    tab = [(p, q, *(np.array([t[k] for t in tr if p in t and q in t]) for k in (p, q))) for p, q in itertools.combinations(F, 2)]

    out = {"table_tracks": len(tr), "principal_point_px": C.tolist(), "views": KS, "solutions": {}, "chords": {}}
    for f in FOCALS:
        cam, cost, med = bundle(tr, H, f); hs = heights(skin, f, cam); ht = heights(tab, f, cam)
        hs = hs[(hs[:, 3] < 12) & (np.abs(hs[:, 4]) < 2) & (hs[:, 2] > 0) & (hs[:, 2] < 90)]
        bins = {}
        for r in hs: bins.setdefault((int(r[0] // 8), int(r[1] // 8)), []).append(r)
        grid = []
        for rs in bins.values():
            r = np.array(rs)
            if len(r) >= 2:
                grid.append([*r[:, :2].mean(0).round(1), round(float(np.median(r[:, 2])), 1),
                             round(float(max(np.median(r[:, 3]) / np.sqrt(len(r)), 1.5)), 1), len(r)])
        out["solutions"][str(int(f))] = {
            "cost": round(cost, 2), "median_reprojection_px": round(med, 2), "cameras_rvec_t_mm": cam.round(6).tolist(),
            "height_grid_x_y_z_sigma_n": grid, "skin_features": len(hs), "skin_ray_gap_median_abs_mm": round(float(np.median(np.abs(hs[:, 4]))), 2),
            "table_control_height_median_mm": round(float(np.median(ht[ht[:, 3] < 12][:, 2])), 2)}
    for k, D in {**L["dorsal"], "6880": L["palm_6880"]}.items():
        for d in ("index", "middle", "ring", "pinky"):
            P = {j: np.float64(p) for j, p in D[d].items()}; prox = P.get("mcp", P.get("base_crease"))
            q = {"dip": (P["dip"], P["pip"]), "pip": (P["pip"], 2 * P["pip"] - P["dip"]),
                 "proximal": (P["pip"] + (.40 if "mcp" in P else .6) * (prox - P["pip"]), prox)}
            if "tip" in P: q["pad"] = (P["tip"] + .45 * (P["dip"] - P["tip"]), P["dip"])
            for j, (p, t) in q.items():
                c = chord(img[k], p, t)
                if c: out["chords"].setdefault(k, {}).setdefault(d, {})[j] = c
    (HERE / "observations.json").write_text(json.dumps(out, indent=1) + "\n")
    for f, s in out["solutions"].items(): print(f, {k: v for k, v in s.items() if not isinstance(v, list)}, len(s["height_grid_x_y_z_sigma_n"]))
    for k, D in out["chords"].items():
        for d, c in D.items(): print(k, d, {j: round(float(np.hypot(*np.subtract(*e))), 1) for j, e in c.items()})


if __name__ == "__main__":
    main()
