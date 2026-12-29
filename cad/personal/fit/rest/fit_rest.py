"""Resting curl of the user's right hand from hand-picked photo landmarks (observations.json, registration.json).

1. Camera: focal length, table plane and each photo's view of it, from the table matches and the on-screen ruler.
2. Hand size: joint positions and phalanx lengths in mm from the open-hand photos (hand flat on the table).
3. Pose: one articulated hand fitted to both resting photos by reprojection, from many starting rolls.
4. Uncertainty: every landmark, prior centre and the focal length is redrawn within its sigma and the fit repeated.

Frame: origin wrist crease centre, +x toward the little finger, +y distal (along the dorsal line of the metacarpals),
+z dorsal. Flexion is + toward the palm. All angles deg, lengths mm.

  python fit_rest.py [--samples 160] [--out findings.json] [--figure evidence.png]
"""
import argparse
import json
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

HERE = Path(__file__).parent
OBS = json.loads((HERE / "observations.json").read_text())
REG = json.loads((HERE / "registration.json").read_text())
C = np.array([460.5, 1000.0])          # principal point: centre of the (centre-cropped) frame
F_PRIOR = (1510.0, 130.0)              # iPhone main camera video, scaled to this frame
D0 = 400.0                             # mm, scale of the distance unknowns
FINGERS = ["index", "middle", "ring", "little"]
VIEWS = ["relaxed", "less_curled"]
rad, deg = np.radians, np.degrees


# ---------------------------------------------------------------- 1. camera
REG_V = list(REG["views"])
REG_P = [np.array(REG["views"][v]["ref_px"]) for v in REG_V]
REG_Q = [np.array(REG["views"][v]["px"]) for v in REG_V]
_r = OBS["ruler_open_dorsal"]
RULER_Y = np.array(_r["row_px"], float)
_a, _b = np.array(_r["end_px"], float)
RULER_P = np.c_[_a[0] + (RULER_Y - _a[1]) * (_b[0] - _a[0]) / (_b[1] - _a[1]), RULER_Y]
RULER_MM = np.array(_r["inch"]) * 25.4


def rays(p, f):
    p = np.atleast_2d(p)
    return np.c_[(p - C) / f, np.ones(len(p))]


def proj(X, f):
    return X[..., :2] / X[..., 2:] * f + C


def plane_ref(x):
    n = Rot.from_rotvec([x[1], x[2], 0]).apply([0, 0, 1.0])
    return n, x[3] * D0


def on_plane(p, f, n, d):
    r = rays(p, f)
    return r * (d / (r @ n))[:, None]


def cam_res(x, f_target, f_sigma):
    f = x[0] * 1000
    n, d = plane_ref(x)
    X = on_plane(RULER_P, f, n, d)
    out = [(np.linalg.norm(X - X[0], axis=1) - RULER_MM) / 0.25, [(f - f_target) / f_sigma]]
    for i in range(len(REG_V)):
        y = x[4 + 6 * i:10 + 6 * i]
        Y = Rot.from_rotvec(y[:3]).apply(on_plane(REG_P[i], f, n, d)) + y[3:] * D0
        out.append(((proj(Y, f) - REG_Q[i]) / 1.3).ravel())
    return np.concatenate(out)


def calibrate(f_target=F_PRIOR[0], f_sigma=F_PRIOR[1]):
    x = np.zeros(4 + 6 * len(REG_V))
    x[0], x[3] = f_target / 1000, f_target * 0.28 / D0
    s = least_squares(cam_res, x, args=(f_target, f_sigma), loss="soft_l1")
    x = s.x
    f = x[0] * 1000
    n, d = plane_ref(x)
    planes = {REG["ref"]: (n, d)}                    # n.X = d on the table; n points away from the camera
    for i, v in enumerate(REG_V):
        y = x[4 + 6 * i:10 + 6 * i]
        m = Rot.from_rotvec(y[:3]).apply(n)
        planes[v] = (m, d + m @ y[3:] * D0)
    r = cam_res(x, f_target, f_sigma)
    J = s.jac
    info = dict(focal_px=f, focal_sd_px=1000 * np.sqrt(np.linalg.inv(J.T @ J)[0, 0]),
                ruler_rms_mm=float(np.sqrt(np.mean((r[:len(RULER_MM)] * 0.25) ** 2))),
                table_rms_px=float(np.sqrt(np.mean(r[len(RULER_MM) + 1:] ** 2)) * 1.3 * np.sqrt(2)))
    return f, planes, info


# ---------------------------------------------------------------- 2. hand size from the open photos
H_OPEN = dict(MCP=17.0, PIP=10.0, DIP=8.0, TIP=7.0, wrist=20.0)   # height of the joint centres over the table


def open_shape(f, planes, rng=None):
    """Per-photo phalanx lengths and MCP positions; mean over the photos."""
    L, M = {}, {}
    for v, o in OBS["open"].items():
        n, d = planes[v]
        jit = (lambda s: rng.normal(0, s, 2)) if rng else (lambda s: 0)
        P = {(k, j): on_plane(np.array(p, float) + jit(5 if j != "MCP" else 9), f, n, d - H_OPEN[j])[0]
             for k in FINGERS for j, p in o[k].items()}
        w = on_plane(np.array(o["wrist"], float) + jit(9), f, n, d - H_OPEN["wrist"])[0]
        for k in FINGERS:
            for i, (a, b) in enumerate((("MCP", "PIP"), ("PIP", "DIP"), ("DIP", "TIP"))):
                if (k, a) in P and (k, b) in P:
                    L.setdefault((k, i), []).append(np.linalg.norm(P[k, a] - P[k, b]))
        if v == "open_palm":
            continue
        ey = P["middle", "MCP"] - w
        ey -= n * (n @ ey)
        ey /= np.linalg.norm(ey)
        ex = np.cross(ey, -n)                        # dorsal is toward the camera here
        for k in FINGERS:
            q = P[k, "MCP"] - w
            M.setdefault(k, []).append([q @ ex, q @ ey])
    Lm = np.array([[np.mean(L[k, i]) for i in range(3)] for k in FINGERS])
    Ls = np.array([[np.std(L[k, i]) for i in range(3)] for k in FINGERS])
    return Lm, Ls, np.array([np.mean(M[k], 0) for k in FINGERS]), np.array([np.std(M[k], 0) for k in FINGERS])


# ---------------------------------------------------------------- 3. articulated hand
MCP_Z = np.array([5.0, 7.0, 5.0, 1.0])               # transverse arch, over the wrist centre
R0 = np.array([[0, 0, 1.0], [0, -1, 0], [1, 0, 0]])  # hand -> camera for an exact thumb-side view
THUMB_L = np.array([46.0, 36.0, 30.0])               # CMC-MCP, MCP-IP, IP-tip for this hand length
CMC0 = np.array([-24.0, 18.0, -6.0])
N_SHAPE = 12 + 12 + 3 + 3                            # finger lengths, MCP centres, thumb lengths, CMC centre
N_POSE = 6 + 16 + 7 + 2                              # rigid, 4 x (MCP, abd, PIP, DIP), thumb, wrist
NAMES = [f"{k}.{j}" for k in FINGERS for j in ("MCP", "ABD", "PIP", "DIP")] + \
        ["thumb.radial_abd", "thumb.palmar_abd", "thumb.roll", "thumb.MCP", "thumb.MCP_dev", "thumb.IP", "thumb.IP_dev",
         "wrist.extension", "wrist.ulnar_dev"]
# prior centre, sigma. Weak on what the photos show; they only decide the digits that are hidden.
PRIOR = {}
for k, a in zip(FINGERS, (-3, 0, 2, 5)):
    PRIOR |= {f"{k}.MCP": (25, 25), f"{k}.ABD": (a, 5), f"{k}.PIP": (35, 25), f"{k}.DIP": (15, 20)}
PRIOR |= {"thumb.radial_abd": (30, 20), "thumb.palmar_abd": (30, 20), "thumb.roll": (70, 30), "thumb.MCP": (15, 15),
          "thumb.MCP_dev": (0, 6), "thumb.IP": (15, 20), "thumb.IP_dev": (0, 3), "wrist.extension": (15, 30),
          "wrist.ulnar_dev": (5, 8)}
PR = np.array([PRIOR[n] for n in NAMES], float)
# neighbouring fingers curl alike; DIP follows PIP: (weight terms), target, sigma
LINKS = []
for a, b in zip(FINGERS, FINGERS[1:]):
    LINKS += [({f"{b}.MCP": 1, f"{a}.MCP": -1}, 3, 9), ({f"{b}.PIP": 1, f"{a}.PIP": -1}, 3, 10)]
for k in FINGERS:
    LINKS.append(({f"{k}.DIP": 1, f"{k}.PIP": -0.5}, 0, 10))
LINK_A = np.array([[t.get(n, 0) for n in NAMES] for t, _, _ in LINKS])
LINK_T, LINK_S = np.array([l[1] for l in LINKS], float), np.array([l[2] for l in LINKS], float)


def skeleton(ang, shape):
    """Joint positions in the hand frame, by name."""
    L, M, TL, cmc = shape[:12].reshape(4, 3), shape[12:24].reshape(4, 3), shape[24:27], shape[27:30]
    a = rad(ang)
    J = {"wrist": np.zeros(3)}
    for i, k in enumerate(FINGERS):
        m, ab, p, d = a[4 * i:4 * i + 4]
        u = np.array([np.sin(ab), np.cos(ab), 0])
        X = M[i]
        J[k + ".MCP"] = X
        th = 0.0
        for seg, t, nm in zip(L[i], (m, p, d), ("PIP", "DIP", "TIP")):
            th += t
            X = X + seg * (np.cos(th) * u + np.array([0, 0, -np.sin(th)]))
            J[f"{k}.{nm}"] = X
        J[k + ".back"] = M[i] + 12.0 * np.array([np.sin(m / 2) * u[0], np.sin(m / 2) * u[1], np.cos(m / 2)])
    ra, pa, roll, tm, tmd, ti, tid = a[16:23]
    y = np.array([-np.sin(ra) * np.cos(pa), np.cos(ra) * np.cos(pa), -np.sin(pa)])
    z0 = np.array([0, 0, 1.0]) - y * y[2]            # dorsal of the metacarpal before pronation
    z0 /= np.linalg.norm(z0)
    x0 = np.cross(y, z0)
    z = np.cos(roll) * z0 - np.sin(roll) * x0        # roll turns the nail radially (toward -x)
    x = np.cross(y, z)
    X = cmc
    J["thumb.CMC"] = X
    J["thumb.MCP"] = X = X + TL[0] * y
    J["thumb.mc_x"], J["thumb.mc_z"] = cmc + 10 * x, cmc + 10 * z
    for seg, t, dv, nm in ((TL[1], tm, tmd, "IP"), (TL[2], ti, tid, "TIP")):
        y, z = np.cos(t) * y - np.sin(t) * z, np.sin(t) * y + np.cos(t) * z
        y, x = np.cos(dv) * y + np.sin(dv) * x, np.cos(dv) * x - np.sin(dv) * y
        X = X + seg * y
        J["thumb." + nm] = X
    J["thumb.nail"] = X - 0.45 * TL[2] * y + 9.0 * z
    J["thumb.nail_base"] = X - 0.45 * TL[2] * y
    e, dv = a[23:25]
    J["forearm"] = 120.0 * np.array([-np.sin(dv), -np.cos(e) * np.cos(dv), np.sin(e) * np.cos(dv)])
    J["mc3.prox"] = np.array([0, 15.0, 0]) + J["middle.back"] * [1, 0, 1]
    J["mc3.dist"] = J["middle.back"]
    return J


BEFORE = dict(distal=("TIP", "DIP"), middle=("DIP", "PIP"), proximal=("PIP", "MCP"))


def cross2(a, b):
    return a[0] * b[1] - a[1] * b[0]


def index_side(p, o):
    """Signed px from the index finger's observed centre line; + is its dorsal (right) side."""
    pts = [np.array(o["points"]["index." + j][:2], float) for j in ("TIP", "DIP", "PIP", "MCP")]
    best = None
    for a, b in zip(pts, pts[1:]):
        t = np.clip((p - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
        q = a + t * (b - a)
        dist = np.linalg.norm(p - q)
        if best is None or dist < best[0]:
            best = (dist, -np.sign(cross2(b - a, p - a)) * dist)
    return best[1]


def split(x):
    s = x[:N_SHAPE]
    return s, [x[N_SHAPE + i * N_POSE:N_SHAPE + (i + 1) * N_POSE] for i in range(len(VIEWS))]


def to_px(J, pose, f):
    R = Rot.from_rotvec(pose[:3]).as_matrix() @ R0
    K = list(J)
    X = np.array([J[k] for k in K]) @ R.T + pose[3:6] * 100
    return dict(zip(K, X)), dict(zip(K, proj(X, f)))


def view_res(v, pose, shape, f, planes, noise, pr, wprior=1.0, links=True, detail=None):
    o = OBS["rest"][v]
    ang = pose[6:]
    J = skeleton(ang, shape)
    X, P = to_px(J, pose, f)
    out = []
    for i, (k, (x, y, s)) in enumerate(o["points"].items()):
        e = P[k] - (x, y) - noise["pt"][i] * s
        out += list(e / s)
        if detail is not None:
            detail[k] = np.linalg.norm(P[k] - (x, y))
    for i, (k, (x, y, s)) in enumerate(o["axis"].items()):
        fg, seg = k.split(".")
        a, b = (P[f"{fg}.{j}"] for j in BEFORE[seg])
        t = b - a
        e = cross2(t, np.array([x, y]) - a) / np.linalg.norm(t)
        out.append((e - noise["ax"][i] * s) / s)
        if detail is not None:
            detail[k + " axis"] = abs(e)
    for i, (k, (x, y, s)) in enumerate(o["dorsal_edge_x"].items()):
        e = P[k + ".back"][0] - x
        out.append((e - noise["ed"][i] * s) / s)
        if detail is not None:
            detail[k + " knuckle edge"] = abs(e)
    for i, (key, a, b) in enumerate((("metacarpal_dorsal_line", "mc3.dist", "mc3.prox"),
                                     ("forearm_centreline", "wrist", "forearm"))):
        q = np.subtract(o[key][1], o[key][0])
        t = P[b] - P[a]
        e = deg(np.arctan2(cross2(q, t), q @ t))
        out.append((e - noise["ln"][i] * 3) / 3)
        if detail is not None:
            detail[key + " deg"] = abs(e)
    ax = P["thumb.TIP"] - P["thumb.IP"]
    nx = cross2(ax, P["thumb.nail"] - P["thumb.nail_base"]) / np.linalg.norm(ax) / (9.0 * f / X["thumb.TIP"][2])
    m, s = o["thumb_nail_offset"]
    out.append((nx - m) / s - noise["nl"])
    out.append(10 * max(0, X["thumb.nail"][2] - X["thumb.nail_base"][2]) / 9.0)      # the nail faces the camera
    for fg, js in o["hidden"].items():               # behind the index: its outline would show otherwise
        for j in js:
            e = index_side(P[f"{fg}.{j}"], o)
            out.append((max(0, e - 4) - max(0, -6 - e)) / 4)
    n, d = planes[v]                                 # nothing inside the table
    for k in ("little.MCP", "little.PIP", "little.TIP", "ring.TIP", "ring.PIP", "wrist"):
        out.append(max(0, 9 - (d - n @ X[k])) / 2)
    out += list((ang - pr["ang"]) / PR[:, 1] * wprior)
    out += [max(0, -5 - ang[NAMES.index(f"{k}.{j}")]) / 2 for k in FINGERS for j in ("PIP", "DIP")]
    if links:
        out += list((LINK_A @ ang - pr["link"]) / LINK_S * wprior)
    if detail is not None:
        detail["_height"] = {k: float(d - n @ X[k]) for k in ("index.MCP", "little.MCP", "wrist", "thumb.TIP")}
        detail["_px"] = P
    return out


def quiet():
    z = dict(pt=np.zeros((20, 2)), ax=np.zeros(6), ed=np.zeros(3), ln=np.zeros(2), nl=0.0)
    return {v: z for v in VIEWS}, {v: dict(ang=PR[:, 0], link=LINK_T) for v in VIEWS}


def noisy(rng):
    n = {v: dict(pt=rng.normal(size=(20, 2)), ax=rng.normal(size=6), ed=rng.normal(size=3), ln=rng.normal(size=2),
                 nl=rng.normal()) for v in VIEWS}
    p = {v: dict(ang=rng.normal(PR[:, 0], PR[:, 1]), link=rng.normal(LINK_T, LINK_S)) for v in VIEWS}
    return n, p


def shape_prior(f, planes, rng=None):
    Lm, _, M, _ = open_shape(f, planes, rng)
    c = np.r_[Lm.ravel(), np.c_[M, MCP_Z].ravel(), THUMB_L, CMC0]
    s = np.r_[np.tile([2.5, 1.8, 1.5], 4), np.tile([2.5, 3.0, 2.5], 4), [3, 2.5, 2], [4, 4, 4]]
    return c, s


def fit(f, planes, sp, noise, pr, roll0=10.0, roll_fix=None, start=None, wprior=1.0, links=True):
    c, s = sp

    def res(x):
        sh, poses = split(x)
        out = [(sh - c) / s]
        for v, p in zip(VIEWS, poses):
            out.append(view_res(v, p, sh, f, planes, noise[v], pr[v], wprior, links))
            if roll_fix is not None:
                out.append([(view_roll(p) - roll_fix) / 0.5])
        return np.concatenate(out)
    if start is None:
        poses = []
        for v in VIEWS:
            R = R0 @ Rot.from_euler("y", -roll0, degrees=True).as_matrix() @ R0.T
            w = OBS["rest"][v]["points"]["wrist"]
            z = 0.8 * planes[v][1]
            poses.append(np.r_[Rot.from_matrix(R).as_rotvec(), (w[0] - C[0]) / f * z / 100, (w[1] - C[1]) / f * z / 100,
                               z / 100, np.where(np.abs(PR[:, 0]) > 0, PR[:, 0], 0)])
        start = np.r_[c, np.concatenate(poses)]
    r = least_squares(res, start, method="trf", x_scale="jac", max_nfev=60, ftol=1e-5, xtol=1e-6)
    return r.x, 2 * r.cost


def view_roll(pose):
    """Turn of the hand about its long axis from an exact thumb-side view; + shows more of the back of the hand."""
    R = Rot.from_rotvec(pose[:3]).as_matrix() @ R0
    return deg(np.arctan2(-R[2, 2], R[2, 0]))


def angles(x):
    _, poses = split(x)
    return np.array([np.r_[p[6:], view_roll(p)] for p in poses])


F0, F0_SD = 1608.0, 96.0                             # result of calibrate(); redraws use it


def job(a):
    kind, arg = a
    if kind == "start":
        f, pl, sp = arg[1]
        n, p = quiet()
        return fit(f, pl, sp, n, p, roll0=arg[0])
    if kind == "roll":
        f, pl, sp = arg[1]
        n, p = quiet()
        return fit(f, pl, sp, n, p, roll0=arg[0], roll_fix=arg[0])
    if kind == "weak":
        f, pl, sp = arg[1]
        n, p = quiet()
        return fit(f, pl, sp, n, p, wprior=arg[0], links=arg[2])
    if kind == "synthetic":
        return synthetic(*arg)
    rng = np.random.default_rng(1000 + arg)
    f, pl, _ = calibrate(rng.normal(F0, F0_SD), 5.0)
    sp = shape_prior(f, pl, rng)
    sp = (sp[0] + rng.normal(0, 0.7, len(sp[0])) * sp[1], sp[1])
    n, p = noisy(rng)
    return *fit(f, pl, sp, n, p, roll0=rng.uniform(-10, 40)), f


# ---------------------------------------------------------------- 4. checks and report
def synthetic(seed, x0, cam):
    """Known hand -> landmarks with the assumed noise -> same fit. Returns fitted minus true angles."""
    global OBS
    rng = np.random.default_rng(5000 + seed)
    f, pl, sp = cam
    x = x0.copy()
    x[:N_SHAPE] = sp[0] + rng.normal(size=N_SHAPE) * sp[1]
    keep = OBS
    OBS = json.loads(json.dumps(OBS))
    for i, v in enumerate(VIEWS):
        p = x[N_SHAPE + i * N_POSE:][:N_POSE]        # a view into x
        p[6:22] += rng.normal(size=16) * np.tile([10, 3, 10, 8], 4)
        p[22:] += rng.normal(size=9) * [6, 6, 8, 8, 2, 8, 1, 6, 4]
        p[:3] += rng.normal(0, rad(6), 3)
        J = skeleton(p[6:], x[:N_SHAPE])
        X, P = to_px(J, p, f)
        o = OBS["rest"][v]
        for k, q in o["points"].items():
            q[:2] = list(P[k] + rng.normal(0, q[2], 2))
        for k, q in o["axis"].items():
            fg, seg = k.split(".")
            a, b = (P[f"{fg}.{j}"] for j in BEFORE[seg])
            q[:2] = list(a + 0.4 * (b - a) + rng.normal(0, q[2], 2))
        for k, q in o["dorsal_edge_x"].items():
            q[0] = P[k + ".back"][0] + rng.normal(0, q[2])
        for key, a, b in (("metacarpal_dorsal_line", "mc3.dist", "mc3.prox"), ("forearm_centreline", "wrist", "forearm")):
            t, w = P[b] - P[a], rad(rng.normal(0, 3))
            o[key] = [[0, 0], [t[0] * np.cos(w) - t[1] * np.sin(w), t[0] * np.sin(w) + t[1] * np.cos(w)]]
        ax = P["thumb.TIP"] - P["thumb.IP"]
        o["thumb_nail_offset"][0] = cross2(ax, P["thumb.nail"] - P["thumb.nail_base"]) / np.linalg.norm(ax) \
            / (9.0 * f / X["thumb.TIP"][2]) + rng.normal(0, 0.2)
        o["hidden"] = {}
    n, p = quiet()
    y, _ = fit(f, pl, sp, n, p, roll0=rng.uniform(-10, 40))
    OBS = keep
    return angles(y) - angles(x)


def skin_mark_check(x, f):
    """A skin mark over the thumb metacarpal, not used in the fit: its two sight lines, taken into the thumb metacarpal's
    own frame, should meet. Returns the miss distance and the meeting point (radial/side, distal, dorsal of the bone)."""
    sh, poses = split(x)
    o, r = [], []
    for v, p in zip(VIEWS, poses):
        X, _ = to_px(skeleton(p[6:], sh), p, f)
        c = X["thumb.CMC"]
        A = np.array([X["thumb.mc_x"] - c, X["thumb.MCP"] - c, X["thumb.mc_z"] - c])
        A /= np.linalg.norm(A, axis=1)[:, None]
        o.append(A @ -c)
        d = A @ rays(OBS["skin_mark_px"][v], f)[0]
        r.append(d / np.linalg.norm(d))
    n = np.cross(*r)
    n /= np.linalg.norm(n)
    t = np.linalg.solve(np.c_[r[0], -r[1], n], o[1] - o[0])
    return abs(t[2]), o[0] + t[0] * r[0] + t[2] / 2 * n, deg(np.arccos(r[0] @ r[1]))


def pose_error(v, ang, x, f, planes):
    """rms px over the picked joints and tips (without the thumb base and wrist) when the angles are fixed and only the
    hand's position and direction are refitted."""
    sh, poses = split(x)
    pts = {k: q for k, q in OBS["rest"][v]["points"].items() if k not in ("thumb.CMC", "wrist")}
    J = skeleton(np.asarray(ang, float), sh)

    def e(p):
        P = to_px(J, p, f)[1]
        return np.array([(P[k] - q[:2]) for k, q in pts.items()])
    r = least_squares(lambda p: np.r_[(e(p) / 6).ravel(), (p[5] - poses[VIEWS.index(v)][5]) / 0.3],
                      poses[VIEWS.index(v)][:6])
    return round(float(np.sqrt((e(r.x) ** 2).sum(1).mean())), 1)


def round_(a, n=1):
    return np.round(np.asarray(a, float), n).tolist()


def figure(x, f, S, recs, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    col = dict(index="#c0392b", middle="#2980b9", ring="#27ae60", little="#8e44ad", thumb="#d35400")
    fig = plt.figure(figsize=(14, 8), layout="constrained")
    g = fig.add_gridspec(2, 3, width_ratios=[1, 1, 2])
    ax = [fig.add_subplot(g[:, 0]), fig.add_subplot(g[:, 1]), fig.add_subplot(g[0, 2]), fig.add_subplot(g[1, 2])]
    sh, _ = split(x)
    for i, v in enumerate(VIEWS):
        o = OBS["rest"][v]
        for y in S[:40]:
            s_, p_ = split(y[0])
            _, P = to_px(skeleton(p_[i][6:], s_), p_[i], y[2])
            for k, c in col.items():
                q = np.array([P[f"{k}.{j}"] for j in (("CMC", "MCP", "IP", "TIP") if k == "thumb" else
                                                      ("MCP", "PIP", "DIP", "TIP"))])
                ax[i].plot(*q.T, color=c, lw=0.5, alpha=0.15)
        p = split(x)[1][i]
        _, P = to_px(skeleton(p[6:], sh), p, f)
        for k, c in col.items():
            q = np.array([P[f"{k}.{j}"] for j in (("CMC", "MCP", "IP", "TIP") if k == "thumb" else
                                                  ("MCP", "PIP", "DIP", "TIP"))])
            ax[i].plot(*q.T, "-", color=c, lw=2.5, label=k)
        for k, (a, b, s) in o["points"].items():
            ax[i].errorbar(a, b, s, s, fmt="o", ms=4, color="k", lw=0.8)
        for a, b, s in o["axis"].values():
            ax[i].plot(a, b, "kx", ms=7)
        ax[i].set(title=f"{o['photo']} ({v})\nfit (lines) on picked pixels (black)", xlabel="x (px)", ylabel="y (px)", aspect="equal")
        ax[i].invert_yaxis()
        J = skeleton(recs[i], sh)
        for k, c in col.items():
            q = np.array([J[f"{k}.{j}"] for j in (("CMC", "MCP", "IP", "TIP") if k == "thumb" else
                                                  ("MCP", "PIP", "DIP", "TIP"))])
            q = np.r_[[J["wrist"]], q]
            ax[2 + i].plot(q[:, 1], q[:, 2], "-o", ms=4, color=c, label=k)
        ax[2 + i].set(title=f"{v}: recommended pose from the thumb side", xlabel="y distal (mm)", ylabel="z dorsal (mm)",
                      aspect="equal", xlim=(-5, 200), ylim=(-75, 20))
        ax[2 + i].grid(alpha=0.3)
    ax[2].legend(fontsize=9, loc="upper right")
    fig.savefig(path, dpi=110)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--samples", type=int, default=160)
    ap.add_argument("--synthetic", type=int, default=60)
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--out", default=str(HERE / "findings.json"))
    ap.add_argument("--figure", default=str(HERE / "evidence.png"))
    a = ap.parse_args()
    f, planes, cam = calibrate()
    Lm, Ls, M, Ms = open_shape(f, planes)
    sp = shape_prior(f, planes)
    c = (f, planes, sp)
    starts, rolls = [-20, 0, 20, 40, 60], list(range(-20, 51, 5))
    with Pool(a.jobs) as pool:
        r_start = pool.map(job, [("start", (r, c)) for r in starts])
        x, cost = min(r_start, key=lambda t: t[1])
        r_roll = pool.map(job, [("roll", (r, c)) for r in rolls])
        r_weak = pool.map(job, [("weak", (w, c, l)) for w, l in ((0.33, True), (0.33, False), (2.0, True))])
        S = pool.map(job, [("sample", i) for i in range(a.samples)], chunksize=4)
        E = np.array(pool.map(job, [("synthetic", (i, x, c)) for i in range(a.synthetic)], chunksize=4))
    med_cost = np.median([t[1] for t in S])
    S = [t for t in S if t[1] < 3 * med_cost]
    A = np.array([angles(t[0]) for t in S])
    names = NAMES + ["view_roll"]
    fitted = angles(x)
    lo, mid, hi = np.percentile(A, [5, 50, 95], axis=0)
    n, p = quiet()
    sh, poses = split(x)
    out = dict(frame="origin wrist crease centre, +x toward little finger, +y distal along the metacarpals' dorsal line, "
                     "+z dorsal; right hand; mm and deg; flexion + toward the palm")
    out["angle_definitions"] = {
        "MCP/PIP/DIP/IP": "flexion relative to the previous bone; 0 = straight; finger MCP is relative to +y",
        "ABD": "finger turned toward the little-finger side (+x) at the MCP",
        "thumb.radial_abd": "thumb metacarpal from +y toward -x, in the palm plane",
        "thumb.palmar_abd": "thumb metacarpal out of the palm plane toward -z",
        "thumb.roll": "way the thumb nail faces: 0 = +z (dorsal), 90 = -x (radial)",
        "thumb.*_dev": "sideways bend at that joint, + toward the little finger when the nail faces dorsal",
        "wrist.extension": "hand bent back relative to the forearm", "wrist.ulnar_dev": "hand tilted to the little-finger side"}
    seen = {"relaxed": dict(index="seen", middle="tip and pad edge seen, PIP and DIP hidden",
                            ring="tip, pad edge and middle phalanx edge seen, PIP hidden",
                            little="tip and pad edge seen, PIP and DIP hidden",
                            thumb="seen from its back, so its flexion points along the line of sight", wrist="seen"),
            "less_curled": dict(index="seen", middle="completely hidden", ring="tip and pad edge seen, PIP hidden",
                                little="tip seen, PIP and DIP hidden",
                                thumb="seen from its back, so its flexion points along the line of sight", wrist="seen")}
    out["recommendation_rule"] = ("index, thumb, wrist: median of the samples. Middle, ring, little: the photos fix the "
                                  "total curl (total_curl_deg) but not its split over hidden joints, so the split comes "
                                  "from the fit with doubled anatomical priors.")
    hidden = np.array([k.split(".")[0] in FINGERS[1:] for k in NAMES])
    strong = angles(r_weak[2][0])[:, :-1]
    recs = np.round(np.where(hidden, strong, mid[:, :-1]))
    curl = lambda q: np.stack([q[..., 4 * i] + q[..., 4 * i + 2] + q[..., 4 * i + 3] for i in range(4)], -1)
    out["profiles"] = {}
    for i, v in enumerate(VIEWS):
        rec = recs[i]
        J = skeleton(rec, sh)
        d = {}
        view_res(v, poses[i], sh, f, planes, n[v], p[v], detail=d)
        P = d.pop("_px")
        h = d.pop("_height")
        jn = [k for k in J if not any(s in k for s in ("nail", "back", "mc", "forearm"))]
        out["profiles"][v] = dict(
            photo=OBS["rest"][v]["photo"], recommended_deg={k: int(q) for k, q in zip(NAMES, rec)},
            best_fit_deg=dict(zip(names, round_(fitted[i]))),
            p5_p95_deg={k: round_([l, u], 0) for k, l, u in zip(names, lo[i], hi[i])},
            total_curl_deg={k: dict(recommended=int(t), p5_p95=round_(q, 0)) for k, t, q in
                            zip(FINGERS, curl(rec), np.percentile(curl(A[:, i]), [5, 95], axis=0).T)},
            evidence=seen[v], joints_mm={k: round_(J[k]) for k in jn},
            reprojection_error={k: round(float(q), 1) for k, q in d.items()},
            reprojected_px={k: round_(P[k]) for k in jn}, height_over_table_mm={k: round(q) for k, q in h.items()})
    out["less_curled_minus_relaxed_deg"] = {
        k: dict(median=round(float(np.median(q)), 0), p5_p95=round_(np.percentile(q, [5, 95]), 0))
        for k, q in zip(NAMES, (A[:, 1] - A[:, 0]).T)}
    out["hand_size_mm"] = dict(
        note="skin-landmark lengths from the open-hand photos: MCP-PIP, PIP-DIP, DIP-fingertip; sd over the photos",
        phalanges={k: round_(l) for k, l in zip(FINGERS, Lm)}, sd={k: round_(l) for k, l in zip(FINGERS, Ls)},
        mcp_xy={k: round_(l) for k, l in zip(FINGERS, M)}, assumed=dict(mcp_z=MCP_Z.tolist(), thumb=THUMB_L.tolist(),
                                                                       thumb_cmc=CMC0.tolist()))
    L_in = {}
    for v, o in OBS["overlay_L_px"].items():
        X = on_plane(np.array(o, float), f, *planes[v])
        u, w = X[0] - X[1], X[2] - X[1]
        L_in[v] = round_([np.linalg.norm(u) / 25.4, np.linalg.norm(w) / 25.4], 2)
    bm = skin_mark_check(x, f)
    vis = [i for i, k in enumerate(NAMES) if k in ("index.MCP", "index.PIP", "index.DIP")]
    hid = [i for i, k in enumerate(NAMES) if k.split(".")[0] in FINGERS[1:] and "ABD" not in k]
    th = [i for i, k in enumerate(NAMES) if k in ("thumb.MCP", "thumb.IP")]
    th2 = [i for i, k in enumerate(NAMES) if k in ("thumb.radial_abd", "thumb.palmar_abd")]
    rms = lambda q: round(float(np.sqrt(np.mean(np.square(q)))), 1)
    other = np.array([PRIOR[k][0] for k in NAMES], float)
    flat = np.where([k.split(".")[0] in FINGERS for k in NAMES], 0, recs)
    out["checks"] = dict(
        fixed_angles_rms_px={v: dict(recommended=pose_error(v, recs[i], x, f, planes),
                                     other_profile=pose_error(v, recs[1 - i], x, f, planes),
                                     straight_fingers=pose_error(v, flat[i], x, f, planes),
                                     prior_centre=pose_error(v, other, x, f, planes)) for i, v in enumerate(VIEWS)},
        camera={k: round(float(q), 2) for k, q in cam.items()},
        overlay_L_inch=dict(label=[7, 7.5], solved=L_in),
        starts=[dict(start_roll=r, cost=round(t[1], 2), index=round_(angles(t[0])[0][[0, 2, 3]])) for r, t in zip(starts, r_start)],
        roll_profile=[dict(roll=r, cost_increase=round(t[1] - cost, 1), relaxed_index=round_(angles(t[0])[0][[0, 2, 3]]),
                           relaxed_middle=round_(angles(t[0])[0][[4, 6, 7]]), relaxed_little=round_(angles(t[0])[0][[12, 14, 15]]))
                      for r, t in zip(rolls, r_roll)],
        prior_strength={k: {v: dict(zip(NAMES, round_(angles(t[0])[i][:-1], 0))) for i, v in enumerate(VIEWS)}
                        for k, t in zip(("a third", "a third, fingers not linked", "double"), r_weak)},
        unused_skin_mark=dict(sight_lines_miss_mm=round(float(bm[0]), 1), side_distal_dorsal_mm=round_(bm[1]),
                              angle_between_sight_lines_deg=round(float(bm[2]), 1)),
        synthetic_recovery_rms_deg=dict(trials=len(E), index=rms(E[..., vis]), hidden_fingers=rms(E[..., hid]),
                                        thumb_flexion=rms(E[..., th]), thumb_metacarpal=rms(E[..., th2]),
                                        wrist_extension=rms(E[..., NAMES.index("wrist.extension")]),
                                        per_angle=dict(zip(NAMES, round_(np.sqrt((E ** 2).mean((0, 1))))))),
        samples_kept=[len(S), a.samples])
    import re
    s = json.dumps(out, indent=1)
    s = re.sub(r"\[\s+([^\[\]{}]*?)\s+\]", lambda m: "[" + re.sub(r"\s+", " ", m[1]) + "]", s)
    Path(a.out).write_text(s + "\n")
    if a.figure:
        figure(x, f, S, recs, a.figure)


if __name__ == "__main__":
    main()
