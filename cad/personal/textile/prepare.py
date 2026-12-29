"""Pattern, seams and knit maps for the fitted glove, from the current hand mesh.

Reads ../out/slim_rest.stl (the shape that is rendered) and ../out/slim.npz (the
same triangles in the flat spread pose plus skin weights, used only to lay the
pattern out). Everything is derived from rig.py, so new geometry just reruns.
The largest relief added to the source surface is about half a millimetre.
"""

import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np
import trimesh as tm
from PIL import Image
from scipy.interpolate import PchipInterpolator
from scipy.sparse import coo_matrix, vstack
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from rig import NAMES, Hand, apply  # noqa: E402
from surface import Skin, gauss, smoothstep  # noqa: E402

THUMB = 4
CUFF = 15.0  # mm, height of the ribbed band


# ---------------------------------------------------------------- mesh helpers
def loop_operator(f, n):
    """One Loop subdivision step of a closed mesh as a sparse matrix."""
    e = np.sort(f[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), axis=1)
    opposite = f[:, [2, 0, 1]].ravel()
    unique, inverse = np.unique(e[:, 0].astype("i8") * n + e[:, 1], return_inverse=True)
    m = len(unique)
    a, b = unique // n, unique % n
    k = np.arange(m)
    odd = coo_matrix(
        (np.r_[np.full(2 * m, 0.375), np.full(len(e), 0.125)],
         (np.r_[k, k, inverse], np.r_[a, b, opposite])), shape=(m, n))  # fmt: skip
    degree = np.bincount(np.r_[a, b], minlength=n)
    beta = np.where(degree == 3, 3 / 16, 3 / (8 * np.maximum(degree, 1)))
    even = coo_matrix(
        (np.r_[1 - degree * beta, beta[a], beta[b]],
         (np.r_[np.arange(n), a, b], np.r_[np.arange(n), b, a])), shape=(n, n))  # fmt: skip
    ab, bc, ca = (n + inverse.reshape(-1, 3)).T
    i, j, l = f.T
    faces = np.vstack([np.c_[i, ab, ca], np.c_[ab, j, bc], np.c_[ca, bc, l], np.c_[ab, bc, ca]])
    return vstack([even, odd]).tocsr(), faces


def isolines(points, faces, field, keep=None, level=0.0):
    """Ordered polylines where the vertex field crosses a level."""
    q = field - level
    q = np.where(q == 0, 1e-9, q)
    s = q[faces] > 0
    cross = s.any(1) & ~s.all(1)
    if keep is not None:
        cross &= keep[faces].all(1)
    f = faces[cross]
    if not len(f):
        return []
    e = f[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 3, 2)
    cut = (q[e[..., 0]] > 0) != (q[e[..., 1]] > 0)
    e = np.sort(e[cut].reshape(-1, 2), axis=1)
    unique, idx = np.unique(e, axis=0, return_inverse=True)
    t = q[unique[:, 0]] / (q[unique[:, 0]] - q[unique[:, 1]])
    p = points[unique[:, 0]] * (1 - t[:, None]) + points[unique[:, 1]] * t[:, None]
    link = {}
    for a, b in idx.reshape(-1, 2).tolist():
        link.setdefault(a, []).append(b)
        link.setdefault(b, []).append(a)
    lines, seen = [], set()
    for start in sorted(link, key=lambda i: (len(link[i]), i)):  # open ends first
        if start in seen:
            continue
        chain, here = [start], start
        seen.add(start)
        while True:
            nxt = [j for j in link[here] if j not in seen]
            if not nxt:
                break
            here = nxt[0]
            seen.add(here)
            chain.append(here)
        if len(chain) > 2 and start in link[here]:
            chain.append(start)
        lines.append(p[chain])
    return lines


def resample(p, step, smooth=1.2):
    """Uniform arc length, with mesh-scale jitter removed."""
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    if d[-1] < 3 * step:
        return np.empty((0, 3))
    closed = np.linalg.norm(p[0] - p[-1]) < 1e-6
    fine = np.arange(0, d[-1], 0.1)
    q = np.array([np.interp(fine, d, p[:, k]) for k in range(3)]).T
    n = min(int(3 * smooth / 0.1), (len(q) - 1) // 2)
    if n > 1:
        g = np.exp(-0.5 * (np.arange(-n, n + 1) * 0.1 / smooth) ** 2)
        g /= g.sum()
        if closed:
            pad = np.vstack([q[-n:], q, q[:n]])
        else:  # odd reflection keeps the ends in place
            pad = np.vstack([2 * q[0] - q[n:0:-1], q, 2 * q[-1] - q[-2 : -n - 2 : -1]])
        q = np.array([np.convolve(pad[:, k], g, "valid") for k in range(3)]).T
    return q[:: max(1, round(step / 0.1))]


def stitches(line, tree, verts, normals, length=1.75, gap=0.7, lift=0.05):
    """Lock-stitch run: short lengths of thread whose ends dive into the cloth."""
    p = resample(line, 0.1)
    n, pitch = round(length / 0.1), round((length + gap) / 0.1)
    out = []
    for i in range(0, len(p) - n, pitch):
        q = p[i : i + n + 1 : 2]
        _, k = tree.query(q)
        nn = normals[k]
        # Follow the displaced cloth, not the smooth pattern line.
        q = q + nn * np.einsum("ij,ij->i", verts[k] - q, nn)[:, None]
        t = np.linspace(-1, 1, len(q))
        out.append(q + nn * (lift - 0.30 * t**6)[:, None])
    return out


# ------------------------------------------------------------------- pattern
def pattern(hand, v, w):
    """Digit coordinates and signed panel fields, all evaluated in the flat pose."""
    s = hand.scale
    frames = hand.frames("spread")
    n = len(v)
    reach = np.empty((n, 5))
    local = np.empty((n, 5, 3))
    for i, name in enumerate(NAMES):
        l1, l2, _ = hand.lengths[name]
        b = np.maximum(w[:, 1 + 3 * i : 4 + 3 * i], 0)
        total = b.sum(1)
        reach[:, i] = total
        b = np.where(total[:, None] > 1e-5, b / np.maximum(total, 1e-5)[:, None], [1.0, 0, 0])
        straight = np.zeros((n, 3))
        for j, offset in enumerate((0, l1, l1 + l2)):
            straight += b[:, j, None] * (
                apply(np.linalg.inv(frames[i, j]), v) + [0, offset, 0]
            )
        local[:, i] = straight / s
    x, y, z = v.T / s

    # Palm mid-height, the same construction as surface.palm.
    t, lo, hi, back, pad = (hand.sections / s).T
    lo, hi, d, u = PchipInterpolator(t, np.array([lo, hi, back, pad]).T)(np.clip(y, 0, t[-1])).T
    half = (hi - lo) / 2
    beyond = (x - (hi + lo) / 2) / half
    h = np.clip(beyond, -1, 1)
    mid = (d - u) / 2 - smoothstep(y / 80) * (3.6 * h**2 + 1.3 * h)

    f = reach[:, :4]
    fsum = f.sum(1)
    share = f / np.maximum(fsum, 1e-6)[:, None]
    into = np.clip(fsum / np.maximum(1 - reach[:, THUMB], 1e-6), 0, 1)
    lengths = np.array([hand.lengths[m].sum() for m in NAMES]) / s
    radii = np.array([hand.widths[m].mean() / 2 for m in NAMES]) / s

    height = (1 - into) * (z - mid) + into * (share * local[:, :4, 2]).sum(1)
    along = (share * local[:, :4, 1] / lengths[:4]).sum(1)
    r = (share * radii[:4]).sum(1)
    # Side strip: widest at the web, closing to a point just before the tip.
    g_finger = 0.44 * r * (1 - smoothstep((along - 0.10) / 0.68)) - 0.04
    g_palm = 3.9 * smoothstep((y - 50) / 34) - 0.04
    gusset = (1 - into) * g_palm + into * g_finger
    shift = -0.9
    hand_back = height - shift - gusset
    hand_front = shift - height - gusset

    tx, ty, tz = local[:, THUMB].T
    ring, limit = ty - 21 - 0.30 * tx + 0.10 * tz, (reach[:, THUMB] - 0.30) * 40
    k = np.clip(0.5 + (limit - ring) / 14, 0, 1)  # rounded where the two meet
    thumb = limit * (1 - k) + ring * k - 7 * k * (1 - k)
    ta = ty / lengths[THUMB]
    # The strip is on the web side only; the outer side is one plain seam.
    web = (np.linalg.inv(frames[THUMB, 0])[:3, :3] @ (hand.roots["index"] - hand.roots["thumb"]))[0]
    inner = smoothstep(np.sign(web) * tx / 6 + 0.5)
    g_thumb = 3.34 * inner * smoothstep((ta - 0.17) / 0.18) * (1 - smoothstep((ta - 0.45) / 0.37)) - 0.04
    thumb_back = tz + 0.6 - g_thumb
    thumb_front = -tz - 0.6 - g_thumb

    # Dipped tip: an oblique cut, long on the pad and short on the nail side.
    tip = np.full(n, -30.0)
    owner = reach.argmax(1)
    for i, name in enumerate(NAMES):
        l3 = hand.lengths[name][2] / s
        rr = hand.widths[name][3] / 2 / s
        m = (owner == i) & (reach[:, i] > 0.5)
        lx, ly, lz = local[m, i].T
        low, high = 0.76 * l3, 0.10 * l3  # reach from the end on pad and nail sides
        cut = ly - (lengths[i] - (low + high) / 2) - (low - high) / 2 * np.tanh(lz / rr * 1.15) / np.tanh(1.15)
        tip[m] = cut

    # Knit coordinates in mm: wales run up each digit, courses run around it.
    grid = np.linspace(0, np.pi / 2, 400)
    e = 2 / 2.48
    hh, vv = np.sin(grid) ** e, 0.37 * np.cos(grid) ** e
    arc = np.r_[0, np.cumsum(np.hypot(np.diff(hh), np.diff(vv)))]
    flat = np.sign(h) * np.interp(np.abs(h), hh, arc) * half + (hi + lo) / 2
    # The thumb root bulges past the palm section, so plain x is the better guide there.
    flat += (x - flat) * smoothstep(reach[:, THUMB] / 0.10) + (beyond - h) * half * (
        1 - smoothstep(reach[:, THUMB] / 0.10)
    )
    uv = {}
    for key, sign in (("back", 1), ("front", -1)):
        across = np.arctan2(local[:, :, 0], sign * local[:, :, 2]) * np.hypot(local[:, :, 0], local[:, :, 2])
        root = np.array([hand.roots[m] for m in NAMES]) / s
        uf = (share * (across[:, :4] + root[:4, 0])).sum(1)
        vf = (share * (local[:, :4, 1] + root[:4, 1])).sum(1)
        uv["hand_" + key] = np.c_[(1 - into) * flat + into * uf, (1 - into) * y + into * vf]
        uv["thumb_" + key] = np.c_[across[:, THUMB], ty]
    uv["hand_side"] = np.c_[height, uv["hand_back"][:, 1]]
    uv["thumb_side"] = np.c_[tz, ty]

    # Three points on the back of the hand, running between the metacarpals.
    roots = np.array([hand.roots[m][:2] for m in NAMES[:4]]) / s
    mids = (roots[1:] + roots[:-1]) / 2
    points = []
    for mx, my in mids:
        a = np.clip((y - 27) / (my - 16 - 27), -0.5, 1.5)
        points.append(x - mx * (0.62 + 0.30 * a))
    return dict(
        x=x, y=y, z=z, reach=reach, local=local, owner=owner, into=into, height=height,
        hand_back=hand_back, hand_front=hand_front, gusset=gusset, thumb=thumb,
        thumb_back=thumb_back, thumb_front=thumb_front, g_thumb=g_thumb, tip=tip,
        cuff=CUFF - y, points=points, ends=mids[:, 1] - 16, uv=uv,
        lengths=lengths, radii=radii,
    )  # fmt: skip


def relief(hand, c):
    """Cloth folds at the flexed joints: fine, shallow and on the closing side."""
    out = np.zeros(len(c["x"]))
    s = hand.scale
    for i, name in enumerate(NAMES):
        l1, l2, _ = hand.lengths[name] / s
        lx, ly, lz = c["local"][:, i].T
        on = smoothstep((c["reach"][:, i] - 0.5) / 0.4)
        r = np.hypot(lx, lz)
        front = smoothstep((-lz / np.maximum(r, 1) + 0.25) / 0.9)
        for j, (joint, amp, span) in enumerate(((l1, 0.30, 5.6), (l1 + l2, 0.17, 3.8))):
            q = ly - joint + 0.5 * np.sin(0.45 * lx + 1.7 * i + j) + 0.02 * lx**2
            amp *= 0.55 if i == THUMB else 1.0
            out += on * front * amp * gauss(q / span) * np.cos(2 * np.pi * q / (3.9 - 0.5 * j))
    return out


def ripple(p, seed=7, scale=17.0, octaves=14):
    """Smooth deterministic low-frequency noise, roughly in -1..1."""
    rng = np.random.default_rng(seed)
    k = rng.normal(size=(octaves, 3))
    k *= (2 * np.pi / scale / np.linalg.norm(k, axis=1) * rng.uniform(0.6, 1.5, octaves))[:, None]
    return np.sin(p @ k.T + rng.uniform(0, 6.28, octaves)).sum(1) / np.sqrt(octaves)


def build(args):
    hand = Hand(args.variant)
    skin = Skin.read(hand, args.source / f"{args.variant}.npz")
    f = np.asarray(skin.mesh.faces, "i8")
    stl = args.source / f"{args.variant}_{args.pose}.stl"
    tri = np.asarray(tm.load(stl, process=False).triangles)
    posed = np.asarray(skin.vertices(args.pose))
    if tri.shape[0] != len(f) or np.abs(tri - posed[f]).max() > 0.01:
        raise SystemExit(f"{stl.name} and {args.variant}.npz disagree: rerun ../surface.py")
    rest = np.empty_like(posed)
    rest[f.ravel()] = tri.reshape(-1, 3)  # the exported STL is what gets rendered

    data = np.hstack([skin.mesh.vertices, rest, skin.weights])
    for _ in range(args.levels):
        op, f = loop_operator(f, len(data))
        data = op @ data
    flat, rest, w = data[:, :3], data[:, 3:6], data[:, 6:]
    s = hand.scale
    c = pattern(hand, flat, w)
    normals = np.asarray(tm.Trimesh(rest, f, process=False).vertex_normals)
    base = rest.copy()

    # ---- seam lines on the rest pose
    on_thumb = c["thumb"]
    clear = (c["tip"] < 0) & (c["cuff"] < 0)
    hand_side, thumb_side = clear & (on_thumb < 0), clear & (on_thumb > 0)
    lines = {
        "back": isolines(base, f, c["hand_back"], hand_side),
        "front": isolines(base, f, c["hand_front"], hand_side & (c["gusset"] > 0.12)),
        "thumb_back": isolines(base, f, c["thumb_back"], thumb_side),
        "thumb_front": isolines(base, f, c["thumb_front"], thumb_side & (c["g_thumb"] > 0.12)),
        "gusset": isolines(base, f, on_thumb, clear),
    }
    lines = {k: [resample(p, 0.1) for p in q] for k, q in lines.items()}
    lines = {k: [p for p in q if len(p) > 50] for k, q in lines.items()}
    edges = {
        "tip": isolines(base, f, c["tip"]),
        "cuff": isolines(base, f, c["cuff"], c["y"] > 5),
    }
    edges = {k: [q for q in (resample(p, 0.1) for p in v) if len(q) > 50] for k, v in edges.items()}
    for k, q in {**lines, **edges}.items():
        print(f"{k:12s}", len(q), "runs", [round(len(p) / 10) for p in q], "mm")

    def distance(groups, cap):
        d, _ = cKDTree(np.vstack(groups)).query(base, distance_upper_bound=cap, workers=8)
        return np.minimum(d, cap)

    seam = distance([p for q in lines.values() for p in q], 6.0)
    tip = np.sign(c["tip"]) * distance(edges["tip"], 40.0)
    cuff = np.sign(c["cuff"]) * distance(edges["cuff"], 30.0)
    point = np.full(len(base), 9.0)
    for q, end in zip(c["points"], c["ends"]):
        ok = (c["height"] > 2) & (on_thumb < -1)
        fade = smoothstep((c["y"] - 25) / 5) * (1 - smoothstep((c["y"] - end + 5) / 5))
        point = np.minimum(point, np.where(ok, np.abs(q) + 1.6 * (1 - fade), 9.0))

    # ---- relief, mm along the surface normal
    cloth = 1 - smoothstep((tip + 0.3) / 0.6)
    up = 0.07 * ripple(base) * cloth
    up += relief(hand, c) * cloth
    up += cloth * (0.17 * gauss((seam - 0.95) / 0.65) - 0.30 * gauss(seam / 0.34))
    up += 0.50 * gauss(point / 0.55) - 0.12 * gauss((point - 1.25) / 0.5)
    up += 0.34 * smoothstep((tip + 0.12) / 0.55) - 0.16 * gauss((tip + 0.45) / 0.35)
    # Ribbed band, its rib count closing exactly around the wrist.
    band = smoothstep((cuff + 0.1) / 0.8)
    ring = (np.abs(c["y"] - 7) < 0.6)
    centre = base[ring].mean(0)
    angle = np.arctan2(base[:, 2] - centre[2], (base[:, 0] - centre[0]) * 0.55)
    order = np.argsort(angle[ring])
    loop = base[ring][order][:, [0, 2]]
    bins = np.linspace(-np.pi, np.pi, 361)
    which = np.digitize(angle[ring][order], bins) - 1
    mean = np.array([loop[which == k].mean(0) for k in range(360)])
    step = np.linalg.norm(np.roll(mean, -1, 0) - mean, axis=1)
    around = np.interp(angle, (bins[1:] + bins[:-1]) / 2, np.cumsum(step) - step[0], period=2 * np.pi)
    girth = step.sum()
    ribs = round(girth / 2.3)
    phase = np.interp(np.mod(angle, 2 * np.pi),
                      np.linspace(0, 2 * np.pi, 361),
                      np.r_[0, np.cumsum(np.roll(step, -180))] / girth)  # fmt: skip
    hem = smoothstep((c["y"] - 2.4) / 0.7)
    up += band * (0.16 + 0.20 * np.cos(2 * np.pi * ribs * phase) * hem)
    up -= 0.22 * gauss((cuff + 0.1) / 0.35)
    up += 0.10 * (1 - hem) - 0.20 * gauss((c["y"] - 2.7) / 0.35)
    up *= smoothstep((c["y"] + 0.4) / 0.9)  # leave the flat wrist end alone
    out = base + normals * (up * s)[:, None]
    print("relief mm  min %.2f  max %.2f" % (up.min(), up.max()), " girth %.0f mm, %d ribs" % (girth, ribs))

    # ---- topstitching sits on the displaced cloth
    moved = np.asarray(tm.Trimesh(out, f, process=False).vertex_normals)
    tree = cKDTree(base)
    thread = []

    def topstitch(field, keep, where):
        side = np.where(field > 0, 1, -1) * distance([p for k in where for p in lines[k]], 6.0)
        for p in isolines(base, f, side, keep & (np.abs(side) < 3), 1.05):
            if len(p) > 8:
                thread.extend(stitches(p, tree, out, moved))

    # Stay clear of crossing seams so runs end neatly beside them.
    topstitch(c["hand_back"], clear & (on_thumb < -1.5) & (tip < -1.2) & (cuff < -1.0), ["back"])
    topstitch(c["thumb_back"], clear & (on_thumb > 1.5) & (tip < -1.2), ["thumb_back"])
    topstitch(-on_thumb, clear & (cuff < -1.0) & (np.abs(on_thumb) < 9), ["gusset"])
    print("stitches", len(thread), " triangles", len(f))

    uv = c["uv"]
    np.savez(
        args.out / "glove.npz",
        vertices=out.astype("f4"), faces=f.astype("i4"),
        thumb=on_thumb.astype("f4"), hand_back=c["hand_back"].astype("f4"),
        hand_front=c["hand_front"].astype("f4"), thumb_back=c["thumb_back"].astype("f4"),
        thumb_front=c["thumb_front"].astype("f4"), seam=seam.astype("f4"),
        tip=tip.astype("f4"), cuff=cuff.astype("f4"), point=point.astype("f4"),
        rib=(phase * ribs).astype("f4"), height_y=c["y"].astype("f4"),
        thread=np.concatenate(thread).astype("f4"),
        thread_len=np.array([len(t) for t in thread], "i4"),
        landmarks=np.array([hand.landmarks(args.pose)[m] for m in NAMES], "f4"),
        frames=hand.frames(args.pose).astype("f4"),
        **{"uv_" + k: q.astype("f4") for k, q in uv.items()},
    )  # fmt: skip


# ------------------------------------------------------------------ knit tile
def knit(path, wales=8, courses=10, px=112):
    """Plain-knit relief from actual interlooped yarn centre lines; tiles exactly."""
    rng = np.random.default_rng(3)
    aspect = 0.80  # course height over wale width
    w, h = wales * px, round(courses * px * aspect)
    height = np.full((h, w), -1.0)
    tone = np.zeros((h, w))
    ph = px * aspect
    a, d, r = 0.225, 0.15, 0.205  # loop swing, depth and yarn radius, in wales
    t = np.linspace(0, 2 * np.pi * wales, wales * 420, endpoint=False)
    jitter = lambda amp: sum(  # noqa: E731
        amp * rng.normal() * np.sin(t / wales * k + rng.uniform(0, 6.28)) for k in range(1, 9)
    )
    R = int(r * px) + 2
    oy, ox = np.mgrid[-R : R + 1, -R : R + 1]
    for row in range(courses):
        cx = (t / (2 * np.pi) + a * np.sin(2 * t) + jitter(0.010)) * px
        cy = (row + 0.5 + 0.80 * np.cos(t) + jitter(0.012)) * ph
        cz = -d * np.cos(2 * t) - 0.09 * np.cos(t)
        dx, dy = np.gradient(cx), np.gradient(cy)
        norm = np.hypot(dx, dy)
        dx, dy = dx / norm, dy / norm
        run = np.cumsum(norm) / px
        shade = rng.normal() * 0.07 + jitter(0.08)
        for i in range(len(t)):
            ix, iy = int(round(cx[i])), int(round(cy[i]))
            qx, qy = ox + ix - cx[i], oy + iy - cy[i]
            across = (qx * -dy[i] + qy * dx[i]) / px / r
            dist = np.hypot(qx, qy) / px / r
            m = dist < 1
            q = across[m]
            # Two-ply twist with finer filaments over it.
            lie = run[i] * 2 * np.pi
            ply = 0.13 * np.abs(np.cos(lie * 1.55 + 1.5 * np.arcsin(np.clip(q, -1, 1)))) ** 0.6
            hair = 0.022 * np.sin(lie * 3.1 + 17 * q) + 0.014 * np.sin(lie * 7.3 + 29 * q + row)
            z = cz[i] + r * (np.sqrt(1 - dist[m] ** 2) + ply + hair)
            yy, xx = (oy[m] + iy) % h, (ox[m] + ix) % w
            better = z > height[yy, xx]
            height[yy[better], xx[better]] = z[better]
            tone[yy[better], xx[better]] = shade[i] + 2.2 * hair[better]
    lo, hi = -0.22, height.max()
    height = np.clip((height - lo) / (hi - lo), 0, 1)
    Image.fromarray((height[::-1] * 65535).astype("u2")).save(path / "knit_height.png")
    tone = np.clip(0.5 + tone * 0.35, 0, 1)
    Image.fromarray((tone[::-1] * 255).astype("u1")).save(path / "knit_tone.png")
    print("knit tile", (w, h), "relief %.2f wales" % (hi - lo))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--variant", default="slim")
    p.add_argument("--pose", default="rest")
    p.add_argument("--levels", type=int, default=2, help="Loop subdivisions")
    p.add_argument("--source", type=Path, default=HERE.parent / "out")
    p.add_argument("--out", type=Path, default=HERE / "out")
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    wanted = [args.source / f"{args.variant}.npz", args.source / f"{args.variant}_{args.pose}.stl"]
    if not all(q.exists() for q in wanted):
        subprocess.run(
            [sys.executable, str(HERE.parent / "surface.py"), "--variant", args.variant, "--out", str(args.source)],
            check=True, timeout=900,
        )  # fmt: skip
    build(args)
    knit(args.out)
