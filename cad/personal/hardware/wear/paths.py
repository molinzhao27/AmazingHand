"""Taut centre lines through the actual guide rims, for any pose. Millimetres.

The routes in hardware.cords join guide CENTRES. A line under tension leaves the
centre and lies on the inside rim of every bend. Each round opening is a disc the
line must pass; the shortest path through an ordered list of discs is a convex
problem with a global minimum. Every bend sits on a named rim.
sweep.py checks the result against the solids of the exported STEP.
"""

from dataclasses import dataclass, replace
from functools import lru_cache
from math import sqrt

import cadquery as cq
import numpy as np
from scipy.optimize import minimize

from digits import digit
from hardware.bridge import PLATE
from hardware.frames import CARRIER, LINKS, PORTS
from hardware.knuckles import module as kn
from hardware.thumb import module as th
from rig import apply, rx

LINE = 0.25  # line radius
FLARE = 1.25  # spherical mouth in digits, knuckles and thumb


@dataclass(frozen=True)
class Rim:
    guide: str  # one name per mouth; its inner and outer rim share it
    part: str
    bone: int  # moves with this row of Kinematics.transforms
    center: tuple  # in the hand frame at rest
    axis: tuple
    radius: float  # of the opening
    edge: float = 0.0  # radius of the plastic lip


def _mouth(guide, part, bone, c, inward, bore, sphere):
    """Sharp inner rim (bore meets sphere), and outer rim (sphere meets face)."""
    inward = np.asarray(inward, float) / np.linalg.norm(inward)
    deep = sqrt(sphere**2 - bore**2)
    c = np.asarray(c, float)
    return (
        Rim(guide, part, bone, tuple(c), tuple(inward), sphere),
        Rim(guide, part, bone, tuple(c + deep * inward), tuple(inward), bore),
    )


def _palmar_lip(d, j, fork):
    """Where the spherical mouth breaks out on its palmar side, about pivot j.

    The face there is either the slanted stop or, on the fork, the round slot.
    Only this side of a mouth is loaded when a finger bends. The disc returned
    spans the sphere and has the lip on its edge.
    """
    p, q = digit._guide_y(d, j)
    y0, r = (p if fork else q), d.line_r[j]
    beta = np.radians(d.beta[j] + (0 if fork else digit.STOP_GAP))
    a = np.radians(np.linspace(0, 180, 7201))  # from inside the plastic, past palmar
    s = -1 if fork else 1
    y, z = y0 + s * FLARE * np.cos(a), -r - FLARE * np.sin(a)
    solid = s * y > -z * np.tan(beta)
    if fork:
        solid &= np.hypot(y, z) > d.R[j] + digit.RADIAL_GAP
    i = np.flatnonzero(solid)[-1]
    n = np.array([0, r + z[i], -(y[i] - y0)]) / FLARE
    return Rim("", "", 0, (0, y0, -r), tuple(n * np.sign(n[1])), FLARE)


def _lip(rim, d, j, fork):
    return replace(
        _palmar_lip(d, j, fork), guide=rim.guide, part=rim.part, bone=rim.bone
    )


def _finger_tail(h, n):
    """Rims from the MCP slot to the fingertip pocket, at rest."""
    s = h.specs[n]
    d = digit.Dims(s.lengths, s.widths)
    w = h.neutral
    out = []
    frames = [s.frame @ np.eye(4)] + [w[b] for b in LINKS[n]]
    bones = [CARRIER[n], *LINKS[n]]
    parts = [f"{n}_base", *(f"{n}_{k}" for k in digit.names(d.n))]
    joints = ("MCP", "PIP", "DIP") if d.n == 3 else ("MCP", "IP")
    for j in range(d.n):
        p, q = digit._guide_y(d, j)
        r = d.line_r[j]
        # fork side, in the frame of the segment before the joint
        parent = w[LINKS[n][j]] @ np.eye(4)
        parent[:3, :3] = parent[:3, :3] @ rx(h.rest[n][1 + j])
        back = [0, -1, 0]
        if j:
            back = [0, -s.lengths[j - 1], r - d.line_r[j - 1]]
        z = -r + p * back[2] / back[1]
        o, i = _mouth(
            f"{joints[j]} fork",
            parts[j],
            bones[j],
            [0, p, z],
            back,
            digit.CHANNEL_D / 2,
            FLARE,
        )
        out += [_put(parent, i), _put(parent, _lip(o, d, j, True))]
        # Where the slot meets the slanted stop, if the sphere has not removed that corner.
        rho, b = d.R[j] + digit.RADIAL_GAP, np.radians(d.beta[j])
        ray = np.array([0, -np.sin(b), -np.cos(b)])
        if np.linalg.norm(rho * ray - [0, p, -r]) > FLARE:
            corner = Rim(
                f"{joints[j]} fork",
                parts[j],
                bones[j],
                tuple((rho - 2) * ray),
                (0, -ray[2], ray[1]),
                2.0,
            )
            out.append(_put(parent, corner))
        ahead = [0, 1, 0]
        if j + 1 < d.n:
            ahead = [0, s.lengths[j], r - d.line_r[j + 1]]
        # The mouth is centred on the tunnel, not at the nominal radius.
        z = -r + q * ahead[2] / ahead[1]
        o, i = _mouth(
            f"{joints[j]} tongue",
            parts[j + 1],
            bones[j + 1],
            [0, q, z],
            ahead,
            digit.CHANNEL_D / 2,
            FLARE,
        )
        out += [_put(frames[j + 1], _lip(o, d, j, False)), _put(frames[j + 1], i)]
    end = _put(
        frames[-1],
        Rim(
            "stopper",
            parts[-1],
            bones[-1],
            (0, q + digit.STOPPER_Y, -r),
            (0, 1, 0),
            LINE,
        ),
    )
    return out + [end]


def _put(m, rim):
    return replace(
        rim, center=tuple(apply(m, rim.center)), axis=tuple(m[:3, :3] @ rim.axis)
    )


def _on_ray(rim, polar):
    """Same mouth, cut square to a face that contains the hinge axis (thumb, joint frame)."""
    a = np.radians(polar)
    normal = np.array([0, -np.sin(a), np.cos(a)])
    c = np.array(rim.center)
    off = normal @ c
    return replace(
        rim,
        center=tuple(c - off * normal),
        axis=tuple(normal),
        radius=sqrt(rim.radius**2 - off**2),
    )


def _funnel_lip(rim, raw, g, u, v, z):
    """Lip of a mouth cut into the funnel's slope: sphere meets the local tangent plane."""
    at = cq.Vector(g.s * u, g.y(v), z)
    probe = cq.Vertex.makeVertex(*at.toTuple())
    face = min(raw.Faces(), key=lambda f: f.distance(probe))
    normal = np.array(face.normalAt(at).toTuple())
    c = np.array(rim.center)
    off = normal @ (c - at.toTuple())
    axis = normal * np.sign(normal[1])
    return replace(
        rim,
        center=tuple(c - off * normal),
        axis=tuple(axis),
        radius=sqrt(rim.radius**2 - off**2),
    )


def _knuckle(h, n, kind):
    s = h.specs[n]
    g = kn.Geometry(n, s)
    _, _, _, _, entry = kn._local(n)
    u, v, z = entry[kind]
    flex = kind == "flex"
    bore = (digit.CHANNEL_D if flex else kn.PULL_D) / 2
    m = s.frame

    def mouth(guide, part, bone, v, inward, sphere):
        c = [g.s * u, v - g.P, z]
        return list(_mouth(guide, part, bone, c, [0, inward, 0], bore, sphere))

    base = (f"{n}_base", CARRIER[n])
    o, i = mouth("knuckle entry", "palm_10", 0, v + 0.3, 1, 1.4 if flex else 1.15)
    out = [_funnel_lip(o, kn._fixed_solid(g), g, u, v, z), i]
    o, i = mouth(
        "knuckle exit",
        "palm_10",
        0,
        -1.6 if flex else kn.WALL_V,
        -1,
        FLARE if flex else 1.0,
    )
    out += [i, o]
    at = kn.DISC_R + kn.DISC_GAP if flex else -0.6
    o, i = mouth("base entry", *base, at, 1, FLARE if flex else bore + 0.35)
    out += [o, i]
    if not flex:
        c = [g.s * u, kn.KNOT_WALL - 0.6 - g.P, z]
        out.append(Rim("stopper", *base, tuple(c), (0, 1, 0), LINE))
    return [_put(m, r) for r in out]


def _thumb(h, kind):
    joint, _, d = th.frames()
    seat = np.linalg.inv(joint) @ d.frame
    fixed = th.FLEX_FIXED if kind == "flex" else th.SIDE_FIXED
    a, b = map(np.array, fixed)
    bore = th.BORE / 2
    bone = CARRIER["thumb"]
    o, i = _mouth("eyelet entry", "palm_10", 0, a, b - a, bore, FLARE)
    out = [o, i]
    o, i = _mouth("eyelet exit", "palm_10", 0, b, a - b, bore, FLARE)
    out += [i, _on_ray(o, th.PALMAR) if kind == "side" else o]
    if kind == "side":
        s = np.array(th.SIDE_ANCHOR)
        aim = np.array([b[0] - s[0], -8.5, 0.0])
        aim /= np.linalg.norm(aim)
        c = s + aim * (s[1] - 2.6) / -aim[1]
        o, i = _mouth("carrier entry", "thumb_carrier", bone, c, -aim, bore, FLARE)
        o = _on_ray(o, th.PALMAR + th.Q_MAX + th.OUT_GAP)
        out += [
            o,
            i,
            Rim("stopper", "thumb_carrier", bone, tuple(s), tuple(-aim), LINE),
        ]
    else:
        exit_ = digit.base_interface(d.lengths, d.widths)["flexor_exit"]
        p, e = np.array(th.FLEX_MOVING), apply(seat, [0, th.SOCKET_REAR, exit_[2]])
        o, i = _mouth("carrier entry", "thumb_carrier", bone, p, e - p, bore, FLARE)
        out += [o, i]
        o, i = _mouth("carrier exit", "thumb_carrier", bone, e, p - e, bore, FLARE)
        out += [i]
        t = apply(seat, exit_)
        o, i = _mouth("thumb base entry", "thumb_base", bone, t, t - e, bore, FLARE)
        out += [o, i]
    return [_put(joint, r) for r in out]


def _arc(old, c, inward, toward, bore, rho, angle, depth, frame=None):
    """Discs along the curved surface the line's CENTRE keeps to on a rounded lip."""
    a = np.radians(np.linspace(0, angle, 10))[:, None]
    c, inward = np.asarray(c, float), np.asarray(inward, float) / np.linalg.norm(inward)
    at = c + inward * (depth - (rho + LINE) * np.sin(a))
    rr = [
        replace(
            old,
            center=tuple(p),
            axis=tuple(inward),
            radius=float(bore + (rho + LINE) * (1 - np.cos(x[0]))),
            edge=rho,
        )
        for p, x in zip(at, a)
    ]
    return rr if frame is None else [_put(frame, r) for r in rr]


@lru_cache(maxsize=None)
def rounded(h, key):
    """Use the same cutters as the hardware CAD for each finger and heel exit."""
    from hardware.wear import lips

    n, kind = key.split("_")
    s = h.specs[n]
    d = digit.Dims(s.lengths, s.widths)
    new = {}
    if key in lips.HEEL_KEYS:
        new["heel exit"] = lips.heel_lip(h.interfaces, key), None, True
    if n != "thumb":
        new["knuckle entry"] = lips._entry_lip(h, n, kind), s.frame, False
    if kind == "flex":
        names = ("MCP", "PIP", "DIP") if n != "thumb" else ("MCP", "IP")
        for j, name in enumerate(names):
            p, q = digit._guide_y(d, j)
            w = h.neutral[LINKS[n][j]]
            parent = w.copy()
            parent[:3, :3] = w[:3, :3] @ rx(h.rest[n][1 + j])
            for fork, y, f in ((True, p, parent), (False, q, w)):
                lean = 0.0
                i = j - 1 if fork else j
                if 0 <= i < d.n - 1:
                    lean = (d.line_r[i] - d.line_r[i + 1]) / s.lengths[i]
                z = -d.line_r[j] + y * lean
                inward = np.array([0, 1, lean]) * (-1 if fork else 1)
                rho, angle = lips.FORK[j] if fork else lips.TONGUE
                lip = (
                    [0, y, z],
                    inward,
                    None,
                    lips.BORE,
                    rho,
                    angle,
                    lips.lip_depth(d, j, fork),
                )
                new[f"{name} {'fork' if fork else 'tongue'}"] = lip, f, fork
    out, done = [], set()
    for r in rims(h, key):
        if r.guide not in new:
            out.append(r)
        elif r.guide not in done:
            done.add(r.guide)
            lip, frame, leaving = new[r.guide]
            arc = _arc(r, *lip, frame)
            out += arc if leaving else arc[::-1]
    return out


@lru_cache(maxsize=None)
def _rims(h, key):
    n, kind = key.split("_")
    x, z = PORTS[key]
    start = [
        Rim("wrist slot", "wrist", 0, (x, 0, z), (0, 1, 0), LINE),
        Rim("heel exit", "palm_10", 0, (x, PLATE, z), (0, 1, 0), 1.3),
    ]
    local = _thumb(h, kind) if n == "thumb" else _knuckle(h, n, kind)
    return start + local + (_finger_tail(h, n) if kind == "flex" else [])


def rims(h, key):
    return _rims(h, key)


def _basis(axis):
    a = axis / np.linalg.norm(axis, axis=1)[:, None]
    u = np.cross(a, np.where(np.abs(a[:, :1]) < 0.8, [[1.0, 0, 0]], [[0, 0, 1.0]]))
    u /= np.linalg.norm(u, axis=1)[:, None]
    return u, np.cross(a, u)


def reference_slsqp(centers, axes, radii):
    """Shortest polyline with node i inside disc i. Zero-radius discs are fixed."""
    u, v = _basis(axes)
    rad = np.maximum(radii, 0.0)
    scale = np.where(rad > 0, rad, 0.0)
    n = len(centers)

    def nodes(x):
        w = x.reshape(n, 2) * scale[:, None]
        return centers + w[:, :1] * u + w[:, 1:] * v

    def cost(x):
        d = np.diff(nodes(x), axis=0)
        l = np.linalg.norm(d, axis=1)
        t = d / l[:, None]
        g = np.zeros((n, 3))
        g[:-1] -= t
        g[1:] += t
        return l.sum(), (
            np.column_stack([(g * u).sum(1), (g * v).sum(1)]) * scale[:, None]
        ).ravel()

    row = np.arange(n)

    def jac(x):
        j = np.zeros((n, 2 * n))
        w = x.reshape(n, 2)
        j[row, 2 * row] = -2 * w[:, 0]
        j[row, 2 * row + 1] = -2 * w[:, 1]
        return j

    r = minimize(
        cost,
        np.zeros(2 * n),
        jac=True,
        method="SLSQP",
        constraints={
            "type": "ineq",
            "fun": lambda x: 1 - (x.reshape(n, 2) ** 2).sum(1),
            "jac": jac,
        },
        options={"maxiter": 400, "ftol": 1e-10},
    )
    if not r.success:
        raise ValueError(r.message)
    return nodes(r.x), r.x


def place(h, key, pose, trial=True):
    T = h.transforms(pose)
    rr = rounded(h, key) if trial else rims(h, key)
    c = np.array([apply(T[r.bone], r.center) for r in rr])
    a = np.array([T[r.bone][:3, :3] @ r.axis for r in rr])
    return rr, c, a


def solve(h, key, pose, trial=True):
    rr, c, a = place(h, key, pose, trial)
    return (rr, *taut(c, a, np.array([r.radius - LINE for r in rr])))


def turns(path):
    t = np.diff(path, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    a = np.zeros(len(path))
    a[1:-1] = np.degrees(
        np.arctan2(
            np.linalg.norm(np.cross(t[:-1], t[1:]), axis=1), (t[1:] * t[:-1]).sum(1)
        )
    )
    return a


def taut(centers, axes, radii):
    from .shortest import route

    return route(centers, *_basis(axes), radii)
