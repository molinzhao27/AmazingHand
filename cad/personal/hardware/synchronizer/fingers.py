"""Optional check cord cartridges for the middle and ring fingers. The index stays with cad.py.

    cd cad/personal
    PY=/Users/molin/AmazingHand/.venv/bin/python
    PYTHONPATH=. $PY hardware/synchronizer/fingers.py          # stl/ and step/, about 20 s
    PYTHONPATH=. $PY hardware/synchronizer/check_fingers.py    # every check, fingers.json

Same cord law (strap.Path3), braid, spring and clamp screw as the index. Only the side, the trough and the fingertip
screw are fitted to each bone. The cord takes the side away from that finger's dorsal clamp screws.
Starts from the committed base and rounded links and only removes material. The little finger has no room for this
spring: see little_room().
"""

import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from functools import cached_property
from math import cos, radians, sin, tan

import cadquery as cq
import numpy as np
from cadquery import Solid, Vector, Wire
from scipy.optimize import brentq

import cad
from strap import BRAID, CHILD_DEG, DIP_FLOOR, DIP_Z, HERE, SPRING, Path3, digit, poses
from build_hand import Part
from hardware.anchors import extension_limit
from hardware.frames import ASM
from hardware.knuckles import module as K
from hardware.wear.lips import link
from mechanism import dimensions

rod, box, BONES = cad.rod, cad.box, cad.BONES
HOLE, RIB, POCKET_D, KNOT_D, KNOT_DEEP, RECESS_D = cad.HOLE, cad.RIB, cad.POCKET_D, cad.KNOT_D, cad.KNOT_DEEP, cad.RECESS_D
HEAD_D, HEAD_H, SCREW_L = 3.8, 1.3, 4.0  # M2x4 cheese head, ISO 1207
MIN_WALL = 0.65  # the thinnest wall of the index trial


@dataclass(frozen=True)
class Fit:
    screw_side: int  # X side of the dorsal clamp screws; the cord takes the other one
    cord_x: float
    trough_x: float
    hole: float  # side hole and screw, from the DIP pin
    screw: float
    screw_z: float
    recess: float  # floor of the screw recess, from the middle plane


FITS = {"middle": Fit(-1, 2.3, 4.2, 10.3, 13.9, 0.3, 3.6), "ring": Fit(1, 2.3, 4.2, 10.3, 13.5, 0.3, 3.4)}


class Cartridge:
    """One finger. Everything is drawn with the cord at +X, then mirrored if it belongs on the other side."""

    def __init__(self, name):
        self.name, self.f = name, FITS[name]
        self.s = -self.f.screw_side
        self.spec = dimensions()[name]
        self.D = digit.Dims(self.spec.lengths, self.spec.widths)
        self.path = Path3(self.D)
        self.rest = np.array(self.spec.rest, float)
        self.lo = np.array([extension_limit(name, j) for j in range(3)])
        self.hi = np.array(self.D.flex_max)
        self.rear = -K.SPECS[name].pivot + (4.9**2 - self.f.cord_x**2) ** 0.5  # curved wall of the base's socket
        self.inner = self.f.trough_x - POCKET_D / 2 + SPRING["od"] / 2  # spring axis: the pull seats it on the inner wall
        self.hole = (self.D.piv[2] + self.f.hole, self.f.screw_z)
        self.screw_y = self.D.piv[2] + self.f.screw

    def at(self, p, x=None):
        return np.array([self.f.cord_x if x is None else x, *p], float)

    def sided(self, shape):
        return shape if self.s > 0 else shape.mirror("YZ")

    # ------------------------------------------------------------ spring seat
    def shift(self, q):
        """How far the cord moves towards the PIP inside the proximal bone, from rest: at its MCP and its PIP end."""
        c = lambda j, a: self.path.crossing(j, a)[0]
        return c(0, self.rest[0]) - c(0, q[0]), sum(c(j, q[j]) - c(j, self.rest[j]) for j in (1, 2))

    def hooks(self, q, near=None, far=None):
        """Distance of the two spring hooks from the bone's MCP mouth. The cord also runs sideways to the spring."""
        L = self.seat
        near, far = L["near"] if near is None else near, L["far"] if far is None else far
        side = self.inner - self.f.cord_x
        a, b = self.shift(q)
        along = lambda d, grow: ((np.hypot(d, side) + grow) ** 2 - side**2) ** 0.5
        return along(near, a), L["room"] - along(far, -b)

    @cached_property
    def seat(self):
        """Spring at rest and its trough, which leaves SPARE at both ends over the whole joint range."""
        a, b = (np.array(p) for p in self.path.bone_runs()[0])
        room = np.linalg.norm(b - a)
        body = SPRING["free"] + 2 * SPRING["wire"]
        out = dict(a=a, b=b, u=(b - a) / room, room=room, body=body)
        self.__dict__["seat"] = out  # hooks() reads the lengths above

        def ends(near):
            far = room - near - body
            return self.hooks(self.lo, near, far)[0] - cad.SPARE, self.hooks(self.hi, near, far)[1] + cad.SPARE

        near = brentq(lambda d: sum(ends(d)) - room, 5, room - body - 8)  # the same wall at both ends
        return out | dict(near=near, far=room - near - body, trough=ends(near))

    # ------------------------------------------------------------ cuts
    def flare(self, p, into):
        x, y, z = self.at(p)
        return Solid.makeCone(1.0, HOLE / 2 - 0.05, 1.3, Vector(x, y - into * 0.3, z), Vector(0, into, 0))

    def shoulder(self, j, floor):
        D = self.D
        a0, a1 = -90 + D.beta[j] + digit.STOP_GAP, 90 - digit.DORSAL_SPLIT - digit.EXT_STOP_GAP
        edge = D.t[j] / 2 + 0.5
        ring = digit._cyl_x(D.piv[j], D.R[j] + 1, RIB, edge).cut(digit._cyl_x(D.piv[j], floor, RIB - 1, edge + 1))
        return ring.cut(digit._sector(D.piv[j], a0, a1))

    def funnel(self, mouth, end):
        p, q = self.at(mouth), self.at(end, (self.f.cord_x + self.inner) / 2 + 0.3)
        v = Vector(*(q - p))
        return Solid.makeCone(HOLE / 2, 0.95, v.Length, Vector(*p), v)

    @cached_property
    def trough(self):
        L, x = self.seat, self.f.trough_x
        p0, p1 = (L["a"] + L["u"] * s for s in L["trough"])
        n = np.array([-L["u"][1], L["u"][0]]) * POCKET_D / 2
        side = Wire.makePolygon([Vector(x, *map(float, v)) for v in (p0 - n, p1 - n, p1 + n, p0 + n)], close=True)
        return rod(self.at(p0, x), self.at(p1, x), POCKET_D).fuse(Solid.extrudeLinear(side, [], Vector(10, 0, 0))).clean()

    @cached_property
    def cuts(self):
        """Named cutters per bone, cord side at +X."""
        D, f, L = self.D, self.f, self.seat
        (a, b), (c, d) = self.path.bone_runs()
        r0, slot = D.line_r[0], digit._guide_y(D, 0)[0]
        q0, q1 = (L["a"] + L["u"] * s for s in (L["trough"][0] + 1, L["trough"][1] - 1))
        entry = (D.piv[2] + DIP_Z * tan(radians(CHILD_DEG)), DIP_Z)
        (hy, z), y, k = self.hole, self.screw_y, f.recess
        return {
            "base": {"tunnel": rod(self.at((slot + 1, -r0)), self.at((self.rear - 2, -r0)), HOLE), "mouth": self.flare((slot, -r0), -1),
                     "knot": rod(self.at((self.rear + KNOT_DEEP, -r0)), self.at((self.rear - 2, -r0)), KNOT_D)},
            "proximal": {"groove": self.shoulder(0, r0 - digit.CHANNEL_D / 2), "mouth_a": self.flare(a, 1), "mouth_b": self.flare(b, -1),
                         "trough": self.trough, "funnel_a": self.funnel(a, q0), "funnel_b": self.funnel(b, q1)},
            "middle": {"groove": self.shoulder(1, D.line_r[1] - digit.CHANNEL_D / 2), "mouth_c": self.flare(c, 1),
                       "mouth_d": self.flare(d, -1), "tunnel": rod(self.at(c), self.at(d), HOLE)},
            "distal": {"groove": self.shoulder(2, DIP_FLOOR), "mouth": self.flare(entry, 1), "tunnel": rod(self.at(entry), self.at(self.hole), HOLE),
                       "side_hole": rod(self.at(self.hole), self.at(self.hole, 10), HOLE),
                       "recess": rod((k, y, z), (k + 8, y, z), RECESS_D),
                       "slot": box(k + 1.1, k + 8, hy - HOLE / 2, y, z - HOLE / 2, z + HOLE / 2),
                       "pilot": rod((k + BRAID - SCREW_L - 0.6, y, z), (k + 1, y, z), digit.SET_SCREW_PILOT)}}

    @cached_property
    def parts(self):
        """(approved parts, cartridge parts) in the straight frame, true side."""
        old = {k: link(self.name, k) for k in BONES[1:]}
        old["base"] = K._local(self.name)[2]
        for j, w in enumerate(self.D.pin_len):
            old[f"pin{j}"] = digit._cyl_x(self.D.piv[j], digit.PIN_D / 2, -w / 2, w / 2)
        new = dict(old)
        for k, c in self.cuts.items():
            new[k] = digit._solid(k, old[k].cut(*map(self.sided, c.values())))
        return old, new

    # ------------------------------------------------------------ bought parts and cord
    @cached_property
    def bits(self):
        """Bone and solid of each bought part at rest, straight frame, true side."""
        L, (_, z), y = self.seat, self.hole, self.screw_y
        s0 = L["a"] + L["u"] * L["near"]
        k, r0 = self.f.recess + BRAID, self.D.line_r[0]
        screw = rod((k, y, z), (k + HEAD_H, y, z), HEAD_D).fuse(rod((k - SCREW_L, y, z), (k, y, z), 1.55))
        rear = self.rear + KNOT_DEEP
        out = {"spring": (1, rod(self.at(s0, self.inner), self.at(s0 + L["u"] * L["body"], self.inner), SPRING["od"])),
               "clamp_screw": (3, screw), "knot": (0, rod(self.at((rear - 1.4, -r0)), self.at((rear, -r0)), 1.5))}
        return {k: (b, self.sided(s)) for k, (b, s) in out.items()}

    def turn(self, p, q, upto):
        p = np.array(p, float)
        for j in reversed(range(upto)):
            y, z, a = p[1] - self.D.piv[j], p[2], radians(q[j])
            p = np.array([p[0], self.D.piv[j] + y * cos(a) + z * sin(a), -y * sin(a) + z * cos(a)])
        return p

    def wrap(self, j, q):
        z, r = self.path.pip if j == 1 else self.path.dip
        p = np.array(self.path.exit(j, z))
        e = np.array(digit._turn((z * tan(radians(CHILD_DEG)), z), q[j]))
        pts = [p, e]
        if digit._span(p, e, r)[1] >= r - 1e-9 and q[j] > 1e-6:
            ang = lambda v: np.arctan2(v[1], v[0])
            a = ang(p) - np.arccos(r / np.linalg.norm(p))
            b = ang(e) + np.arccos(min(1, r / np.linalg.norm(e)))
            if a > b:
                n = max(3, int((a - b) / radians(6)))
                pts = [p, *[np.array([cos(t), sin(t)]) * r for t in np.linspace(a, b, n)], e]
        return [self.at((self.D.piv[j] + v[0], v[1])) for v in pts]

    def line(self, q):
        """Cord as two polylines, base to spring and spring to fingertip, true side."""
        L, D = self.seat, self.D
        (a, _), (_, d) = self.path.bone_runs()
        r0, slot = D.line_r[0], digit._guide_y(D, 0)[0]
        near, far = self.hooks(q)
        hook = lambda s: self.turn(self.at(L["a"] + L["u"] * s, self.inner), q, 1)
        first = [self.at((self.rear + KNOT_DEEP, -r0)), self.at((slot, -r0)), self.turn(self.at(a), q, 1), hook(near)]
        second = [hook(far)] + [self.turn(p, q, 1) for p in self.wrap(1, q)] + [self.turn(self.at(d), q, 2)]
        second += [self.turn(p, q, 2) for p in self.wrap(2, q)][1:] + [self.turn(self.at(self.hole), q, 3)]
        return [np.array(x) * [self.s, 1, 1] for x in (first, second)]

    def pose(self, shape, q, bone):
        for j in reversed(range(bone)):
            shape = shape.rotate(Vector(0, self.D.piv[j], 0), Vector(1, self.D.piv[j], 0), -q[j])
        return shape

    def bodies(self, q, braid=BRAID - 0.06):
        """Cord, spring and fasteners at joint angles q. The spring is drawn at its true, stretched length."""
        first, second = self.line(q)
        out = {"cord_a": cad.tube(first, braid), "cord_b": cad.tube(second, braid),
               "spring": rod(tuple(first[-1]), tuple(second[0]), SPRING["od"] - 0.02)}
        return out | {k: self.pose(s, q, b) for k, (b, s) in self.bits.items() if k != "spring"}


def little_room(wall=0.65):
    """The same spring in the little finger, at its best: rounded trough ends and `wall` mm left to both joints.

    Returns the spare travel at each end of the spring, mm. The index trial was given 0.6. Negative: it jams.
    """
    spec = dimensions()["little"]
    D, r = digit.Dims(spec.lengths, spec.widths), POCKET_D / 2
    path, rest = Path3(D), np.array(spec.rest, float)
    a, b = (np.array(p) for p in path.bone_runs()[0])
    room, body = np.linalg.norm(b - a), SPRING["free"] + 2 * SPRING["wire"]
    u, c = (b - a) / room, lambda j, x: path.crossing(j, x)[0]
    clear = [D.R[j] + digit.RADIAL_GAP + wall for j in (0, 1)]

    def spare(x, cord_x, qs):
        dx = max(0.0, x - D.t[1] / 2 - digit.SIDE_GAP)  # the slot for the PIP tongue is narrower than the trough
        lo = brentq(lambda s: np.hypot(*(a + u * s)) - clear[0] - r, 0, 12) - r
        hi = brentq(lambda s: np.hypot(*(a + u * s - (D.piv[1], 0))) - clear[1] + wall - ((r + wall) ** 2 - dx**2) ** 0.5, room / 2, room) + r
        axis = x - r + SPRING["od"] / 2
        near = min(c(0, rest[0]) - c(0, q[0]) for q in qs)
        far = max(sum(c(j, q[j]) - c(j, rest[j]) for j in (1, 2)) for q in qs)
        hook = lambda d, grow, side: ((np.hypot(d, side) + grow) ** 2 - side**2) ** 0.5
        left = lambda e: room - body - hook(lo + e, -near, axis - 2.3) - hook(room - hi + e, far, axis - cord_x)
        return brentq(left, -1, 3)

    full = [np.array([extension_limit("little", 0), 0, 0]), np.array(D.flex_max)]
    tries = [(x, cx) for x in (3.5, 3.6, 3.7, 3.8, 3.95) for cx in (2.05, 2.15)]
    return dict(whole_joint_range=max(spare(*t, full) for t in tries), eight_hand_poses=max(spare(*t, list(poses("little").values())) for t in tries))


def print_frame(name, bone):
    """Straight digit frame to the hand's own print orientation, from the committed manifest."""
    p = json.loads((ASM / "hand_10.json").read_text())["parts"][f"{name}_{bone}"]
    return np.linalg.inv(np.array(p["print_to_hand"]))


def hand_mesh(c, bone):
    """Closed mesh of a cartridge part in the hand frame at rest, like the meshes of hand_10."""
    place = K._loc(np.asarray(c.spec.frame, float))
    return Part(f"{c.name}_{bone}", "link", c.pose(c.parts[1][bone], c.rest, BONES.index(bone)).moved(place)).mesh()


def export(name):
    c, sizes = Cartridge(name), {}
    for k in BONES:
        m = hand_mesh(c, k)
        m.apply_transform(print_frame(name, k))
        m.apply_translation([*-m.bounds.mean(0)[:2], -m.bounds[0, 2]])
        assert m.is_volume and m.body_count == 1, (name, k)
        m.export(HERE / f"stl/{name}_{k}_trial.stl")
        sizes[k] = m.extents.round(2).tolist()
    colour = dict(base="#64817f", spring="#cd8841", clamp_screw="#a8b6ba")
    a = cq.Assembly(name=f"{name}_check_cord_rest")
    for k, s in c.parts[1].items():
        s = digit.step_link(s) if k in BONES[1:] else s
        a.add(c.pose(s, c.rest, cad.bone_of(k)), name=k, color=cq.Color(colour.get(k, "#85979b" if k.startswith("pin") else "#e2e3df")))
    for k, s in c.bodies(c.rest, BRAID).items():
        a.add(s, name=k, color=cq.Color(colour.get(k, "#c0392b")))
    path = HERE / f"step/{name}_check_cord_rest.step"
    a.export(str(path))
    back = cq.importers.importStep(str(path)).val()
    want = [c.parts[1][k].Volume(1e-7) for k in BONES]
    off = max(min(abs(v.Volume(1e-7) - w) for v in back.Solids()) for w in want)
    assert back.isValid() and len(back.Solids()) == 12 and off < 0.05, (name, len(back.Solids()), off)
    return name, sizes, off


if __name__ == "__main__":
    with ProcessPoolExecutor(2) as pool:
        for row in pool.map(export, FITS):
            print(*row)
    print("little finger, spare spring travel, mm:", little_room())
