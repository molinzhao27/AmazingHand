"""Where the four assist lines run, in any pose. Millimetres and degrees, no CAD kernel.

    from hardware.assist.geometry import Assist      # cad/personal on sys.path
    a = Assist()
    a.routes(pose)      # {"index_assist": (N, 3) points, ...} in the hand frame, sheath stop to knot
    a.state(pose)       # length, MCP arm, spread arm and disc contact of each line
    a.pulls(pose)       # line drawn in from rest, positive when bending

`pose` is the dictionary used by hardware.frames.Kinematics: [spread, MCP, PIP, DIP].

Finger frame: MCP pin at the origin, +Y to the fingertip, +Z dorsal, u = side * x outward.
Seen from the side the taut line leaves the palm eyelet, may lie on the round tongue of the
proximal link, turns over a rounded lip in that link and ends at a knot. The tongue carries the
line at a constant radius until the finger bends far enough for the line to lift off it.
"""

import json
from dataclasses import dataclass
from math import asin, atan2, cos, hypot, radians, sin

import numpy as np

from digits import digit
from hardware.frames import LINKS, ROOT, Kinematics
from hardware.knuckles import module as kn
from rig import apply

FINGERS = kn.NAMES
LINE = 0.25  # radius of the 0.5 mm braid
BORE = 0.60  # radius of every assist line hole

# --- Wrist window, hand frame
PORTS = {"index": (-6.1, -3.6), "middle": (-2.7, -3.6), "ring": (2.7, -3.6), "little": (6.1, -3.6)}
HEEL = 11.4  # finger side of the palm heel
STOP_Y = 8.7  # sheath ends butt here

# --- Eyelet under each fixed knuckle: positions along the finger from the spread pivot
EYE = (-8.2, -1.6)
EYE_DROP = 0.45  # hole centre below the palmar surface radius R of the joint
# --- Lip and knot pocket in the proximal link, measured from the MCP pin
LIP_U = {"index": 2.3, "middle": 2.7, "ring": 2.5, "little": 2.3}  # as far out as the tongue allows
LIP_RHO = 1.2
LIP_AHEAD = 0.9  # lip face, beyond R
LIP_Z = 2.6  # hole centre, below the pin
KNOT_U, KNOT_GAP = 3.4, 8.5  # sideways, and from the lip face to the pocket


@dataclass(frozen=True)
class Layout:
    """One finger's assist line in its own frame."""

    name: str
    side: int
    R: float  # radius of the joint
    pivot: float
    disc: float  # line centre when it lies on the tongue
    lip_u: float
    slope: float  # sideways drift per mm from the eyelet to the lip
    eye_u: float
    eye_z: float
    lip_y: float
    lip_z: float
    knot: tuple  # u, y, z where the knot bears

    @property
    def lip_centre(self):
        return self.lip_y + LIP_RHO, -self.lip_z - BORE - LIP_RHO


def layout(name, spec):
    g = kn.Geometry(name, spec)
    ahead = g.R + LIP_AHEAD
    # Aim the eyelet so that the line crosses the spread axis. Then its pull does not spread
    # the finger. The lip sits near y = 5 at the grip angle.
    u = LIP_U[name]
    slope = u / (g.P + 5.0)
    return Layout(
        name, g.s, g.R, g.P, g.R - digit.DISC_INSET + LINE, u, slope,
        slope * EYE[1], -(g.R + EYE_DROP),
        ahead, LIP_Z, (KNOT_U, ahead + KNOT_GAP, -LIP_Z),
    )


def _cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def side_view(a, eye, bend):
    """Taut line in the plane of the finger from `eye` (y, z) to the lip.

    Returns points, total length, moment arm about the pin and the angle on the tongue.
    """
    c = digit._turn(a.lip_centre, bend)
    rl, rd = LIP_RHO + LINE, a.disc
    eye = np.asarray(eye, float)
    v = np.subtract(c, eye)
    phi = atan2(v[1], v[0]) + asin(rl / hypot(*v))
    way = cos(phi), sin(phi)
    arm = _cross(way, -eye)
    points, length, contact = [eye], 0.0, 0.0
    if arm < rd:  # the tongue is in the way: tangent onto it, around it, tangent to the lip
        start = atan2(-eye[1], -eye[0]) - asin(rd / hypot(*eye))
        phi = atan2(c[1], c[0]) + asin((rl + rd) / hypot(*c))
        contact, arm = phi - start, rd
        s = np.linspace(start, phi, 25)
        arc = np.column_stack([rd * np.sin(s), -rd * np.cos(s)])
        points += list(arc)
        length += np.linalg.norm(arc[0] - eye) + rd * contact
        begin, free = arc[-1], (hypot(*c) ** 2 - (rl + rd) ** 2) ** 0.5
    else:
        begin, free = eye, (v @ v - rl**2) ** 0.5
    length += free
    turn = max(0.0, phi + radians(bend))
    s = np.linspace(phi, phi - turn, 25)
    points += list(np.column_stack([c[0] - rl * np.sin(s), c[1] + rl * np.cos(s)]))
    length += rl * turn
    return np.array(points), length, arm, np.degrees(contact)


class Assist:
    def __init__(self, hand=None):
        self.h = hand or Kinematics()
        self.at = {n: layout(n, self.h.specs[n]) for n in FINGERS}
        self._rest = {n: self._line(n, self.h.rest)[1]["length_mm"] for n in FINGERS}

    def eye(self, n):
        """Both ends of the eyelet's hole, in the hand frame."""
        a = self.at[n]
        frame = self.h.specs[n].frame
        return [apply(frame, [a.side * a.slope * v, v - a.pivot, a.eye_z]) for v in EYE]

    def _line(self, n, pose):
        a, spec = self.at[n], self.h.specs[n]
        spread, bend = pose[n][:2]
        base = self.h.side(n, spread) @ spec.frame
        rear, front = self.eye(n)
        ex, ey, ez = apply(np.linalg.inv(base), front)
        side, long, arm, contact = side_view(a, (ey, ez), bend)
        # Unrolled, the line is straight: sideways travel is even along the side view.
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(side, axis=0), axis=1))]
        x = ex + (a.side * a.lip_u - ex) * s / s[-1]
        run = apply(base, np.column_stack([x, side]))
        link = self.h.world(pose)[LINKS[n][0]]
        u, y, z = a.knot
        inner = apply(link, [a.side * u, y, z - BORE + LINE])
        px, pz = PORTS[n]
        fixed = np.array([[px, STOP_Y, pz], [px, HEEL, pz], rear])
        points = np.vstack([fixed, run, inner])
        taut = hypot(long, a.side * a.lip_u - ex)
        total = np.linalg.norm(np.diff(np.vstack([fixed, front]), axis=0), axis=1).sum()
        total += taut + np.linalg.norm(run[-1] - inner)
        iface = self.h.interfaces[n]
        way = (run[1] - run[0]) / np.linalg.norm(run[1] - run[0])
        # Torque per newton that swings the finger outward (the line pulls it back to the eyelet).
        twist = -np.cross(run[0] - np.asarray(iface["pivot"]), way) @ np.asarray(iface["axis"])
        return points, {
            "length_mm": float(total),
            "mcp_arm_mm": float(arm * long / taut),
            "spread_arm_mm": float(twist),
            "on_tongue_deg": float(contact),
        }

    def routes(self, pose):
        self.h.validate(pose)
        return {f"{n}_assist": self._line(n, pose)[0] for n in FINGERS}

    def state(self, pose):
        self.h.validate(pose)
        return {f"{n}_assist": self._line(n, pose)[1] for n in FINGERS}

    def pulls(self, pose):
        return {k: self._rest[k.split("_")[0]] - v["length_mm"] for k, v in self.state(pose).items()}

    def target(self):
        """Grip target. The file lists angles in the same order as Kinematics."""
        data = json.loads((ROOT / "grip/target.json").read_text())
        return {n: np.asarray(v, float) for n, v in data["angles_deg"].items()}, data
