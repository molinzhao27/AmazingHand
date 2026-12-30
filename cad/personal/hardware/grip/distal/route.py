"""Bend line with the fingertip guide moved toward the DIP pin. Millimetres, degrees.

Only the four long distal links change. The taut path, the rounded lips and the torque
arms come from hardware.wear, with the DIP tongue mouth and the stopper replaced.
Reads committed JSON only, no build cache.
"""

import json
from dataclasses import replace
from functools import lru_cache
from math import cos, radians, tan

import numpy as np

from digits import digit
from hardware.cords import length
from hardware.frames import ASM, LINKS, NAMES, ROOT, Kinematics
from hardware.wear import lips, paths, travel

HERE = ROOT / "grip/distal"
FINGERS = NAMES[:4]
TARGET = 0.70  # requested DIP arm at the bottle, relative to the current hand
BORE_D = 1.2  # tunnel in the fingertip link, 1.7 elsewhere
LINE_Z = 1.98  # tunnel axis this far palmar of the DIP pin axis (was 3.0 to 3.59)
MIN_WALL = 0.65  # least wall already accepted in this hand, hardware/synchronizer/fingers.py
RHO, ARC = lips.TONGUE  # same wear rounding as every other finger mouth
# The rounded groove floor meets the tunnel roof where both reach the stop face.
STOP_FACE = 75 / 2 + digit.STOP_GAP
FLOOR = (LINE_Z - BORE_D / 2) / cos(radians(STOP_FACE))
PIN_WALL = FLOOR - digit.PIN_RUN_D / 2


def dims(h, n):
    s = h.specs[n]
    return digit.Dims(s.lengths, s.widths)


def mouth_y():
    """Tunnel meets the slanted stop face here, ahead of the pin."""
    return LINE_Z * tan(radians(STOP_FACE))


def pocket_y(d):
    """The stopper pocket stays where it is on the current link."""
    return digit._guide_y(d, 2)[1] + digit.STOPPER_Y


def lip_depth():
    """lips.lip_depth for this bore: the arc must start this deep to reach the stop face."""
    a = radians(ARC)
    z = LINE_Z + BORE_D / 2 + RHO * (1 - cos(a))
    return float(z * tan(radians(STOP_FACE)) - mouth_y() + RHO * np.sin(a))


@lru_cache(maxsize=1)
def kin():
    data = json.loads((ROOT / "interfaces.json").read_text())
    guides = json.loads((ASM / "guide_paths.json").read_text())
    return Kinematics({n: v | guides[n] for n, v in data.items()})


@lru_cache(maxsize=1)
def bottle():
    goal = json.loads((ROOT / "grip/target.json").read_text())["angles_deg"]
    return {n: np.array(goal[n], float) for n in NAMES}


@lru_cache(maxsize=None)
def rims(n, new=True):
    """Ordered guide discs from the wrist to the fingertip stopper."""
    h = kin()
    old = paths.rounded(h, f"{n}_flex")
    if not new or n == "thumb":
        return old
    d, frame, out, done = dims(h, n), h.neutral[LINKS[n][2]], [], False
    for r in old:
        if r.guide == "stopper":
            at = [0, pocket_y(d), -LINE_Z]
            out.append(replace(r, center=tuple(paths.apply(frame, at))))
        elif r.guide != "DIP tongue":
            out.append(r)
        elif not done:
            done = True
            out += paths._arc(r, [0, mouth_y(), -LINE_Z], [0, 1, 0], None, BORE_D / 2,
                              RHO, ARC, lip_depth(), frame)[::-1]
    return out


def solve(n, q, new=True, line=paths.LINE):
    """Taut centre line at joint angles q = [side, MCP, PIP, DIP]."""
    h = kin()
    pose = {**h.rest, n: np.asarray(q, float)}
    T, rr = h.transforms(pose), rims(n, new)
    c = np.array([paths.apply(T[r.bone], r.center) for r in rr])
    a = np.array([T[r.bone][:3, :3] @ r.axis for r in rr])
    room = np.array([r.radius - line if r.radius > paths.LINE else 0.0 for r in rr])
    return pose, rr, paths.taut(c, a, room)[0]


def evaluate(n, q, new=True):
    """Line length, arms [side, MCP, PIP, DIP] in mm, and turn per guide in degrees."""
    pose, rr, p = solve(n, q, new)
    arms = travel.moment_arms(kin(), pose, f"{n}_flex", rr, p)[0]
    turn = {}
    for r, a in zip(rr, paths.turns(p)):
        turn[r.guide] = turn.get(r.guide, 0.0) + float(a)
    return length(p), arms, turn


def gradient(n, q, new=True, step=0.02):
    """Arms again from central differences of the length alone."""
    out = []
    for e in np.eye(len(q)) * step:
        a, b = (length(solve(n, q + s * e, new)[2]) for s in (-1, 1))
        out.append((a - b) / np.radians(2 * step))
    return np.array(out)
