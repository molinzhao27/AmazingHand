"""Study variant of the thumb hinge that also swings back to an open spread.

    from hardware.thumb_span.module import build     # cad/personal on sys.path
    part = build("thumb")                            # same keys as hardware.thumb.module.build

Same solids, pin, hardware and line order as hardware/thumb. Only the axis and the stops
differ: q < 0 opens the hand, q = 0 is the approved rest, q > 0 swings out for the fist.
The return elastic now pulls to Q_MIN, so rest is held by the opposition line, not by a stop.
"""

import importlib.util
from math import cos, radians, sin
from pathlib import Path

import numpy as np

from mechanism import dimensions
from rig import NAMES, Hand, transform

# --- Axis. PHI rolls it about the metacarpal, PSI tips it along the metacarpal.
PHI, PSI = 20.0, -3.0
OUTBOARD, SHIFT = 9.8, (0.0, 0.0)  # hinge centre along the axis from the CMC, then across it
Q_MIN, Q_MAX = -21.5, 40.0
STOP_GAP = 0.25  # deg from Q_MIN to the open stop
# Further changes to hardware/thumb/module.py. The knot pocket sits 0.5 mm nearer the pin, so
# the opposition line clears its mouth at the open stop.
OVERRIDES = {"SIDE_ANCHOR": (2.6, 8.0, -7.6)}


def _private_copy():
    """The approved module under another name, so its own constants stay untouched."""
    path = Path(__file__).resolve().parents[1] / "thumb/module.py"
    spec = importlib.util.spec_from_file_location("hardware.thumb_span._base", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def axis_frame(cmc, phi, psi, outboard, shift):
    """(J, unit axis). J: +X inboard along the pin, +Y as near the metacarpal as possible."""
    bone, root = cmc[:3, 1], cmc[:3, 3]
    level = np.cross([0, 0, 1], bone)
    level /= np.linalg.norm(level)
    level *= np.sign(-level[0])
    square = cos(radians(phi)) * level + sin(radians(phi)) * np.cross(level, bone)
    axis = cos(radians(psi)) * square + sin(radians(psi)) * bone
    y = bone - (bone @ axis) * axis
    y /= np.linalg.norm(y)
    z = np.cross(-axis, y)
    return transform(np.column_stack([-axis, y, z]), root + outboard * axis + shift[0] * y + shift[1] * z), axis


def frames(hand=None):
    hand = hand or Hand()
    cmc = hand.frames("rest")[NAMES.index("thumb"), 0]
    return *axis_frame(cmc, PHI, PSI, OUTBOARD, SHIFT), dimensions(hand)["thumb"]


def configure(**changes):
    """Fresh solids module at the current dimensions, or at trial values for the study."""
    globals().update({k: v for k, v in changes.items() if k in globals()})
    mod = _private_copy()
    mod.frames = frames
    mod.Q_MIN, mod.Q_MAX = Q_MIN, Q_MAX
    mod.REST_GAP = STOP_GAP - Q_MIN  # opens the dorsal stop by the backward travel
    mod.PALMAR = -90.0 - Q_MAX / 2
    for k, v in OVERRIDES.items():
        if not hasattr(mod, k):
            raise ValueError(k)
        setattr(mod, k, v)
    return mod


base = configure()
swing = base.swing
FLEX_FIXED = base.FLEX_FIXED  # hardware/build.py splits the palm here for STEP


def build(name="thumb"):
    return base.build(name)
