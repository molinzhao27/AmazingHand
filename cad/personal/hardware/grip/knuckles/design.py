"""Spread lock and clevis ties for the full-bottle grip (CadQuery, mm).

    cd cad/personal && python -m hardware.grip.knuckles.design     # rewrites stl/, step/, changes.json

Two additions to ../../knuckles/module.py, whose frame is used here: u outward, v toward the
fingertip from the spread dowel, z toward the back of the hand.

Lock   one captive M3x4 cone-point set screw per finger, threaded through the clevis top plate on the
       inner side of the dowel. Its cone wedges on the wristward flank of a pocket in the tongue and
       pushes the tongue onto the rest stop beside it. Opening loads go to the screw, closing loads
       to the stop, and there is no free play between them. FREE_TURNS out, the finger spreads as before.
Ties   three bars that join neighbouring clevises above the cable level, so one finger's sideways load is
       shared by the four rails.
"""

import json
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import numpy as np
from cadquery import Solid, Vector, Wire

from hardware.frames import CARRIER
from hardware.knuckles import module as km
from mechanism import dimensions
from palm import rod

HERE = Path(__file__).resolve().parent
NAMES = km.NAMES

# --- lock screw, ISO 4027 / DIN 914 M3x4, 90 deg cone
SCREW_D, SCREW_L, PITCH, TIP_R, KEY = 3.0, 4.0, 0.5, 0.15, 1.5
PILOT = 2.5  # tapped or thread-formed M3
FROM_EDGE = 2.8  # screw axis from the inner edge of the plate and tongue
LOCK_V = -0.8  # just wristward of the dowel, where the plate is thicker
DEPTH = 1.0  # cone tip below the tongue's back when seated
FREE_TURNS = 2.5
RELIEF = 0.3  # pocket runs on toward the fingertip, so only the wristward flank can touch
SPARE = 0.25  # the pocket fits a cone this much deeper, for a flank that prints too far away

# --- ties: (digit, u, v, z) at each end, inside the clevis blocks
TIE_D = 4.8
SLIDE = 0.5  # kept clear each side of the finger base, which slides in from the front
TIES = {
    "index_middle": (("index", -7.6, -7.3, 4.8), ("middle", 7.6, -7.3, 4.8)),
    "middle_ring": (("middle", -7.6, -7.3, 4.8), ("ring", -7.6, -7.3, 4.8)),
    "ring_little": (("ring", 7.0, -9.5, 4.0), ("little", -7.0, -7.3, 4.6)),
}


@lru_cache(maxsize=None)
def geometry(name):
    return km.Geometry(name, dimensions()[name])


def frame(name):
    return np.asarray(dimensions()[name].frame, float)


def world(name, u, v, z):
    g = geometry(name)
    return (frame(name) @ [g.s * u, v - g.P, z, 1.0])[:3]


def lock_uv(name):
    return -(geometry(name).tongue - FROM_EDGE), LOCK_V


def lever(name):
    return float(np.hypot(*lock_uv(name)))


def _stadium(g, u, v0, v1, r, z):
    """Slot outline along v. The same edges at every level, so two of them loft cleanly."""
    x, y0, y1 = g.s * u, g.y(v0), g.y(v1)
    p = lambda a, b: Vector(a, b, z)
    return Wire.assembleEdges([
        cq.Edge.makeLine(p(x + r, y0), p(x + r, y1)),
        cq.Edge.makeThreePointArc(p(x + r, y1), p(x, y1 + r), p(x - r, y1)),
        cq.Edge.makeLine(p(x - r, y1), p(x - r, y0)),
        cq.Edge.makeThreePointArc(p(x - r, y0), p(x, y0 - r), p(x + r, y0)),
    ])


def _pocket(g):
    """Cone SPARE deeper than the seated screw, sharing its wristward edge, and stretched toward the
    fingertip. The screw then always meets that edge first, whatever its depth."""
    u, v = lock_uv(g.name)
    v, up = v + SPARE, 0.3
    outline = lambda d, r: _stadium(g, u, v, v + RELIEF, r, g.R - d)
    deep = DEPTH + SPARE
    body = Solid.makeLoft([outline(-up, TIP_R + deep + up), outline(deep, TIP_R)], True)
    # Drawn where the tongue rests on its stop, then swung to q = 0 like the rest of the base.
    return g.turn(body, km.STOP_MARGIN)


def _screw(g, tip_z):
    u, v = lock_uv(g.name)
    r = PILOT / 2 - 0.01  # drawn at the pilot size, as the M2 screws are, so threads do not count as overlap
    h = r - TIP_R
    at = lambda z: Vector(g.s * u, g.y(v), z)
    cone = Solid.makeCone(TIP_R, r, h, at(tip_z), Vector(0, 0, 1))
    shank = Solid.makeCylinder(r, SCREW_L - h, at(tip_z + h), Vector(0, 0, 1))
    key = (cq.Workplane("XY", origin=at(tip_z + SCREW_L - 1.5).toTuple())
           .polygon(6, KEY / np.cos(np.pi / 6)).extrude(2.0).val())
    return cone.fuse(shank).clean().cut(key)


def _one(shape, label):
    solids = shape.Solids()
    if len(solids) != 1 or not solids[0].isValid():
        raise ValueError((label, len(solids)))
    return solids[0]


def base(name):
    g = geometry(name)
    old = km.build(name)["moving"]["base"]
    return _one(old.cut(_pocket(g).moved(km._loc(frame(name)))), name + " base")


def lock_bore(name):
    """Thread hole through the top plate only. Subtract from the palm."""
    g = geometry(name)
    u, v = lock_uv(name)
    return _one(g.cyl(PILOT / 2, g.R + 0.02, g.top(v) + 1.0, u, v).moved(km._loc(frame(name))), name + " bore")


def lock_screw(name, seated=False):
    g = geometry(name)
    tip = g.R - DEPTH + (0 if seated else FREE_TURNS * PITCH)
    return _one(_screw(g, tip).moved(km._loc(frame(name))), name + " screw")


def tie(key):
    """One bar, kept behind the clevis walls and out of the return-clamp bores. Add to the palm."""
    a, b = TIES[key]
    bar = rod(world(*a), world(*b), TIE_D)
    bar = bar if isinstance(bar, cq.Shape) else bar.val()
    for name, u, *_ in (a, b):
        g = geometry(name)
        w = g.half + SLIDE
        bar = bar.cut(g.box(-w, w, km.WALL_V - 0.05, 12, -15, 15).moved(km._loc(frame(name))))
        if u < 0:  # the clamp is on the inner side
            hole = g.cyl(km.KEY_D / 2 + 0.2, -g.r, 30, -g.k.arm, km.CLAMP_V)
            bar = bar.cut(hole.moved(km._loc(frame(name))))
    # The bore can leave a crumb inside the block. Keep the bar itself.
    solids = sorted(bar.Solids(), key=lambda s: s.Volume())
    return _one(solids[-1], key)


def solids():
    """name -> (shape, manifest entry without its path)"""
    out = {}
    for n in NAMES:
        out[f"{n}_base"] = base(n), {"bone": CARRIER[n], "op": "replace"}
        out[f"{n}_splay_lock"] = lock_screw(n), {"bone": 0, "op": "add"}
    for n in NAMES:
        out[f"palm_lock_bore_{n}"] = lock_bore(n), {"bone": 0, "op": "subtract", "target": "palm_10"}
    for k in TIES:
        out[f"palm_tie_{k}"] = tie(k), {"bone": 0, "op": "union", "target": "palm_10"}
    return out


def main():
    from hardware.knuckles.check import mesh_of

    for d in ("stl", "step"):
        (HERE / d).mkdir(exist_ok=True)
    parts, changes = solids(), {}
    for n in NAMES:  # the seated screws are for inspection, not part of the free-spread assembly
        parts[f"{n}_splay_lock_seated"] = lock_screw(n, True), None
    for name, (shape, entry) in parts.items():
        mesh = mesh_of(shape)
        if mesh.body_count != 1:
            raise ValueError(name)
        path = HERE / "stl" / f"{name}.stl"
        mesh.export(path)
        if entry:
            changes[name] = {**entry, "stl": f"stl/{name}.stl"}
        if entry and entry["op"] != "add":
            cq.exporters.export(cq.Workplane(obj=shape), str(HERE / "step" / f"{name}.step"))
        print(f"{name:28s} {shape.Volume():9.2f} mm3", flush=True)
    cq.exporters.export(cq.Workplane(obj=lock_screw("index")), str(HERE / "step/m3x4_cone_screw.step"))
    rows = [f"  {json.dumps(k)}: {json.dumps(v)}" for k, v in changes.items()]
    (HERE / "changes.json").write_text("{\n" + ",\n".join(rows) + "\n}\n")


if __name__ == "__main__":
    main()
