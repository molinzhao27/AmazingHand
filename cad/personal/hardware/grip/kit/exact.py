"""Rebuild the assembled mechanical STEP, preserving holes through the round guide lips.

Use the baseline's checked STEP for unchanged parts and the unsplit heel BREP for
boolean work. Only the final outer support is split at its meridian for export.
The soft cut patterns are separate. Lengths in mm, in the assembled resting hand.
"""

import json
from collections import defaultdict

import cadquery as cq
import numpy as np

from digits import digit
from hardware.assist import cad
from hardware.assist.geometry import Assist
from hardware.build import step_palm
from hardware.frames import write
from hardware.parts import COLORS, finger_parts

from ..distal import cad as tip
from ..knuckles import design as knuckle
from ..sim.model import CACHE, GRIP, HW
from ..thumb import seat
from .assembly import (
    BOOLEAN_SEQUENCE,
    BUILD,
    HERE,
    REFERENCE,
    changes,
    make,
    rigid_items,
)


def shapes(filename):
    return cq.importers.importStep(str(filename)).solids().vals()


def one(shape, name):
    parts = shape.Solids()
    if len(parts) != 1 or not parts[0].isValid():
        raise ValueError((name, len(parts), "invalid shape"))
    return parts[0]


def exact_solids():
    reference = shapes(HW / "assembly/hand_10.step")
    bodies = dict(zip(REFERENCE, reference, strict=True))
    for n, body in bodies.items():
        if abs(body.Volume(1.0e-7) - REFERENCE[n]["volume_mm3"]) > max(
            0.12, body.Volume() * 0.003
        ):
            raise ValueError(
                (n, "reference mismatch", body.Volume(), REFERENCE[n]["volume_mm3"])
            )
    # Translating an already translated STEP can fill a near-tangent tunnel.
    # Rebuild all swept link mouths directly from the original parametric solids.
    for p in finger_parts():
        if p.kind == "link":
            bodies[p.name] = digit.step_link(p.shape)
    print("Reference assembly", len(bodies), flush=True)
    distal = json.loads((GRIP / "distal/changes.json").read_text())
    features = {
        **{n: row[-1] for n, row in cad.build(Assist()).items()},
        **seat.parts(),
        **{n: v[0] for n, v in knuckle.solids().items()},
        **{
            name: digit.step_link(tip.at_rest(n, tip.link(n)).shape)
            for name in distal
            if (n := name.split("_")[0])
        },
        "palm_core": one(shapes(GRIP / "pad/step/palm_core.step")[0], "palm_core"),
    }
    palm = cq.Shape.importBrep(str(CACHE / "hardware/parts/palm_10.brep"))
    palm = one(palm, "palm_10")
    operations = defaultdict(list)
    for ch in changes():
        if ch.kind in ("foam", "soft"):
            continue
        shape = features[ch.name]
        if ch.op in ("add", "replace"):
            if ch.family == "assist" and ch.op == "replace":
                shape = digit.step_link(shape)
            bodies[ch.name] = one(shape, ch.name)
        else:
            if ch.target != "palm_10":
                raise ValueError(ch.target)
            operations[(ch.family, ch.op)].append(shape)
    for family, op in BOOLEAN_SEQUENCE:
        tools = operations.pop((family, op))
        before = palm.Volume(1e-7)
        combined = palm.cut(*tools) if op == "subtract" else palm.fuse(*tools)
        palm = one(combined, (family, op))
        print(family, op, len(tools), round(palm.Volume(1e-7) - before, 3), flush=True)
    assert not operations
    bodies["palm_10"] = step_palm(palm)
    return bodies


def export(target):
    bodies = exact_solids()
    merged = rigid_items(make())
    assert {n for n, *_ in merged} == set(bodies)
    assembly = cq.Assembly(name="Right_hand_14")
    max_delta = 0
    for n, group, _, surface in merged:
        solid = bodies[n]
        volume = solid.Volume(1e-7)
        delta = abs(volume - surface.volume) / volume
        separation = np.linalg.norm(
            np.array(solid.Center().toTuple()) - surface.center_mass
        )
        if delta > 0.004 or separation > 0.04:
            raise ValueError((n, volume, surface.volume, delta, separation))
        max_delta = max(max_delta, float(delta))
        assembly.add(solid, name=n, color=cq.Color("#" + COLORS[group]))
    print("Writing", len(bodies), "rigid parts.", flush=True)
    assembly.export(str(target))
    reloaded = shapes(target)
    dv, dc = [], []
    for name, s in zip([n for n, *_ in merged], reloaded, strict=True):
        shape = bodies[name]
        dv.append(abs(s.Volume(1.0e-7) - shape.Volume(1.0e-7)))
        dc.append((shape.Center() - s.Center()).Length)
        if not s.isValid() or dv[-1] > 0.02 or dc[-1] > 0.001:
            raise ValueError((name, s.isValid(), dv[-1], dc[-1]))
    report = {
        "rigid_solids": len(reloaded),
        "frame": "rest, splay free",
        "max_delta_mm3": max(dv),
        "max_center_error_mm": max(dc),
        "max_relative_difference_to_mesh": max_delta,
    }
    print(report)
    return report


def main():
    BUILD.mkdir(parents=True, exist_ok=True)
    target = BUILD / "right_hand_14.step"
    results = export(target)
    target.replace(HERE / target.name)
    write(HERE / "step.json", results)


if __name__ == "__main__":
    main()
