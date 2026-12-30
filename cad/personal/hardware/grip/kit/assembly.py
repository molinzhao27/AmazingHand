"""Merge the revision's changes in the hand's assembled rest frame in mm."""

import json
from collections import defaultdict
from dataclasses import dataclass
from hashlib import sha256
from itertools import pairwise
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh as tm

from ...check import Interference
from ...frames import Kinematics, interpolate, write
from ...knuckles.module import STOP_MARGIN
from ...poses import ROUTES
from ..knuckles.hand import manifold, mesh, original
from ..sim.model import CACHE, GRIP, HW, TARGET
from ..study.fit import cylinder, face_gap

HERE = Path(__file__).resolve().parent
BUILD = CACHE / "grip" / "kit"
REFERENCE = json.loads((HW / "assembly/hand_10.json").read_text())["parts"]
POSES = {
    k: {n: np.array(q, dtype=float) for n, q in v["angles_deg"].items()}
    for k, v in (
        json.loads((HW / "assembly/postures.json").read_text()) | {"bottle": TARGET}
    ).items()
}
FAMILIES = ("knuckles", "distal", "assist", "thumb", "glove", "contact_pads", "pad")
BOOLEAN_SEQUENCE = (
    ("assist", "subtract"),
    ("assist", "union"),
    ("knuckles", "union"),
    ("knuckles", "subtract"),
    ("thumb", "union"),
    ("thumb", "subtract"),
)
FLEXIBLE = {"foam", "soft"}
ADD_KIND = {
    "knuckles": "steel",
    "glove": "foam",
    "contact_pads": "foam",
    "pad": "carrier",
}


@dataclass(frozen=True)
class Change:
    family: str
    name: str
    op: str
    target: str
    source: Path
    bone: int
    kind: str


def changes(families=FAMILIES, seated=False):
    seen = set()
    for family in families:
        folder = (HW if family == "assist" else GRIP) / family
        manifest = json.loads((folder / "changes.json").read_text())
        if family == "glove" and "contact_pads" in families:
            del manifest["wrap_index"]
        if family == "contact_pads":
            manifest.update(json.loads((folder / "wrap_changes.json").read_text()))
        for name, row in manifest.items():
            if name in seen or row["op"] not in {"replace", "add", "union", "subtract"}:
                raise ValueError(name)
            seen.add(name)
            if row["op"] == "replace" and name not in REFERENCE:
                raise KeyError(name)
            source = folder / row["stl"]
            if seated and name.endswith("_splay_lock"):
                source = source.with_name(name + "_seated.stl")
            kind = (
                "foam"
                if row.get("soft", False)
                else row.get("group", ADD_KIND.get(family, "frame"))
            )
            yield Change(
                family,
                name,
                row["op"],
                row.get("target", name),
                source,
                int(row["bone"]),
                kind,
            )


def assemble(ops):
    """Cut assist clearance before adding drilled eyelets, then cut the seat through its support."""
    parts = dict(original())
    operations = defaultdict(list)
    for change in ops:
        name = change.name
        body = tm.load_mesh(change.source)
        if not body.is_volume:
            raise ValueError((name, "invalid solid"))
        if change.op == "replace":
            group, bone, _ = parts[name]
            if change.bone != bone:
                raise ValueError(name)
            parts[name] = group, bone, body
        elif change.op == "add":
            if name in parts:
                raise KeyError(name)
            parts[name] = change.kind, change.bone, body
        else:
            operations[change.target].append((change, manifold(body)))
    for target, features in operations.items():
        group, bone, m = parts[target]
        if any(c.bone != bone for c, _ in features):
            raise ValueError((target, "feature on wrong bone"))
        result = manifold(m)
        # Use the same boolean order as the native STEP builder.
        for family, op in BOOLEAN_SEQUENCE:
            tools = [(c, s) for c, s in features if c.family == family and c.op == op]
            if op == "union":
                if tools:
                    result = mf.Manifold.batch_boolean(
                        [result] + [s for _, s in tools], mf.OpType.Add
                    )
            else:
                for change, tool in tools:
                    previous = result.volume()
                    result = result - tool
                    if result.volume() > previous - 1e-4:
                        raise ValueError((change.name, "empty cut"))
        if any((c.family, c.op) not in BOOLEAN_SEQUENCE for c, _ in features):
            raise ValueError("unprocessed feature")
        if result.status() != mf.Error.NoError or len(result.decompose()) != 1:
            raise ValueError((target, "detached feature"))
        parts[target] = group, bone, mesh(result)
    return parts


def make(seated=False, families=FAMILIES):
    return assemble(list(changes(families, seated)))


def rigid_items(parts):
    return [(n, k, b, m) for n, (k, b, m) in parts.items() if k not in FLEXIBLE]


def trajectory(steps=8, locked=False):
    legs = (
        {"bottle": ("rest", "clear", "bottle")}
        if locked
        else {**ROUTES, "bottle": ("rest", "clear", "bottle")}
    )
    used = set()
    for path in legs.values():
        for first, second in pairwise(path):
            for i in range(steps + 1):
                key = (
                    first
                    if i == 0
                    else second
                    if i == steps
                    else f"{first}_{second}_{i:02d}"
                )
                if key in used:
                    continue
                used.add(key)
                yield key, interpolate(POSES[first], POSES[second], i / steps)


def transforms(hand, pose, locked):
    if not locked:
        return hand.transforms(pose)
    # Nominal 0 deg has a 0.5 degree allowance to each moulded stop. The
    # conical locks seat against the physical wall instead of virtual zero.
    q = {n: a.copy() for n, a in pose.items()}
    for n in ("index", "middle", "ring", "little"):
        if q[n][0] != 0:
            raise ValueError("cannot spread when locked")
        q[n][0] = -STOP_MARGIN
    return hand.world(q) @ hand.neutral_inv


def geometry_check(parts, steps, locked):
    hand = Kinematics()
    test = Interference(rigid_items(parts))
    for key, pose in trajectory(steps, locked):
        test.place(transforms(hand, pose, locked))
        test.rigid(key, key if key in POSES else False)
    gaps = []
    target = transforms(hand, POSES["bottle"], locked)
    frame = cylinder(TARGET["fit_parameters"])
    for name, group, bone, body in test.parts:
        placed = body.copy().apply_transform(target[bone])
        d = face_gap(placed.vertices, placed.faces, frame)
        gaps.append((round(float(d), 4), name))
    return {
        "positions": test.count["poses"],
        "solid_pairs": test.count["rigid_booleans"],
        "intersections": test.errors,
        "closest_fingers": test.closest,
        "bottle_gap_mm": sorted(gaps)[:10],
    }


def manifest(parts):
    return {
        n: {
            "group": k,
            "bone": b,
            "volume_mm3": round(float(m.volume), 4),
            "center_mm": m.center_mass,
            "solids": int(m.body_count),
        }
        for n, (k, b, m) in parts.items()
    }


def main():
    import argparse

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--steps", type=int, default=8)
    args = ap.parse_args()
    report = {
        "step_count": args.steps,
        "families": FAMILIES,
        "reference_sha256": sha256(
            (HW / "assembly" / "hand_10.step").read_bytes()
        ).hexdigest(),
    }
    for state in ("free", "locked"):
        locked = state == "locked"
        parts = make(locked)
        if not locked:
            write(BUILD / "parts.json", manifest(parts))
        result = geometry_check(parts, args.steps, locked)
        report[state] = result
        print(
            state,
            len(parts),
            result["positions"],
            result["bottle_gap_mm"][:3],
            len(result["intersections"]),
            flush=True,
        )
    write(BUILD / "geometry.json", report)
    if any(
        report[t]["intersections"] or report[t]["bottle_gap_mm"][0][0] <= 0
        for t in ("free", "locked")
    ):
        raise SystemExit("Rigid collision. See geometry.json in out/grip/kit.")


if __name__ == "__main__":
    main()
