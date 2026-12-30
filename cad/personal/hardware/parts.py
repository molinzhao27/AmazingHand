"""Join the moving bases, the photographed digit cores, the wrist and the open frame.

The files produced by prepare() are an intermediate build cache only. They include
the sampled tendon path for each guide as the corresponding joint turns.
"""

import json
from dataclasses import dataclass

import cadquery as cq
import numpy as np

from digits import digit
from mechanism import dimensions
from palm import loc
from rig import HERE, NAMES

from .frames import BUILD, CARRIER, LINKS, write

CACHE = BUILD / "parts"
KINDS = ("fixed", "moving", "static_parts", "metal", "static_metal")
COLORS = {
    "frame": "2c494d",
    "carrier": "64817f",
    "link": "e2e3df",
    "steel": "a8b6ba",
    "pin": "85979b",
    "wrist": "343e43",
    "flex": "cd8841",
    "side": "479890",
    "return": "a1759e",
}


@dataclass
class Part:
    name: str
    shape: cq.Shape
    kind: str
    bone: int = 0
    reuse: str = ""

    def mesh(self):
        from build_hand import Part as Export

        return Export(self.name, self.kind, self.shape, self.bone).mesh()


def fixed_xyz(value):
    return np.array(
        value.toTuple() if isinstance(value, cq.Vector) else value, dtype=float
    )


def cache_module(n, mod):
    """Keep geometry and kinematics together. Check that tendon paths
    actually begin where the hand frame joins each moving assembly.
    """
    a = {k: fixed_xyz(mod[k]) for k in ("axis", "pivot", "root", "limits")}
    low, high = a["limits"]
    if not low <= 0 < high or high > 90:
        raise ValueError((n, a["limits"]))
    a["entry"] = {k: fixed_xyz(mod["entry"][k]) for k in ("flex", "side")}
    a["parts"] = {}
    for kind in KINDS:
        items = {kind: mod[kind]} if kind == "fixed" else mod[kind]
        for key, shape in items.items():
            name = f"{n}_{key}"
            if name in a["parts"] or not name.replace("_", "").isalnum():
                raise ValueError((n, key))
            if isinstance(shape, cq.Workplane):
                shape = shape.val()
            if not shape.isValid() or not shape.Solids():
                raise ValueError(f"{name} failed BREP check")
            a["parts"][name] = kind
            shape.exportBrep(str(CACHE / f"{name}.brep"))
    a["paths"] = []
    a["pull_mm"] = []

    def measure(q):
        paths = mod["paths"](float(q))
        lengths = {}
        for k in ("flex", "side"):
            line = np.array([fixed_xyz(p) for p in paths[k]])
            if len(line) < 2 or line.shape[1] != 3 or not np.isfinite(line).all():
                raise ValueError((n, k, q, line))
            if np.linalg.norm(line[0] - a["entry"][k]) > 0.02:
                raise ValueError((n, "guide entry differs", k, line[0], a["entry"][k]))
            lengths[k] = float(np.linalg.norm(np.diff(line, axis=0), axis=1).sum())
        return paths, lengths

    _, rest = measure(0.0)
    for q in np.unique(
        np.r_[
            0.0, np.linspace(low, high, max(21, 1 + int(np.ceil((high - low) * 1.5))))
        ]
    ):
        paths, lengths = measure(q)
        a["pull_mm"].append(
            [float(q), rest["side"] - lengths["side"], rest["flex"] - lengths["flex"]]
        )
        a["paths"].append(
            {k: [fixed_xyz(p) for p in paths[k]] for k in ("flex", "side")}
        )
    write(CACHE / f"{n}.json", a)
    print(
        n,
        "joint range",
        low,
        high,
        "side and bend travel change, mm",
        np.round(a["pull_mm"][-1][1:], 3),
        flush=True,
    )


def prepare(names=NAMES):
    CACHE.mkdir(parents=True, exist_ok=True)
    for n in names:
        if n == "thumb":
            from .thumb.module import build
        else:
            from .knuckles.module import build
        cache_module(n, build(n))


def load_interfaces(names=NAMES):
    return {n: json.loads((CACHE / f"{n}.json").read_text()) for n in names}


def module_parts(interfaces):
    for n, data in interfaces.items():
        for name, kind in data["parts"].items():
            shape = cq.Shape.importBrep(str(CACHE / f"{name}.brep"))
            if len(shape.Solids()) == 1:
                shape = shape.Solids()[0]
            bone = CARRIER[n] if kind in {"metal", "moving"} else 0
            label = (
                "steel"
                if "metal" in kind
                else "carrier"
                if kind != "fixed"
                else "frame"
            )
            reuse = "assembly/stl" if name == "thumb_base" else ""
            yield Part(name, shape, label, bone, reuse)


def link_clamps(n, d):
    """M2x4 elastic clamps at the pilot diameter. The tip penetrates the
    nominal elastic path, as required for a clamp. Threads are omitted.
    """
    sign = -1 if n in ("index", "middle", "thumb") else 1
    dims = digit.Dims(d.lengths, d.widths)
    from rig import rx, transform

    current = d.frame
    for j, bone in enumerate(LINKS[n]):
        current = current @ transform(rx(-d.rest[j]))
        y, z = digit._clamp(dims, j)
        screw = cq.Solid.makeCylinder(0.78, 4.0, (0, 0, 0), (0, 0, 1))
        key = (
            cq.Workplane("XY", origin=(0, 0, 3.0))
            .polygon(6, 0.9 / np.cos(np.pi / 6))
            .extrude(1.1)
            .val()
        )
        shape = screw.cut(key).Solids()[0].rotate((0, 0, 0), (0, 1, 0), 90 * sign)
        place = current @ transform(t=(0.22 * sign, y - dims.piv[j], z))
        yield Part(f"{n}_link_clamp{j}", shape.moved(loc(place)), "steel", bone)
        current = current @ transform(t=(0, d.lengths[j], 0))


def reused_parts():
    for n, d in dimensions().items():
        yield from link_clamps(n, d)
        links = digit.names(len(d.lengths))
        keys = (*links, *(f"pin{i}" for i in range(len(links))))
        parts = {}
        for k in keys:
            path = HERE / "out/solids" / f"{n}_{k}.brep"
            if not path.exists():
                raise RuntimeError(
                    "Build the original digit solids with python build_hand.py first"
                )
            parts[k] = cq.Shape.importBrep(str(path)).Solids()[0]
        posed = digit.pose_digit(parts, d.lengths, d.rest)
        for k, shape in posed.items():
            label = f"{n}_{k}"
            pin = k.startswith("pin")
            bone = (
                ([CARRIER[n], *LINKS[n]][int(k[-1])])
                if pin
                else LINKS[n][links.index(k)]
            )
            yield Part(
                label,
                shape.moved(loc(d.frame)),
                "pin" if pin else "link",
                bone,
                "" if pin else "assembly/stl",
            )


if __name__ == "__main__":
    import sys

    prepare(sys.argv[1:] or NAMES)
