"""Build the measured open hand in the wrist frame. Millimetres unless noted."""

import argparse
from collections import Counter
import json
import sys
from dataclasses import dataclass

import cadquery as cq
import numpy as np
import trimesh as tm

from rig import HERE, Hand
from mechanism import dimensions
from digits import digit
from palm import skeleton, loc, bolt_set, span, socket_dims, rod

sys.path.insert(0, str(HERE / "digits"))
from digits.build_bench import on_bed, write_stl

OUT = HERE / "out"
PRODUCT = HERE / "assembly"
PRINT = PRODUCT / "stl"
COLORS = {
    "link": "d2d7d4",
    "base": "485456",
    "palm": "304044",
    "wrist": "425457",
    "pin": "b4a482",
    "M2": "899397",
    "line": "d08b40",
}


@dataclass
class Part:
    name: str
    kind: str
    shape: cq.Shape
    bone: int = 0

    def mesh(self, angle=0.1):
        vs, fs = self.shape.tessellate(0.02, angle)
        xyz = np.array([v.toTuple() for v in vs])
        for digits in (7, 6, 5, 4):
            m = tm.Trimesh(xyz, fs, process=False)
            m.merge_vertices(digits_vertex=digits)
            m.update_faces(m.nondegenerate_faces())
            m.remove_unreferenced_vertices()
            if m.is_volume:
                return m
        raise ValueError(f"{self.name} has a mesh error")


def rigid(hand, cache=False):
    specs = dimensions(hand)
    cache_dir = OUT / "solids"
    cache_dir.mkdir(exist_ok=True, parents=True)

    def stored(name, fn):
        path = str(cache_dir / f"{name}.brep")
        if cache:
            return cq.Shape.importBrep(path).Solids()[0]
        s = fn()
        s.exportBrep(path)
        return s

    s = stored("palm", lambda: skeleton(specs))
    yield Part("open_palm", "palm", s)
    for i, w in enumerate(
        cq.importers.importStep(str(HERE / "wrist/step/wrist_adapter_hand_frame.step"))
        .solids()
        .vals()
    ):
        yield Part("wrist_" + str(i), "wrist", w)
    for i, (n, d) in enumerate(specs.items()):
        print("Fitting", n, flush=True)
        # Press the pivot pins with the module off the palm. Set the
        # elastic clamps before the sockets block sideways access.
        keys = [
            "base",
            *digit.names(len(d.lengths)),
            *(f"pin{j}" for j in range(len(d.lengths))),
        ]
        built = (
            {}
            if cache
            else digit.build_digit(
                *d.parameters(),
                screw_side=-1 if n in ("thumb", "index", "middle") else 1,
            )
        )
        parts = {k: stored(n + "_" + k, lambda: built[k]) for k in keys}
        for k, v in digit.pose_digit(parts, d.lengths, d.rest).items():
            pin = k.startswith("pin")
            segment = int(k[-1]) if pin else keys.index(k)
            idx = 3 * i + int(i == 4) + segment if segment else 0
            yield Part(
                n + "_" + k,
                "pin" if pin else "base" if k == "base" else "link",
                v.moved(loc(d.frame)),
                idx,
            )
        for k, v in bolt_set(d).items():
            yield Part(n + "_" + k, "M2", v)
        path = span(d)
        for j, (a, b) in enumerate(zip(path, path[1:])):
            yield Part(f"{n}_span_{j}", "line", rod(a, b, 0.65))


def parts_report(specs, parts):
    pins, bolts = Counter(), Counter()
    report = {}
    for n, d in specs.items():
        dims = digit.Dims(d.lengths, d.widths)
        length = socket_dims(d)[3]
        pins.update(dims.pin_len)
        bolts[length] += 2
        flex = digit.tendon_report(*d.parameters())
        travel = sum(
            digit.flexor_at(dims, i, a)[0] - digit.flexor_at(dims, i, b)[0]
            for i, (a, b) in enumerate(zip(d.rest, d.curl))
        )
        report[n] = dict(
            socket_pitch_deg=d.seat_deg,
            lengths_mm=d.lengths,
            width_inputs_mm=d.widths,
            rest_deg=d.rest,
            curl_deg=d.curl,
            base_transform_mm=d.frame.round(7).tolist(),
            span_mm=span(d).round(3).tolist(),
            pin_lengths_mm=dims.pin_len,
            M2_length_mm=length,
            pull_rest_to_curl_mm=round(travel, 2),
            tendon_model_at_2N=flex,
        )
    return dict(
        description="Kinematic prototype. STEP includes pins and socket fasteners. Cable spans are in the viewer. Elastic clamps, cord, wrist fasteners and drive hardware are not modeled.",
        pin_diameter_mm=2,
        pin_counts_by_length_mm=dict(sorted(pins.items())),
        M2_counts_by_length_mm=dict(sorted(bolts.items())),
        M2_plain_nuts=sum(bolts.values()),
        M2x4_elastic_set_screws=sum(pins.values()),
        wrist_hardware=dict(
            M3x10_button_head=8,
            M3x25_reused_from_claw=4,
            M3_plain_nuts=4,
        ),
        lines=dict(
            flexors=len(specs),
            braid_diameter_mm=0.5,
            elastic_returns=len(specs),
            trial_elastic_diameter_mm=1.0,
            note="Measure with the fingers assembled. Leave tails for knots, routing and preload. Travel is not cut length.",
        ),
        print_solid_cm3=round(
            sum(p.shape.Volume() for p in parts if p.kind in ("base", "link", "palm"))
            / 1000,
            2,
        ),
        digits=report,
    )


def export_solids(parts, specs):
    asm = cq.Assembly(name="Right_hand")
    paths = {}
    for p in parts:
        if p.kind != "line":
            shape = digit.step_link(p.shape) if p.kind == "link" else p.shape
            asm.add(shape, name=p.name, color=cq.Color("#" + COLORS[p.kind]))
        if p.kind == "palm":
            shape = p.shape.rotate((0, 0, 0), (1, 0, 0), 90)
        elif p.kind in ("base", "link"):
            n, k = p.name.split("_")
            d = specs[n]
            raw = cq.Shape.importBrep(str(OUT / f"solids/{p.name}.brep")).Solids()[0]
            shape = on_bed(digit.Dims(d.lengths, d.widths), k, raw)
        else:
            continue
        mesh = write_stl(shape, PRINT / f"{p.name}.stl")
        if not mesh.is_volume or mesh.bounds[0, 2] < -0.005:
            raise ValueError(f"{p.name} print orientation")
        paths[p.name] = mesh.extents.round(2).tolist()
    path = OUT / "right_hand.step"
    asm.export(str(path))
    originals = [p for p in parts if p.kind != "line"]
    readback = cq.importers.importStep(str(path)).solids().vals()
    if len(readback) != len(originals):
        raise ValueError("Missing parts in the STEP file")
    errors = []
    for original, reloaded in zip(originals, readback):
        dv = abs(original.shape.Volume(1e-7) - reloaded.Volume(1e-7))
        dc = (original.shape.Center() - reloaded.Center()).Length
        if not reloaded.isValid() or dv > 0.01 or dc > 0.001:
            raise ValueError(
                f"{original.name} failed STEP round trip ({dv} mm3, {dc} mm)"
            )
        errors.append(dv)
    print(
        "STEP readback", len(readback), "valid solids, maximum ΔV", max(errors), "mm³"
    )
    path.replace(PRODUCT / path.name)
    return paths


def cache_meshes(parts):
    dest = OUT / "parts"
    dest.mkdir(exist_ok=True, parents=True)
    meta = {}
    for p in parts:
        mesh = p.mesh()
        mesh.export(dest / (p.name + ".ply"))
        meta[p.name] = dict(bone=p.bone, kind=p.kind, color=COLORS[p.kind])
    (dest / "labels.json").write_text(json.dumps(meta, indent=2) + "\n")


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument(
        "--reuse", action="store_true", help="Use the cached local BREP parts"
    )
    a.add_argument(
        "--check-only", action="store_true", help="Only export meshes for validation"
    )
    args = a.parse_args()
    PRINT.mkdir(parents=True, exist_ok=True)
    h = Hand()
    specs = dimensions(h)
    parts = list(rigid(h, args.reuse))
    report = parts_report(specs, parts)
    print(
        "Parts",
        len(parts),
        report["pin_counts_by_length_mm"],
        report["print_solid_cm3"],
        "cc",
        flush=True,
    )
    cache_meshes(parts)
    if not args.check_only:
        report["print_extents_mm"] = export_solids(parts, specs)
        (PRODUCT / "hardware.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
