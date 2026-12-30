"""Read the integrated hand STEP and place moving mass in straight digit frames.

Units before density: mm, mm3 and mm5. Use the slice mass of links and bases
to estimate group-specific effective densities, uniform within each part.
Steel pins and screw envelopes use their own density in model.py.
"""

import json
import sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[1]), str(HERE.parents[1] / "digits")]


def main():
    import cadquery as cq
    import trimesh as tm
    from hardware.frames import Kinematics, CARRIER, LINKS, ASM, ROOT, write

    h = Kinematics()
    items = json.loads((ASM / "hand_10.json").read_text())["parts"]
    bodies = cq.importers.importStep(str(ASM / "hand_10.step")).solids().vals()
    plates = json.loads((ROOT / "printing/report.json").read_text())["plates"]
    densities = {
        k: plates[plate]["part_grams"]
        * 1e6
        / sum(v["volume_mm3"] for v in items.values() if v["group"] == k)
        for k, plate in [("carrier", "carriers"), ("link", "links")]
    }
    out = {
        n: dict(lengths_mm=d.lengths, widths_mm=d.widths, parts={})
        for n, d in h.specs.items()
    }
    for (name, info), shape in zip(items.items(), bodies, strict=True):
        volume = shape.Volume(1.0e-7)
        if (
            abs(volume - info["volume_mm3"]) > 0.01
            or np.linalg.norm(np.array(shape.Center().toTuple()) - info["center_mm"])
            > 0.001
        ):
            raise ValueError("STEP order or metadata mismatch for " + name)
        b = info["bone"]
        if not b:
            continue
        n, key = name.split("_", 1)
        d = h.specs[n]
        if b == CARRIER[n]:
            group = 0
            inverse = np.linalg.inv(d.frame)
        else:
            group = 1 + LINKS[n].index(b)
            inverse = h.neutral_inv[b].copy()
            inverse[1, 3] += sum(d.lengths[: group - 1])
        v, f = shape.tessellate(0.012, 0.09)
        m = tm.Trimesh([p.toTuple() for p in v], f, process=False).apply_transform(
            inverse
        )
        props = m.mass_properties
        if abs(props.volume / volume - 1) > 0.005:
            raise ValueError(f"Bad tessellation for {name}")
        data = dict(
            group=group,
            density_kg_m3=round(densities.get(info["group"], 7850.0), 4),
            is_metal=info["group"] in ("pin", "steel"),
            volume_mm3=round(volume, 5),
            centre_mm=props.center_mass.round(6),
            inertia_mm5=(props.inertia * volume / props.volume).round(5),
        )
        out[n]["parts"][key] = data
    write(HERE / "links.json", out)
    print("Effective printed densities kg/m^3", densities)
    print(
        "Moving mass by digit g",
        {
            n: round(
                sum(
                    p["volume_mm3"] * p["density_kg_m3"] * 1.0e-6
                    for p in d["parts"].values()
                ),
                3,
            )
            for n, d in out.items()
        },
    )


if __name__ == "__main__":
    main()
