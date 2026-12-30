"""Mass, centre and inertia of the real CAD links. Writes links.json (about 10 s).

Rerun only if ../../mechanism.py or ../../digits/digit.py changes; model.py stops
if the stored sizes no longer match. Values are per unit density, straight digit
frame of digit.py (MCP pivot at the origin, +Y distal), solid volume, mm.
"""

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[1]), str(HERE.parents[1] / "digits")]


def solid(shape):
    import trimesh

    v, f = shape.tessellate(0.02, 0.1)
    m = trimesh.Trimesh([p.toTuple() for p in v], f, process=False)
    p = m.mass_properties
    exact = shape.Volume()
    if abs(p.volume / exact - 1) > 0.005:
        raise ValueError(f"mesh volume {p.volume:.1f} against CAD {exact:.1f} mm3")
    return dict(
        volume_mm3=round(exact, 2),
        centre_mm=np.round(p.center_mass, 4).tolist(),
        inertia_mm5=np.round(p.inertia, 1).tolist(),
    )


if __name__ == "__main__":
    from digits import digit
    from mechanism import dimensions

    out = {}
    for n, d in dimensions().items():
        parts = digit.build_digit(*d.parameters())
        out[n] = dict(
            lengths_mm=d.lengths,
            widths_mm=d.widths,
            parts={k: solid(s) for k, s in parts.items()},
        )
        print(n, {k: v["volume_mm3"] for k, v in out[n]["parts"].items()}, flush=True)
    text = json.dumps(out, indent=1)
    # Keep vectors on one line.
    import re

    text = re.sub(r"\[[^\[\]]*\]", lambda m: " ".join(m.group().split()), text)
    (HERE / "links.json").write_text(text + "\n")
