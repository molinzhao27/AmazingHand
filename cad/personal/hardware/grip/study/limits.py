"""Diagnose the small negative clearances at the middle finger extension stop."""

import json
import mujoco as mj
import numpy as np
from check_assembly import solid
from ..kit.routing import route
from ..kit.assembly import make
from ..sim.model import BASE
from ...frames import write
from .contact import HERE, FITS


def main():
    h = route.kin()
    parts = make(True)
    pieces = [
        (parts[n][1], solid(parts[n][2])) for n in ("middle_middle", "middle_distal")
    ]
    model = mj.MjModel.from_xml_path(str(BASE))
    lower = np.rad2deg(model.jnt_range[7, 0])
    orig = {k: np.asarray(v) for k, v in FITS[0]["angles_deg"].items()}

    def volume(angle):
        p = {k: q.copy() for k, q in orig.items()}
        p["middle"][-1] = angle
        frames = h.world(p) @ h.neutral_inv
        a, b = [s.transform(frames[i][:3]) for i, s in pieces]
        return float(max(0.0, (a ^ b).volume()))

    rows = {}
    for source in ["hanger_replay", "saddle/replay"]:
        for k, row in json.loads((HERE / (source + ".json")).read_text()).items():
            limit = min(q["middle"][-1] for q in row["angles_deg"].values())
            rows[source + " " + k] = {
                "minimum_deg": limit,
                "overtravel_deg": max(0.0, lower - limit),
                "as_simulated_mm3": volume(limit),
                "clipped_mm3": volume(max(lower, limit)),
            }
    out = dict(
        joint=model.joint(7).name,
        lower_deg=lower,
        at_stop_mm3=volume(lower),
        scan=[
            dict(deg=lower + x, volume_mm3=volume(lower + x))
            for x in (-0.1, -0.01, -0.005, 0.0, 0.005, 0.01, 0.1)
        ],
        replays=rows,
    )
    print(out)
    write(HERE / "limits.json", out)


if __name__ == "__main__":
    main()
