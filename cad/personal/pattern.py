"""Refresh glove fit inputs from the personalized slim envelope and preserve swatch choices."""

import json
import numpy as np
from rig import Hand, HERE, NAMES
from surface import Skin


def main():
    h = Hand()
    s = Skin.read(h, HERE / "out/slim.npz")
    path = HERE / "glove/hand_input.json"
    g = json.loads(path.read_text())
    g["_status"] = (
        "First toile. Sized from the slim outer envelope in mm. Check fit with the chosen fabric before cutting a final pair of panels."
    )
    g["hand"].update(
        hand_length=round(s.mesh.extents[1], 1),
        palm_width_mcp=round(92 * h.scale / 1.0517, 1),
        palm_depth_mcp=round(33 * h.scale / 1.0517, 1),
        wrist_width=round(66 * h.scale, 1),
        wrist_depth=round(31 * h.scale, 1),
        cuff_end_width=63,
        cuff_end_depth=33,
    )
    # First uninterrupted cross section near each web, in the spread mesh.
    for i, n in enumerate(NAMES[:4]):
        web = h.scale * ([103, 103, 100, 93][i])
        start = (web - h.roots[n][1]) / np.cos(np.deg2rad(h.poses["spread"][n][0]))
        l = h.lengths[n]
        dia = np.mean(h.widths[n][:2])
        g["fingers"][n] = dict(
            exposed_length=round(float(sum(l) - start), 1),
            diameter=round(float(dia), 1),
            root_y=round(web, 1),
            pip_from_web=round(float(l[0] - start), 1),
            dip_from_web=round(float(l[:2].sum() - start), 1),
        )
    g["thumb"].update(
        exposed_length=round(float(sum(h.lengths["thumb"][1:])), 1),
        diameter=round(float(h.widths["thumb"][2] - 1.5 * h.scale), 1),
        tip_diameter_ratio=0.99,
        thenar_base_diameter=round(24 * h.scale, 1),
        base_center_y=round(45 * h.scale, 1),
        base_center_from_radial_edge=round(25 * h.scale, 1),
        splay_deg=abs(h.poses["rest"]["thumb"][0]),
        lift_deg=round(np.degrees(np.arcsin(-h.frames("rest")[4, 1, 2, 1]))),
    )
    g["rest_pose"].update(
        pip_deg=round(np.mean([h.poses["rest"][n][3] for n in NAMES[:4]])),
        dip_deg=round(np.mean([h.poses["rest"][n][4] for n in NAMES[:4]])),
    )
    g["max_flex"] = {
        k: max(h.poses["curl"][n][i] for n in NAMES[:4])
        for k, i in zip(("mcp_deg", "pip_deg", "dip_deg"), (2, 3, 4))
    }
    g["cuff"].update(length_past_wrist=8, opening_top_y=68)
    path.write_text(json.dumps(g, indent=2) + "\n")


if __name__ == "__main__":
    main()
