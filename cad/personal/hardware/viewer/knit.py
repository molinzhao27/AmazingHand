"""Re-use the single-colour knitting coordinates of the approved hand."""

import numpy as np
from textile.prepare import pattern, CUFF, knit
from surface import Skin
from rig import HERE, Hand
from ..frames import BUILD


def main():
    h = Hand()
    skin = Skin.read(h, HERE / "out/slim.npz")
    flat = skin.mesh.vertices
    c = pattern(h, flat, skin.weights)
    az = np.arctan2(flat[:, 2], flat[:, 0] * 0.50)
    data = {
        k: c[k]
        for k in ("thumb", "hand_back", "hand_front", "thumb_back", "thumb_front")
    }
    data.update(height_y=c["y"], cuff=CUFF - c["y"], rib=az * 92 / (2 * np.pi))
    data.update({"uv_" + k: q for k, q in c["uv"].items()})
    (BUILD / "viewer").mkdir(parents=True, exist_ok=True)
    np.savez(BUILD / "viewer/knit.npz", **{k: q.astype("f4") for k, q in data.items()})
    knit(BUILD / "viewer")


if __name__ == "__main__":
    main()
