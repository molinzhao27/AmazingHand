"""The current hand with changes.json here, and optionally the assist lines, applied. Reads the build cache only.

HAND_OUT names the cache when it is not cad/personal/out. ASSIST names the folder of hardware/assist
when it is not in this checkout. Without it the checks run on the hand without assist lines.
"""

import json
import os
from functools import lru_cache
from pathlib import Path

import manifold3d as mf
import trimesh as tm

from hardware.grip.knuckles import hand as old
from hardware.grip.knuckles.hand import OUT, PERSONAL, cached, manifold, mesh, original, target_pose  # noqa: F401

HERE = Path(__file__).resolve().parent
ASSIST = Path(os.environ.get("ASSIST", PERSONAL / "hardware/assist"))
STEEL = ("_strut_pin", "_screw")


def manifest(folder):
    path = folder / "changes.json"
    return [(n, c, folder / c["stl"]) for n, c in json.loads(path.read_text()).items()] if path.exists() else []


@lru_cache(maxsize=None)
def modified(assist=True):
    out = dict(original())
    ops = {"union": {}, "subtract": {}}
    for name, c, path in manifest(HERE) + (manifest(ASSIST) if assist else []):
        m = tm.load_mesh(path)
        if not m.is_volume:
            raise ValueError(f"{name} is not watertight")
        if c["op"] == "replace":
            group, bone, _ = out[name]
            if bone != c["bone"]:
                raise ValueError(f"{name} bone")
            out[name] = group, bone, m
        elif c["op"] == "add":
            if name in out:
                raise ValueError(f"{name} already exists")
            out[name] = "steel" if name.endswith(STEEL) else "carrier", c["bone"], m
        else:
            ops[c["op"]].setdefault(c["target"], []).append(manifold(m))
    for target in sorted({*ops["union"], *ops["subtract"]}):
        group, bone, m = out[target]
        s = mf.Manifold.batch_boolean([manifold(m), *ops["union"].get(target, [])], mf.OpType.Add)
        for cut in ops["subtract"].get(target, []):
            s = s - cut
        out[target] = group, bone, mesh(s)
    return out
