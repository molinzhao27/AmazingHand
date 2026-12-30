"""Package the personalized hand, and optionally install its static Deskworld page.

Run after build_hand.py and drape.py. Usage: python viewer/build.py [TALON DESKWORLD_WEB]
"""

from collections import defaultdict
import json
from pathlib import Path
import sys

import numpy as np
import trimesh as tm
import mujoco

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
from components import Components
from surface import Skin
from drape import Cover

MODELS = ROOT / "models"
OUT = ROOT / "out"
PACK = OUT / "web"
N = 12


def surface_poses(hand):
    skin = Skin.read(hand, OUT / "slim.npz")
    cover = Cover(skin)
    return dict(
        rest=cover.at(0),
        relaxed=skin.at("relaxed"),
        spread=skin.at("spread"),
        easy=skin.at("easy"),
        **{f"close{i}": cover.at(i / N) for i in range(1, N + 1)},
    )


def color(m, html, metal=0.0, rough=0.56):
    m.visual = tm.visual.TextureVisuals(
        material=tm.visual.material.PBRMaterial(
            baseColorFactor=[*bytes.fromhex(html), 255],
            metallicFactor=metal,
            roughnessFactor=rough,
        )
    )
    return m


def save_models(parts, poses):
    MODELS.mkdir(exist_ok=True)
    for k, n in [("rest", "rest"), ("spread", "spread"), ("close12", "curl")]:
        m = poses[k].copy()
        m.export(MODELS / (n + ".stl"))
        color(m.apply_scale(0.001), "eeeee9", rough=0.87)
        m.export(MODELS / (n + ".glb"), include_normals=True)
    assembly = tm.Scene()
    for n, m in parts.meshes.items():
        mi = parts.meta[n]
        sharp = tm.graph.smooth_shade(m, angle=0.59).apply_scale(0.001)
        metal = mi["kind"] in ("pin", "M2")
        color(sharp, mi["color"], 0.74 if metal else 0, 0.32 if metal else 0.52)
        assembly.add_geometry(sharp, geom_name=n, node_name=n)
    assembly.export(MODELS / "mechanism.glb", include_normals=True)
    free = tm.load_scene(MODELS / "mechanism.glb", process=False)
    if len(free.geometry) != len(parts.meshes):
        raise ValueError("Incomplete GLB")
    for file in MODELS.glob("*.stl"):
        stl = tm.load_mesh(file)
        glb = tm.load_scene(file.with_suffix(".glb")).to_geometry()
        assert stl.is_volume and np.allclose(
            stl.extents, glb.extents * 1000, atol=0.002
        )
        print(file.name, stl.extents.round(2))


def matrix(body):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = body.xmat.reshape(3, 3), body.xpos
    return t


def pack(talon, web, parts, poses):
    arm = mujoco.MjModel.from_xml_path(str(talon / "sim/deskarm.xml"))
    data = mujoco.MjData(arm)
    data.qpos[:6] = np.deg2rad([-14, 77, -80, -50, 0, 0])
    mujoco.mj_forward(arm, data)
    grouped = defaultdict(list)
    for item in json.loads((talon / "sim/parts.json").read_text()):
        body = item["body"]
        if body == "hook" or (
            body == "hand" and not item["name"].startswith(("12_", "23_", "29_", "J5_"))
        ):
            continue
        m = tm.load_mesh(talon / item["file"]).apply_transform(item["pose"])
        if len(m.faces) > 6200:
            m = m.simplify_quadric_decimation(
                face_count=min(14500, max(4500, len(m.faces) // 9))
            )
        m.apply_scale(0.001).apply_transform(matrix(data.body(body)))
        slot = {"base": "base", "hand": "roll"}.get(body, "arm")
        grouped[(slot, item["color"], 0, "arm")].append(m)
    for n, m in parts.meshes.items():
        mi = parts.meta[n]
        if len(m.faces) > 7200 and mi["kind"] != "palm":
            m = m.simplify_quadric_decimation(face_count=7100)
        grouped[
            (
                "mount" if mi["kind"] == "wrist" else "hand",
                mi["color"],
                mi["bone"],
                mi["kind"],
            )
        ].append(m.copy().apply_scale(0.001))
    T = np.array(
        json.loads((ROOT / "wrist/transform.json").read_text())[
            "T_talon_hand_from_personal_hand"
        ]
    )
    T[:3, 3] *= 0.001
    mounted = matrix(data.body("hand")) @ T

    def mat(m):
        return m.T.ravel().round(9).tolist()

    def bones(u):
        mats = parts.transforms(("rest", "curl", u))
        mats[:, :3, 3] *= 0.001
        return [mat(m) for m in mats]

    spec = dict(
        pivot=data.joint("roll").xanchor.tolist(),
        axis=data.joint("roll").xaxis.tolist(),
        wrist=mat(mounted),
        groups=[],
        frames=[bones(f / N) for f in range(N + 1)],
        steps=N,
        names=list(poses),
        angles={p: parts.hand.poses[p] for p in ["rest", "curl"]},
    )
    PACK.mkdir(exist_ok=True)
    with (PACK / "personal.bin").open("wb") as file:

        def emit(a, kind="<f4"):
            offset = file.tell()
            file.write(np.array(a, dtype=kind).tobytes())
            return [offset, a.size]

        for (slot, hexcode, bone, kind), meshes in grouped.items():
            m = tm.util.concatenate(meshes)
            spec["groups"].append(
                dict(
                    pos=emit(m.vertices),
                    tri=emit(m.faces, "<u4"),
                    kind=kind,
                    slot=slot,
                    color=int(hexcode, 16),
                    bone=bone,
                )
            )
        spec["tri"] = emit(poses["rest"].faces, "<u4")
        spec["poses"] = {k: emit(v.vertices * 0.001) for k, v in poses.items()}
    (PACK / "spec.json").write_text(json.dumps(spec, separators=(",", ":")))
    print(
        "hand frame",
        mounted.round(4).tolist(),
        "payload",
        file.name,
        (PACK / "personal.bin").stat().st_size,
    )
    install(web)


def install(web):
    stage = (web / "app.js").read_text().split("// ---- Server")[0]
    if "function settle(" not in stage or "new WebSocket" in stage:
        raise ValueError("Check the Deskworld scene bootstrap")
    page = (
        (HERE / "view.html")
        .read_text()
        .replace("// DESKWORLD_STAGE", stage)
        .replace("/*MODEL*/", (PACK / "spec.json").read_text())
    )
    (PACK / "personal.html").write_text(page)
    for name in ["personal.bin", "personal.html"]:
        tmp = web / ("." + name + ".tmp")
        tmp.write_bytes((PACK / name).read_bytes())
        tmp.replace(web / name)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--page":
        install(Path(sys.argv[2]))
        sys.exit()
    parts = Components()
    poses = surface_poses(parts.hand)
    save_models(parts, poses)
    if len(sys.argv) > 1:
        pack(Path(sys.argv[1]), Path(sys.argv[2]), parts, poses)
