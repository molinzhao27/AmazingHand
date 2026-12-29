"""Generate a read-only Deskworld concept page. Arguments: Talon directory, Deskworld web directory."""

import json
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
import trimesh as tm

here = Path(__file__).resolve().parent
talon, web = map(Path, sys.argv[1:])
arm = mj.MjModel.from_xml_path(str(talon / "sim/deskarm.xml"))
ad = mj.MjData(arm)
ad.qpos[:6] = np.deg2rad([-14, 77, -80, -50, 0, 0])
mj.mj_forward(arm, ad)


def frame(body):
    t = np.eye(4)
    t[:3, :3] = body.xmat.reshape(3, 3)
    t[:3, 3] = body.xpos
    return t


parts = []


def add(mesh, color, body):
    if len(mesh.faces) > 6500:
        mesh = mesh.simplify_quadric_decimation(
            face_count=min(20000, max(5000, len(mesh.faces) // 10))
        )
    parts.append((mesh, color, body))


for p in json.loads((talon / "sim/parts.json").read_text()):
    b = p["body"]
    if b == "hook" or (
        b == "hand" and not p["name"].startswith(("12_", "23_", "29_", "J5_"))
    ):
        continue
    mesh = tm.load(talon / p["file"]).apply_transform(p["pose"]).apply_scale(0.001)
    add(mesh, p["color"], b)
for low, high, r, c in [
    (80, 88, 24, "303438"),
    (88, 92, 22, "a5aab0"),
    (92, 118, 21, "383d44"),
]:
    mesh = tm.creation.cylinder(r / 1000, (high - low) / 1000, sections=64)
    mesh.apply_transform(
        tm.transformations.rotation_matrix(np.pi / 2, [0, 1, 0])
    ).apply_translation([(low + high) / 2000, 0, 0])
    add(mesh, c, "hand")
m = mj.MjModel.from_xml_path(
    str(here.parent / "AHSimulation/AH_Right_5F_3S_Wrist/mjcf/scene_shells.xml")
)
d = mj.MjData(m)
mj.mj_resetDataKeyframe(m, d, 0)
initial = d.ctrl.copy()
target = np.deg2rad([-46, 48, -42, 42, -36, 34, -52.5, 45, -30, 25, 0, 0])
for f in np.linspace(0, 1, 240):
    d.ctrl[:] = initial + f * (target - initial)
    mj.mj_step(m, d)
mj.mj_step(m, d, nstep=180)
mount = np.array([[0, 0, 1, 0.136], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])
mount = mount @ np.linalg.inv(frame(d.body("wrist_gimbal_ring")))
mount[0, 3] -= 0.05
for i in range(m.ngeom):
    g = m.geom(i)
    if not (4 <= g.bodyid[0] <= 52 and g.group[0] == 2 and g.dataid[0] >= 0):
        continue
    j = g.dataid[0]
    if m.mesh(j).name in {"r_palm_shell_5f", "r_palm_pad_palm_5f"}:
        continue
    v = m.mesh_vertadr[j]
    a = m.mesh_faceadr[j]
    mesh = tm.Trimesh(
        m.mesh_vert[v : v + m.mesh_vertnum[j]],
        m.mesh_face[a : a + m.mesh_facenum[j]],
        process=False,
    )
    mesh.apply_transform(mount @ frame(d.geom(i)))
    name = m.mesh(j).name
    color = (
        "e8e9ec"
        if "shell" in name
        else "272b30"
        if "pad" in name or "glove" in name
        else "e2b265"
        if "rotule" in name or "bushing" in name
        else "cad0d8"
        if "horn" in name or "frame" in name or "plate" in name
        else "929ba4"
        if name.startswith(("uf", "ball_link", "gimbal"))
        else "777e85"
        if "pin" in name or "rod" in name or "screw" in name
        else "41454b"
    )
    add(mesh, color, "hand")
groups = {}
with (web / "amazing.bin").open("wb") as out:
    for mesh, color, b in parts:
        k = (color, b)
        groups.setdefault(k, []).append(mesh)
    for (color, b), meshes in groups.items():
        mesh = tm.util.concatenate(meshes)
        out.write(
            np.array(
                [len(mesh.vertices), mesh.faces.size, int(color, 16), int(b == "hand")],
                "<u4",
            ).tobytes()
        )
        mesh.apply_transform(frame(ad.body(b)))
        out.write(mesh.vertices.astype("<f4").tobytes())
        out.write(mesh.faces.astype("<u4").tobytes())
print("wrist", ad.body("wrist").xpos, "bytes", (web / "amazing.bin").stat().st_size)
stage = (web / "app.js").read_text().split("// ---- Server")[0]
(web / "amazing.html").write_text(
    (here / "view.html")
    .read_text()
    .replace("// DESKWORLD_STAGE", stage)
    .replace("PIVOT", json.dumps(ad.joint("roll").xanchor.tolist()))
    .replace("AXIS", json.dumps(ad.joint("roll").xaxis.tolist()))
)
