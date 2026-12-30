"""MuJoCo hand studio. Visual assets are attached to the original rigid bodies."""

import json
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
BUNDLE = HERE / "hand.zip"
GRIP = HERE.parent
HW = GRIP.parent
CACHE = HW.parent / "out"
BASE = HW / "dynamics" / "trimmed.xml"
SCENE = CACHE / "grip" / "mujoco"
DIGITS = ("index", "middle", "ring", "little", "thumb")
BONES = (
    ["world"]
    + [d + "_" + link for d in DIGITS[:4] for link in ("proximal", "middle", "distal")]
    + ["thumb_side", "thumb_proximal", "thumb_distal"]
    + [d + "_side" for d in DIGITS[:4]]
)
RANGES = np.array(
    [
        (0, 12.5),
        (9.5, 90),
        (0, 100),
        (0, 75),
        (0, 4),
        (0, 90),
        (0, 100),
        (0, 75),
        (0, 3),
        (0, 90),
        (0, 100),
        (0, 75),
        (0, 12),
        (0, 90),
        (0, 100),
        (0, 75),
        (0, 36),
        (0, 75),
        (0, 85),
    ]
)
TARGET = json.loads((GRIP / "target.json").read_text())
POSES = {
    k: np.concatenate([v["angles_deg"][n] for n in DIGITS]).astype(float)
    for k, v in (
        json.loads((HW / "assembly" / "postures.json").read_text()) | {"bottle": TARGET}
    ).items()
}
PALETTE = {
    "link": ".86 .87 .84 1",
    "steel": ".58 .65 .67 1",
    "pin": ".48 .56 .58 1",
    "carrier": ".16 .46 .45 1",
    "frame": ".075 .23 .25 1",
}


def vec(a):
    return " ".join(f"{z:.10g}" for z in np.asarray(a).ravel())


def rest_frames():
    model = mj.MjModel.from_xml_path(str(BASE))
    data = mj.MjData(model)
    data.qpos[:] = np.deg2rad(POSES["rest"])
    mj.mj_forward(model, data)
    return [
        (
            data.body(b).xpos.copy(),
            data.body(b).xmat.copy().reshape(3, 3),
            data.body(b).xquat.copy(),
        )
        for b in BONES
    ]


def glove(root, dest, frames):
    """MuJoCo SKN in native bind coordinates. Appearance only."""
    with (
        np.load(CACHE / "hardware/skin_rest.npz") as f,
        np.load(CACHE / "slim.npz") as s,
    ):
        v, tri, w = f["v"] * 0.001, f["f"], s["weights"]
    assert len(v) == len(w) and np.allclose(w.sum(1), 1)
    with (dest / "glove.skn").open("wb") as out:
        np.array([len(v), 0, len(tri), w.shape[1]], "<i4").tofile(out)
        v.astype("<f4").tofile(out)
        tri.astype("<i4").tofile(out)
        for i in range(w.shape[1]):
            label = ("mount" if i == 0 else BONES[i]).encode()
            out.write(label.ljust(40, b"\0"))
            p, _, q = frames[i]
            np.r_[p, q].astype("<f4").tofile(out)
            mask = np.flatnonzero(w[:, i] > 1e-6)
            np.array([len(mask)], "<i4").tofile(out)
            mask.astype("<i4").tofile(out)
            w[mask, i].astype("<f4").tofile(out)
    ET.SubElement(
        ET.SubElement(root, "deformable"),
        "skin",
        name="White exam glove",
        group="2",
        file="glove.skn",
        rgba=".89 .90 .88 1",
    )


def guide(mount):
    """A visual gauge for exploring one grip, excluded from contact and inertia."""
    center = np.array(TARGET["center_mm"]) * 0.001
    axis = -np.array(TARGET["axis_down"])
    radius = TARGET["diameter_mm"] * 0.0005
    bottle = ET.SubElement(
        mount, "body", name="Bottle guide", pos=vec(center), zaxis=vec(axis)
    )

    def band(name, kind, z, dimensions, color):
        ET.SubElement(
            bottle,
            "geom",
            name=name,
            type=kind,
            group="3",
            size=vec(dimensions),
            pos=vec([0, 0, z]),
            rgba=color,
            contype="0",
            conaffinity="0",
            mass="0",
        )

    band("Gauge", "cylinder", -0.005, [radius, 0.070], ".39 .80 .97 .33")
    band("Shoulder", "ellipsoid", 0.064, [radius, radius, 0.025], ".49 .81 .96 .34")
    band("Neck", "cylinder", 0.090, [0.014, 0.010], ".50 .80 .94 .50")
    band("Cap", "cylinder", 0.103, [0.015, 0.006], ".21 .57 .76 1")
    for k, z in enumerate([-0.072, -0.064, 0.056, 0.064]):
        band(
            "Rib" + str(k), "cylinder", z, [radius + 0.0001, 0.0007], ".60 .88 .95 .65"
        )


def export(dest=SCENE):
    import trimesh

    dest.mkdir(exist_ok=True, parents=True)
    root = ET.parse(BASE).getroot()
    root.set("model", "Right hand / 19 axes")
    root.find("statistic").attrib.update(center="0 .025 .09", extent=".245")
    root.find("option").attrib.update(timestep=".001", gravity="0 0 0")
    root.find("visual/headlight").attrib.update(
        ambient=".37 .39 .41", diffuse=".35 .35 .35", specular=".04 .04 .04"
    )
    for tag in ("tendon", "actuator", "keyframe"):
        root.remove(root.find(tag))
    wb = root.find("worldbody")
    for node in wb.iter():
        for c in list(node):
            if c.tag in ("site", "geom", "light"):
                node.remove(c)
    mount = ET.Element("body", name="mount", quat="0.7071067812 0.7071067812 0 0")
    for node in list(wb):
        wb.remove(node)
        mount.append(node)
    wb.append(mount)
    ET.SubElement(
        wb,
        "light",
        pos=".23 .25 .5",
        dir="-.4 -.3 -1",
        diffuse=".55 .54 .5",
        specular=".08 .08 .08",
        castshadow="false",
    )
    ET.SubElement(
        wb,
        "light",
        pos="-.25 -.2 .3",
        dir=".65 .5 -.5",
        specular=".04 .04 .04",
        diffuse=".38 .43 .5",
        castshadow="false",
    )
    asset = ET.SubElement(root, "asset")
    ET.SubElement(
        asset,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1=".23 .30 .35",
        rgb2=".085 .105 .125",
        width="256",
        height="256",
    )
    frames = rest_frames()
    glove(root, dest, frames)
    manifest = json.loads((HW / "assembly/hand_10.json").read_text())["parts"]
    for name, p in manifest.items():
        b = p["bone"]
        fp = dest / (name + ".stl")
        file = CACHE / "hardware/meshes" / (name + ".npz")
        if not fp.exists() or fp.stat().st_mtime < file.stat().st_mtime:
            with np.load(file) as f:
                t, r, _ = frames[b]
                vertices = (f["v"] * 0.001 - t) @ r
                mesh = trimesh.Trimesh(vertices, f["f"], process=False)
                if len(mesh.faces) > 7000:
                    mesh = mesh.simplify_quadric_decimation(
                        face_count=max(6200, len(mesh.faces) // 4)
                    )
                mesh.export(fp)
        ET.SubElement(asset, "mesh", name=name, file=fp.name, inertia="shell")
        parent = mount if b == 0 else mount.find(f".//body[@name='{BONES[b]}']")
        assert parent is not None, (b, name)
        ET.SubElement(
            parent,
            "geom",
            name="cad_" + name,
            type="mesh",
            mesh=name,
            group="1",
            rgba=PALETTE[p["group"]],
        )
    guide(mount)
    ac = ET.SubElement(root, "actuator")
    for j, limits in zip(mount.iter("joint"), RANGES, strict=True):
        j.attrib.update(
            stiffness="0",
            damping="0.002",
            armature="0.00008",
            range=vec(np.radians(limits)),
        )
        # Position commands in degrees for exploring independently actuated poses.
        ET.SubElement(
            ac,
            "position",
            name=j.get("name").replace("_", " ").title(),
            joint=j.get("name"),
            gear="57.2957795131",
            kp=".001",
            kv=".000013",
            ctrlrange=vec(limits),
        )
    keys = ET.SubElement(root, "keyframe")
    for k, v in POSES.items():
        ET.SubElement(keys, "key", name=k, qpos=vec(np.deg2rad(v)), ctrl=vec(v))
    path = dest / "joints.xml"
    ET.indent(root)
    ET.ElementTree(root).write(path)
    return path


def package(dest=BUNDLE):
    """A portable XML model. The viewer never needs to generate CAD on startup."""
    source = export()
    root = ET.parse(source)
    assets = [source] + [
        source.parent / el.attrib["file"] for el in root.iter() if "file" in el.attrib
    ]
    with ZipFile(dest, "w") as out:
        for item in assets:
            out.writestr(
                ZipInfo(item.name),
                item.read_bytes(),
                compress_type=ZIP_DEFLATED,
                compresslevel=9,
            )
    return dest


def bundle(path=BUNDLE):
    with ZipFile(path) as arc:
        return arc.read("joints.xml").decode(), {
            k: arc.read(k) for k in arc.namelist() if k != "joints.xml"
        }


def load(path=BUNDLE):
    model = mj.MjModel.from_xml_string(*bundle(path))
    if (model.nq, model.nu) != (19, 19) or not np.allclose(
        model.actuator_ctrlrange, RANGES
    ):
        raise ValueError(
            "Outdated hand model. Regenerate with python -m hardware.grip.sim.model"
        )
    for label, q in POSES.items():
        if not np.allclose(model.key(label).ctrl, q):
            raise ValueError(f"The {label} preset has changed. Rebuild the model.")
    return model


if __name__ == "__main__":
    model = load(package())
    print(model.nq, model.nu, model.nmesh)
