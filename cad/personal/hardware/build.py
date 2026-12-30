"""Make a freestanding hand with ten tendon inputs. Run from cad/personal.

python -m hardware.build              # rebuild bases, palm, STLs, STEP and reports
python -m hardware.build --cached     # reuse base BREP files during truss design
"""

import argparse
import json
from collections import Counter

import cadquery as cq
import numpy as np
import trimesh as tm

from digits import digit
from rig import HERE

from . import bridge, cords
from .frames import ASM, BUILD, PORTS, ROOT, Kinematics, write
from .parts import (
    CACHE,
    COLORS,
    Part,
    load_interfaces,
    module_parts,
    prepare,
    finger_parts,
)
from .poses import presets

MODELS = BUILD / "meshes"


def assemble(data, keep_frame=False):
    elements = list(module_parts(data))
    palm_file = CACHE / "palm_10.brep"
    if not keep_frame:
        base = bridge.palm(data, elements)
        base.shape.exportBrep(str(palm_file))
    else:
        base = Part("palm_10", cq.Shape.importBrep(str(palm_file)).Solids()[0], "frame")
    return [base, *(p for p in elements if p.kind != "frame"), *finger_parts()]


def print_orientation(part, mesh):
    """Find a flat footprint for a carrier. The heel is already a mounting face."""
    if part.kind == "frame":
        t = tm.transformations.rotation_matrix(np.pi / 2, [1.0, 0.0, 0.0])
    elif part.kind == "link" or part.name == "thumb_base":
        from mechanism import dimensions
        from rig import rx, transform

        n, k = part.name.split("_")
        d = dimensions()[n]
        world = d.frame
        if k != "base":
            j = digit.names(len(d.lengths)).index(k)
            for i in range(j + 1):
                world = world @ transform(rx(-d.rest[i]))
                if i < j:
                    world = world @ transform(t=(0, d.lengths[i], 0))
        t = np.linalg.inv(world)
        if k != "base":
            local = mesh.copy().apply_transform(t)
            flat = np.where(local.face_normals[:, 2] < -0.99, local.area_faces, 0.0)
            normal = local.face_normals[np.argmax(flat)]
            tilt = -np.arctan2(normal[1], -normal[2])
            t = tm.transformations.rotation_matrix(tilt, [1.0, 0.0, 0.0]) @ t
        t[:3, 3] = 0
    elif part.name == "thumb_carrier":
        from mechanism import dimensions

        t = tm.transformations.rotation_matrix(
            -np.pi / 2, [1.0, 0.0, 0.0]
        ) @ np.linalg.inv(dimensions()["thumb"].frame)
        t[:3, 3] = 0
    else:
        best = -np.inf
        t = None
        for transform in mesh.convex_hull.facets_normal:
            m = tm.geometry.align_vectors(transform, [0.0, 0.0, -1.0])
            n = mesh.face_normals @ transform
            bed = mesh.triangles_center @ transform
            contact = mesh.area_faces[
                (n > 0.99995) & (bed >= np.max(mesh.vertices @ transform) - 0.015)
            ].sum()
            height = np.ptp(mesh.vertices @ transform)
            score = (
                contact
                - 0.55 * height
                - 0.28 * mesh.area_faces[(n > 0.675) & (bed < bed.max() - 0.3)].sum()
            )
            if score > best and contact > 3.0:
                t, best = m, score
        if t is None:
            raise ValueError("No printable foot on " + part.name)
    printed = mesh.copy().apply_transform(t)
    t[:3, 3] = -np.r_[printed.bounds.mean(axis=0)[:2], printed.bounds[0, 2]]
    printed = mesh.copy().apply_transform(t)
    return printed, np.linalg.inv(t)


def step_palm(shape):
    # Add a meridian through the spherical mouth in the fixed thumb guide.
    # OCC otherwise fills the bore on STEP import despite reporting a valid
    # solid. The meridian splits the face without changing the design.
    from .thumb.module import frames, FLEX_FIXED
    from rig import apply

    joint = frames()[0]
    center = apply(joint, FLEX_FIXED[1])
    plane = cq.Face.makePlane(300, 300, tuple(center), tuple(joint[:3, 0]))
    pieces = shape.split(plane).Solids()
    merged = pieces[0].fuse(*pieces[1:]).Solids()
    if len(merged) != 1:
        raise ValueError("Palm disconnected while preserving STEP trims")
    return merged[0]


def export_step(parts):
    asm = cq.Assembly(name="Hand_10")
    for p in parts:
        s = digit.step_link(p.shape) if p.kind == "link" else p.shape
        if p.kind == "frame":
            s = step_palm(s)
        if p.name == "ring_base":
            s = digit.step_link(s)
        if len(s.Solids()) != 1 or not s.isValid():
            raise ValueError(f"Need a single valid part for {p.name}")
        asm.add(s, name=p.name, color=cq.Color("#" + COLORS[p.kind]))
    path = BUILD / "hand_10.step"
    asm.export(str(path))
    reloaded = cq.importers.importStep(str(path)).solids().vals()
    if len(reloaded) != len(parts):
        raise ValueError(("Missing part", len(reloaded), len(parts)))
    from .wear.solids import mesh as step_mesh

    errors = []
    for a, b in zip(parts, reloaded, strict=True):
        dv = abs(a.shape.Volume(1.0e-7) - b.Volume(1.0e-7))
        dc = (a.shape.Center() - b.Center()).Length
        if not b.isValid() or dv > 0.01 or dc > 0.001:
            raise ValueError((a.name, b.isValid(), dv, dc))
        step_mesh(a.name, b)
        errors.append((dv, dc))
    path.replace(ASM / "hand_10.step")
    return {
        "solids": len(reloaded),
        "max_volume_change_mm3": max(x[0] for x in errors),
        "max_center_change_mm": max(x[1] for x in errors),
    }


def export_parts(parts):
    (ASM / "stl").mkdir(parents=True, exist_ok=True)
    MODELS.mkdir(parents=True, exist_ok=True)
    info = {}
    for p in parts:
        m = p.mesh()
        if m.body_count != 1 or not m.is_volume:
            raise ValueError(p.name)
        if p.name in info:
            raise ValueError("Repeated name " + p.name)
        meta = info[p.name] = {
            "group": p.kind,
            "bone": p.bone,
            "volume_mm3": round(p.shape.Volume(1e-7), 4),
            "center_mm": np.round(p.shape.Center().toTuple(), 4),
        }
        np.savez_compressed(MODELS / (p.name + ".npz"), v=m.vertices, f=m.faces)
        if p.kind in ("steel", "pin"):
            continue
        # Do not confuse the four spreading bases with the original fixed ones.
        name = (
            p.name if p.name == "thumb_base" else p.name.replace("_base", "_splay_base")
        )
        path = ASM / "stl" / (name + ".stl")
        oriented, T = print_orientation(p, m)
        meta["print_to_hand"] = T
        oriented.export(path)
        check = tm.load_mesh(path)
        if (
            not check.is_volume
            or check.body_count != 1
            or abs(check.bounds[0, 2]) > 0.005
            or abs(m.volume - check.volume) > max(0.012, m.volume * 0.0005)
        ):
            raise ValueError(
                (
                    "Print mesh mismatch",
                    p.name,
                    m.volume,
                    check.volume,
                    check.body_count,
                )
            )
        meta["stl"] = path.relative_to(HERE).as_posix()
        meta["bed_size_mm"] = check.extents.round(3)
    return info


def mesh_items(manifest=None):
    if manifest is None:
        manifest = json.loads((ASM / "hand_10.json").read_text())
    for n, m in manifest["parts"].items():
        with np.load(MODELS / (n + ".npz")) as f:
            yield n, m["group"], m["bone"], tm.Trimesh(f["v"], f["f"], process=False)


def save_routes(data):
    # Independent inspection tools should not require a CAD builder's private BREP cache.
    fields = ("entry", "paths")
    guides = {n: {k: v[k] for k in fields} for n, v in data.items()}
    (ASM / "guide_paths.json").write_text(json.dumps(guides, separators=(",", ":")) + "\n")


def motion_data(data):
    save_routes(data)
    h = Kinematics(data)
    required = ("pivot", "axis", "limits", "pull_mm")
    write(
        ROOT / "interfaces.json",
        {n: {k: v[k] for k in required} for n, v in data.items()},
    )
    poses = presets(h)
    rest = h.pulls(h.rest)
    motion = {}
    for label, pose in poses.items():
        cord = cords.routes(h, data, pose)
        travel = h.pulls(pose)
        motion[label] = {
            "angles_deg": pose,
            "pull_from_rest_mm": {n: round(travel[n] - rest[n], 4) for n in PORTS},
            "free_path_mm": {
                n: round(cords.length(line), 4) for n, line in cord.items()
            },
            "tips_mm": {n: points[-1].round(3) for n, points in h.points(pose).items()},
        }
    write(ASM / "postures.json", motion)
    cords.self_check(h)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cached", action="store_true")
    parser.add_argument(
        "--reuse-palm",
        action="store_true",
        help="Reuse the entire cache during STEP export",
    )
    parser.add_argument("--no-step", action="store_true", help="Quick test only")
    args = parser.parse_args()
    ASM.mkdir(parents=True, exist_ok=True)
    if not (args.cached or args.reuse_palm):
        prepare()
    data = load_interfaces()
    motion_data(data)
    approaches = bridge.route_report(bridge.heel_lines(data))
    print(
        "Closest lines (mm)",
        str(approaches["closest_centerlines_mm"])[:194],
        flush=True,
    )
    parts = assemble(data, args.reuse_palm)
    print("Parts", Counter(p.kind for p in parts), flush=True)
    meta = export_parts(parts)
    report = {
        "units": "mm",
        "orientation": "Origin at wrist. Y points toward fingers, Z toward back, X toward little finger.",
        "wrist_ports_xz_mm": PORTS,
        "step": None if args.no_step else export_step(parts),
        "approach": approaches,
        "parts": meta,
    }
    write(ASM / "hand_10.json", report)
    print("STEP", report["step"], flush=True)


if __name__ == "__main__":
    main()
