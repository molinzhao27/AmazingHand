"""Package real hand geometry, prescribed poses and paths for the studio.

Run after hardware.build and hardware.cover. No connection to a controller.
"""

from argparse import ArgumentParser
import hashlib
import json
from pathlib import Path
import shutil

import numpy as np
import trimesh as tm

from rig import NAMES, HERE
from digits import digit
from ..frames import BUILD, ROOT, ASM, LINKS, CARRIER, Kinematics, write
from ..parts import load_interfaces
from ..build import mesh_items
from ..cords import routes
from ..poses import presets, ROUTES

PACK = BUILD / "viewer"
DIR = Path(__file__).resolve().parent


def mount():
    info = json.loads((ROOT / "bench/manifest.json").read_text())["parts"]
    for n, m in info.items():
        for j, T in enumerate(m["T_hand_from_stl"]):
            v = tm.load_mesh(ROOT / "bench" / m["stl"]).apply_transform(T)
            label = "stand" if n.startswith("stand") else "wrist"
            yield f"{n}{j}", label, 0, v
    # Exposed clamp fasteners. The mounting screws threading into the
    # heel are inside the plate. The web illustration omits the threads.
    from ..bench import bench as b
    import cadquery as cq
    from ..parts import Part

    for sign in [-1, 1]:
        for z in [-b.CAP_BOLT_Z, b.CAP_BOLT_Z]:
            name = f"cap_bolt_{sign}_{z}"
            prof = (
                cq.Workplane("XZ")
                .moveTo(0, 0)
                .lineTo(2.85, 0)
                .lineTo(2.85, 0.24)
                .threePointArc((2.25, 1.15), (1.49, 1.65))
                .lineTo(0, 1.65)
                .close()
                .revolve()
            )
            head = prof.faces(">Z").workplane().polygon(6, 2.31).cutBlind(-1.1)
            part = (
                head.val()
                .rotate((0, 0, 0), (0, 1, 0), 90 * sign)
                .translate((sign * (b.PORT_X + b.CAP_EAR), b.CAP_BOLT_Y, z))
            )
            yield name, "head", 0, Part(name, part, "steel").mesh()


def mechanical(h, poses):
    spec = {}
    tables = {}
    for n, d in h.specs.items():
        dims = digit.Dims(d.lengths, d.widths)
        m = h.interfaces[n]
        spec[n] = dict(
            lengths=d.lengths,
            base=d.frame,
            carrier=CARRIER[n],
            bones=LINKS[n],
            axis=m["axis"],
            pivot=m["pivot"],
            bounds=m["limits"],
            angles=np.array(m["pull_mm"])[:, 0],
            paths=m["paths"],
            guides=[digit.flexor_guides(dims, j, 0) for j in range(dims.n)],
            stop=digit.STOPPER_Y,
        )
        for k in ["flex", "side"]:
            name = n + "_" + k
            tables[name] = routes(h, h.interfaces, h.rest)[name][:2]
    return dict(
        digits=spec,
        approach=tables,
        poses=poses,
        arcs=ROUTES,
        neutral=h.neutral,
        order=NAMES,
    )


def pack():
    h = Kinematics(load_interfaces())
    poses = presets(h)
    PACK.mkdir(exist_ok=True, parents=True)
    meta = mechanical(h, poses)
    meta["postures"] = json.loads((ASM / "postures.json").read_text())
    meta["parts"] = []
    meta["skins"] = {}
    meta["cables"] = {}
    geo = PACK / "hardware.bin"
    with geo.open("wb") as out:

        def emit(a, typ="<f4"):
            start = out.tell()
            out.write(np.asarray(a, dtype=typ).tobytes())
            return [start, np.size(a)]

        for n, k, b, m in [*mesh_items(), *mount()]:
            if k in ("wrist", "stand", "head"):
                np.savez(BUILD / "meshes" / (n + ".npz"), v=m.vertices, f=m.faces)
            # The downloads retain full resolution. Only the interactive
            # preview is decimated, with sharp edges split afterwards.
            if len(m.faces) > 5400:
                target = max(4700, len(m.faces) // (3 if k == "frame" else 5))
                m = m.simplify_quadric_decimation(face_count=target)
            m = tm.graph.smooth_shade(m, angle=0.59)
            meta["parts"].append(
                dict(name=n, kind=k, bone=b, v=emit(m.vertices), f=emit(m.faces, "<u4"))
            )
        liner = tm.load_mesh(ROOT / "liner/pads.stl")
        liner = tm.graph.smooth_shade(liner, angle=0.5)
        meta["parts"].append(
            dict(
                name="liner",
                kind="liner",
                bone=0,
                v=emit(liner.vertices),
                f=emit(liner.faces, "<u4"),
            )
        )
        for k, p in poses.items():
            a = np.load(BUILD / f"skin_{k}.npz")
            if k == "rest":
                faces = a["f"]
                meta["faces"] = emit(faces, "<u4")
            elif not np.array_equal(a["f"], faces):
                raise ValueError("Skin topology mismatch")
            meta["skins"][k] = emit(a["v"])
            meta["cables"][k] = routes(h, h.interfaces, p)
    meta["length"] = geo.stat().st_size
    meta["revision"] = hashlib.sha256(geo.read_bytes()).hexdigest()[:12]
    meta["frames"] = {k: h.transforms(p) for k, p in poses.items()}
    write(PACK / "hardware.json", meta)
    print(geo.name, len(meta["parts"]), meta["length"], meta["revision"], flush=True)


def install(web):
    """Copy only the hand module to an existing, local, static Deskworld."""
    if not (web / "vendor/three.module.js").is_file():
        raise ValueError("Choose the existing Deskworld web folder")
    spec = json.loads((PACK / "hardware.json").read_text())
    spec["bench"] = json.loads((PACK / "hand-bench.json").read_text())
    js = "\n".join(
        (DIR / module).read_text() for module in ("motion.js", "remote.js", "studio.js")
    )
    if "WebSocket" in js or "http:" in js:
        raise ValueError("Use only static local assets")
    html = (
        (DIR / "studio.html")
        .read_text()
        .replace("/*SPEC*/", json.dumps(spec, separators=(",", ":")))
        .replace("/*APP*/", js)
    )
    for tag in ["/*SPEC*/", "/*APP*/"]:
        if tag in html:
            raise ValueError("Bad page template")
    (PACK / "hardware.html").write_text(html)
    for name in ["hardware.bin", "hand-bench.bin", "hardware.html"]:
        scratch = web / ("." + name + ".new")
        shutil.copyfile(PACK / name, scratch)
        scratch.replace(web / name)
    print("Installed static hand and bench viewer")


if __name__ == "__main__":
    ap = ArgumentParser()
    ap.add_argument("--web", type=Path)
    ap.add_argument("--reuse", action="store_true")
    args = ap.parse_args()
    if not args.reuse:
        pack()
        from ..layout.scene import main as pack_bench

        pack_bench()
    if args.web:
        install(args.web)
