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
from ..anchors import INDEX_STOP
from ..cords import length
from ..frames import BUILD, ROOT, JOINT_LIMITS, LINKS, CARRIER, Kinematics, write
from ..parts import load_interfaces
from ..build import mesh_items
from ..wear import paths
from ..frames import PORTS
from ..poses import presets, ROUTES
from .portable import scripts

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


def joint_limits(h, n):
    """Degrees for each independent hinge: sideways pivot first, then the bends."""
    bends = [[0.0, float(hi)] for hi in JOINT_LIMITS[n]]
    if n == "index":
        bends[0][0] = INDEX_STOP
    return [[float(x) for x in h.interfaces[n]["limits"]], *bends]


def bottle(h):
    """The kinematic grip target, with its pose rounded inside the hinge limits."""
    target = json.loads((ROOT / "grip/target.json").read_text())
    pose = {n: np.asarray(target["angles_deg"][n], float) for n in NAMES}
    h.validate(pose)
    keep = ("diameter_mm", "filled_mass_g", "center_mm", "axis_down", "status")
    return pose, {k: target[k] for k in keep}


def glove(emit):
    """Skin weights of the fitted cover. The browser bends the same 42k vertices.

    Six influences per vertex are enough: the seventh is always below 1/512.
    """
    a = np.load(HERE / "out/slim.npz")
    w = a["weights"].astype(float)
    ids = np.argsort(-w, axis=1, kind="stable")[:, :6]
    top = np.take_along_axis(w, ids, axis=1)
    top /= top.sum(axis=1, keepdims=True)
    rest = tm.Trimesh(
        np.load(BUILD / "skin_rest.npz")["v"], a["faces"], process=False
    )
    # The glove is cut at the mounting plane. A rolled bead follows that edge.
    hem = max(rest.section([0, 1, 0], [0, 0.5, 0]).discrete, key=len)
    t = np.r_[0, np.cumsum(np.linalg.norm(np.diff(hem, axis=0), axis=1))]
    u = np.linspace(0, t[-1], 97)[:-1]
    return dict(
        bind=emit(a["vertices"]),
        bone=emit(ids, "u1"),
        weight=emit(np.round(top * 65535), "<u2"),
        hem=np.stack([np.interp(u, t, x) for x in hem.T], axis=1).round(3),
    )


def mechanical(h, poses):
    spec = {}
    rims = {}
    for n, d in h.specs.items():
        m = h.interfaces[n]
        spec[n] = dict(
            lengths=d.lengths,
            base=d.frame,
            carrier=CARRIER[n],
            bones=LINKS[n],
            axis=m["axis"],
            pivot=m["pivot"],
            bounds=m["limits"],
            joints=joint_limits(h, n),
        )
    for name in PORTS:
        rims[name] = [[r.bone, *r.center, *r.axis, r.radius-paths.LINE]
                      for r in paths.rounded(h, name)]
    return dict(
        digits=spec,
        rims=rims,
        poses=poses,
        arcs=ROUTES,
        neutral=h.neutral,
        flat_inv=h.flat_inv,
        order=NAMES,
    )


def bottle_kit(poses,emit):
    """Use the same installed parts and disc guides as the 14-line CAD replay."""
    from ..assist.geometry import Assist, FINGERS, LINE, LIP_RHO, BORE
    from ..grip.kit.assembly import make
    from ..grip.kit.routing import solve, route

    h=route.kin()
    a=Assist(h)
    anchors={}
    for n in FINGERS:
        row=a.at[n]
        knots=a._line(n,poses["rest"])[0]
        u,y,z=row.knot
        anchors[n]=dict(fixed=knots[:4],lip=row.lip_centre,disc=row.disc,
                        radius=LIP_RHO+LINE,u=row.side*row.lip_u,
                        knot=[row.side*u,y,z-BORE+LINE])
    paths14={k:solve(h,a,q)[1] for k,q in poses.items()}
    r={n:[[e.bone,*e.center,*e.axis,max(0.,e.radius-paths.LINE)]
          for e in (route.rims(n[:-5]) if n.endswith("_flex") else paths.rounded(h,n))]
          for n in PORTS}
    pull={k:{n:length(paths14["rest"][n])-length(line) for n,line in v.items()} for k,v in paths14.items()}
    parts=[]
    for n,(group,b,m) in make(False).items():
        # Kit meshes can use read-only memory views. The simplifier
        # needs independent writable arrays in its native precision.
        m=tm.Trimesh(np.array(m.vertices,dtype=np.float64,order="C",copy=True),
                     np.array(m.faces,dtype=np.int64,order="C",copy=True),process=False)
        if len(m.faces)>6200:
            m=m.simplify_quadric_decimation(face_count=max(5400,len(m.faces)//4))
        m=tm.graph.smooth_shade(m,angle=.59)
        parts.append(dict(name=n,kind=group,bone=b,v=emit(m.vertices),f=emit(m.faces,"<u4")))
    assert len(parts)==93 and all(len(lines)==14 for lines in paths14.values())
    return dict(parts=parts,rims=r,cables=paths14,pulls=pull,assist=anchors)


def pack():
    h = Kinematics(load_interfaces())
    poses = presets(h)
    fitted = list(poses)
    poses["bottle"], grip = bottle(h)
    PACK.mkdir(exist_ok=True, parents=True)
    meta = mechanical(h, poses)
    travel = json.loads((ROOT / "wear/travel.json").read_text())["lines"]
    meta["pulls"] = {k:{n:v["poses"][k]["pull_mm"] for n,v in travel.items()} for k in fitted}
    meta["grip"] = grip
    meta["arcs"] = {**ROUTES, "bottle": ("rest", "clear", "bottle")}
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
        for k in fitted:
            a = np.load(BUILD / f"skin_{k}.npz")
            if k == "rest":
                faces = a["f"]
                meta["faces"] = emit(faces, "<u4")
            elif not np.array_equal(a["f"], faces):
                raise ValueError("Skin topology mismatch")
            meta["skins"][k] = emit(a["v"])
        meta["glove"] = glove(emit)
        meta["kit"] = bottle_kit(poses,emit)
        for k, p in poses.items():
            points = meta["cables"][k] = {}
            for name in PORTS:
                _, q, _ = paths.solve(h, name, p)
                points[name] = q
    meta["pulls"]["bottle"] = {
        n: length(meta["cables"]["rest"][n]) - length(q)
        for n, q in meta["cables"]["bottle"].items()
    }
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
    if "glove" not in spec or "grip" not in spec:
        raise ValueError("Packed before the glove controls. Run hardware.viewer.pack")
    js = scripts()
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
