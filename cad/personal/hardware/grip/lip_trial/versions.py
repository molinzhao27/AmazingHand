"""Slice every candidate offline and read its slot wall. G-code stays in the caller's temporary folder."""

import json
import re
import zipfile
from dataclasses import dataclass, field

import trimesh as tm

from hardware.grip.first_print.slicing import PIN_COUPON
from printing import check_slicing as slicer

from . import beads


@dataclass(frozen=True)
class Version:
    name: str
    what: str
    add: float = 0.0  # see build.py
    process: dict = field(default_factory=dict)  # changed slicer settings
    local_width: float = 0.0  # bead width inside a box round the slot wall only
    on_side: bool = False


VERSIONS = (
    Version("as_is", "first_print/1_lip_coupon"),
    Version("arachne", "whole part with the Arachne wall generator", process={"wall_generator": "arachne"}),
    Version("thin_wall_on", "whole part with thin-wall detection", process={"detect_thin_wall": "1"}),
    Version("local_width", "0.32 mm walls in a box round the slot wall", local_width=0.32),
    Version("fine_layers", "whole part in 0.08 mm layers", process={"layer_height": "0.08"}),
    Version("on_side", "printed on its side", on_side=True),
    Version("add_0.10", "slot wall 0.10 mm thicker on the slot side", add=0.10),
    Version("add_0.20", "slot wall 0.20 mm thicker on the slot side", add=0.20),
    Version("add_0.25", "slot wall 0.25 mm thicker, slot as narrow as its tunnel", add=0.25),
)


def with_box(src, dst, box, width):
    """Put a settings box into a one-part project, the way the slicer's own modifier does."""
    points = "".join('<vertex x="%.4f" y="%.4f" z="%.4f"/>' % tuple(v) for v in box.vertices)
    faces = "".join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(f) for f in box.faces)
    with zipfile.ZipFile(src) as z:
        data = {n: z.read(n) for n in z.namelist() if ".gcode" not in n and not n.endswith("model_settings.config.rels")}
    model, = (n for n in data if n.startswith("3D/Objects/") and n.endswith(".model"))
    for name, before, new in (
        (model, " </resources>", f'<object id="9" type="model"><mesh><vertices>{points}</vertices><triangles>{faces}</triangles></mesh></object>'),
        ("3D/3dmodel.model", "   </components>", f'<component p:path="/{model}" objectid="9" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>'),
        ("Metadata/model_settings.config", "  </object>",
         '<part id="9" subtype="modifier_part"><metadata key="name" value="slot wall"/><metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>'
         f'<metadata key="outer_wall_line_width" value="{width}"/><metadata key="inner_wall_line_width" value="{width}"/></part>')):
        text = data[name].decode()
        if text.count(before) != 1:
            raise RuntimeError(f"unexpected project layout in {name}")
        data[name] = text.replace(before, new + "\n" + before).encode()
    with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as z:
        for n, d in data.items():
            z.writestr(n, d)


def cut(version, mesh, root):
    """(sliced part, facts). mesh stands on z = 0 in the first-print orientation."""
    folder = root / version.name
    (folder / "in").mkdir(parents=True)
    path = folder / "lip_coupon.stl"
    mesh.export(path)
    files = [path] if version.local_width else [path, PIN_COUPON]
    placed = slicer.layout(files, folder / "in")
    process = json.loads(slicer.PROCESS.read_text()) | slicer.SETTINGS | {"enable_support": "0"} | version.process
    (folder / "process.json").write_text(json.dumps(process))
    txt = slicer.run_slicer(folder, [
        "--load-settings", f"{slicer.MACHINE};{folder / 'process.json'}", "--load-filaments", str(slicer.FILAMENT),
        "--load-filament-ids", ",".join("1" * len(files)), "--arrange", "0", "--export-3mf", "out.3mf",
        *(str(folder / "in" / f"{n}.stl") for n in placed)])
    here = placed["lip_coupon"]
    shift = here.bounds[0] - tm.load_mesh(path).bounds[0]
    if version.local_width:
        lo, hi = [-1.75, 4.0, 0.7], [-0.4, 7.2, 2.75]
        box = tm.creation.box(bounds=[lo, hi]).apply_translation(shift)
        with_box(folder / "out.3mf", folder / "boxed.3mf", box, version.local_width)
        again = folder / "again"
        again.mkdir()
        txt = slicer.run_slicer(again, ["--export-3mf", "out.3mf", str(folder / "boxed.3mf")])
        if not re.search(rf"^;WIDTH:{version.local_width}", txt, re.MULTILINE):
            raise RuntimeError("the local width was not used")
    for k, v in version.process.items():
        if slicer.value(txt, k) != v:
            raise RuntimeError(f"{k} was not used")
    return beads.Part(txt, here, shift), {
        "time": slicer.value(txt, "estimated printing time (normal mode)"),
        "overhangs_reaching_2mm_or_starting_in_air": slicer.overhangs(here, {})}


