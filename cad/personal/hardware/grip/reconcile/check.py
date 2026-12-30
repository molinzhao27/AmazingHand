"""Reconcile what the staged 3MF projects print with what one hand and its ten-drive desk need. Reads only.

    python -m hardware.grip.reconcile.check          # from cad/personal, about 15 s. Exit 1 on an error

Errors are contradictions between files. Open items are real shortages, extras or traps that the lists leave to the builder.
"""

import csv
import json
import re
import xml.etree.ElementTree as ET
from collections import Counter
from functools import cache
from hashlib import sha256
from itertools import product
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import trimesh
from scipy.spatial import cKDTree

GRIP = Path(__file__).resolve().parents[1]
BENCH = GRIP.parent / "bench/stl"
CORE = "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}"
FINGERS = ("index", "middle", "ring", "little")
CHIRAL = (
    "base",
    "lid",
    "tray",
    "input_pulley",
    "output_pulley",
)  # the splitter's cap is its own mirror image
SPARE = {"fork": 1}  # comes with break_test_set and stays with the test
OPTIONS = {
    "links": ("reuse", "replace"),
    "saddle": ("stock", "thick"),
    "spread": ("spring", "elastic"),
}

# Pack contents quoted in economy/bom.csv (D1, H3, H4). None = the listing does not say.
PACK = {
    "M3x8": 40,
    "M3x10": 40,
    "M3x12": None,
    "M3x16": 30,
    "M3x20": 30,
    "M3x25": None,
    "M3x30": None,
    "M3 nut": 250,
    "M3 washer": 250,
    "M2x6": 30,
    "M2x8": 30,
    "M2x10": 30,
    "M2x12": 30,
    "M2x16": 30,
    "M2 nut": 100,
    "M2x4 cup": 20,
    "M2x5 cup": 20,
}


def rows(path):
    with (GRIP / path).open(newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def data(path):
    return json.loads((GRIP / path).read_text())


# ---------------------------------------------------------------- inside the 3MF
def matrix(text):
    m = np.eye(4)
    if text:
        a = np.array(text.split(), float).reshape(4, 3)
        m[:3, :3], m[:3, 3] = a[:3].T, a[3]
    return m


def objects(path):
    """[(file name, mesh on the bed)] of every printable body. Support blockers and other helpers are left out."""
    out = []
    with ZipFile(path) as z:
        config = ET.fromstring(z.read("Metadata/model_settings.config"))
        label = {
            o.get("id"): o.find("metadata[@key='name']").get("value")
            for o in config.findall("object")
        }
        solid = {
            (o.get("id"), p.get("id"))
            for o in config.findall("object")
            for p in o.findall("part")
            if p.get("subtype") == "normal_part"
        }
        main = ET.fromstring(z.read("3D/3dmodel.model"))
        parts = {
            o.get("id"): list(o.iter(CORE + "component"))
            for o in main.iter(CORE + "object")
        }
        for item in main.iter(CORE + "item"):
            if item.get("printable") == "0":
                continue
            for c in parts[item.get("objectid")]:
                if (item.get("objectid"), c.get("objectid")) not in solid:
                    continue
                file = next(v for k, v in c.attrib.items() if k.endswith("path"))
                body = next(
                    o
                    for o in ET.fromstring(z.read(file.lstrip("/"))).iter(
                        CORE + "object"
                    )
                    if o.get("id") == c.get("objectid")
                )
                v = [
                    [float(q.get(k)) for k in "xyz"] for q in body.iter(CORE + "vertex")
                ]
                f = [
                    [int(q.get(k)) for k in ("v1", "v2", "v3")]
                    for q in body.iter(CORE + "triangle")
                ]
                mesh = trimesh.Trimesh(v, f, process=False)
                mesh.apply_transform(
                    matrix(item.get("transform")) @ matrix(c.get("transform"))
                )
                out.append((label[item.get("objectid")], mesh))
    return out


def settings(path):
    with ZipFile(path) as z:
        return json.loads(z.read("Metadata/project_settings.config"))


def apart(a, b):
    """Largest vertex distance, mm, between two parts lying on the bed. The slicer may shift or quarter-turn a part, never reflect it."""
    p, q = (m.vertices - [*m.bounds.mean(0)[:2], m.bounds[0, 2]] for m in (a, b))
    tree, gaps = cKDTree(q), []
    for c, s in ((1, 0), (0, 1), (-1, 0), (0, -1)):
        w = p @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
        gaps.append(max(tree.query(w)[0].max(), cKDTree(w).query(q)[0].max()))
    return float(min(gaps))


def identify(project, name):
    """Part key and source STL of one named body."""
    stem = re.sub(r"^\d\d_", "", name.removesuffix(".stl"))
    bare = re.sub(r"_(\d+|[a-z])$", "", stem)
    folder = project.split("/")[0]
    if folder == "equalizer" and "links" not in project and "bracket" not in project:
        side = "mirrored" if "mirrored" in project else "standard"
        return f"splitter {side} {stem}", GRIP / f"equalizer/stl/{side}/{stem}.stl"
    if stem.startswith("hood_"):
        return "line_hood", GRIP / "short_lanes/stl/line_hood.stl"
    if folder == "fixture":  # its fork.stl is not the elastic lane's fork.stl
        return f"wheel stand {bare}", GRIP / f"fixture/stl/{bare}.stl"
    where = {
        "refill": ["equalizer/stl/links", "spread_tune/stl"],
        "delivery": ["kit/print"],
        "kit": ["kit/print", BENCH],
        "rack_print": ["rack/stl"],
        "pad": ["pad/stl"],
        "lip_trial": ["lip_trial/stl"],
        "study": ["study/saddle/stl", "study/saddle"],
        "equalizer": ["equalizer/stl/links", "equalizer/stl"],
        "spread_tune": ["spread_tune/stl", "rack/stl", "short_lanes/stl"],
    }.get(folder, [folder + "/stl"])
    for n in (stem, bare):
        for w in where:
            if (GRIP / w / f"{n}.stl").exists():
                trial = folder in ("first_print", "lip_trial")
                return (
                    f"{'trial ' if folder == 'first_print' else 'sample '}{n}"
                    if trial
                    else n
                ), GRIP / w / f"{n}.stl"
    return stem, None


@cache
def bodies(project):
    """[(name in the 3MF, part, source STL, distance to it)]. rack_print closes the two guard holes with a 0.16 mm layer on purpose."""
    out = []
    for name, mesh in objects(GRIP / project):
        part, stl = identify(project, name)
        out.append((name, part, stl, apart(mesh, trimesh.load(stl)) if stl else None))
    return out


def printed(projects, errors):
    """{option: Counter} of parts, after checking each body against the STL its name claims."""
    out = {}
    for r in projects:
        path = GRIP / r["path"]
        if sha256(path.read_bytes()).hexdigest() != r["sha256"]:
            errors.append(f"{r['path']}: file changed since projects.csv")
        for name, part, stl, gap in bodies(r["path"]):
            out.setdefault(r["option"], Counter())[part] += int(r["copies"])
            if stl is None:
                if (
                    name != "pin_fit_coupon.stl"
                ):  # drawn inside first_print/build.py, throwaway
                    errors.append(f"{r['path']}: no source STL for {name}")
            elif gap > (0.25 if part.endswith("_guard") else 0.01):
                errors.append(
                    f"{r['path']}: {name} differs from {stl.relative_to(GRIP.parent)} by {gap:.2f} mm"
                )
    return out


# ---------------------------------------------------------------- what the build needs
def needed(links, saddle, spread):
    """Installed printed parts. Tools and test pieces are not in here."""
    n = Counter()
    for name, p in data("kit/parts.json")["parts"].items():
        if p.get("part_stl"):
            n[
                Path(p["part_stl"]).stem
                if name != "palm_core"
                else {"stock": "palm_core_print", "thick": "palm_core_plus_print"}[
                    saddle
                ]
            ] += 1
    n.update(
        {
            "sheath_adapter": 1,
            "sheath_cap": 2,
            "stand_base": 1,
            "upright_slotted": 1,
            "wrist_comb": 1,
            "comb_front": 1,
            "comb_middle": 1,
            "comb_rear": 1,
            "control_panel": 1,
            "board_spacer": 4,
        }
    )
    n.update({k: p["quantity"] for k, p in data("rack/rack.json")["parts"].items()})
    lanes = data("short_lanes/parts.json")["parts"]
    n["line_hood"] += lanes["line_hood"]["quantity"]
    if spread == "spring":
        n.update(
            {
                k: p["quantity"]
                for k, p in lanes.items()
                if k.startswith(("spread_", "preload_"))
            }
        )
    else:
        n.update({"link_base": 4, "link_lid": 4, "link_shuttle": 4, "fork": 4})
    mirrored = data("equalizer/interface.json")["lanes"]["mirrored"]
    for f in FINGERS:
        for part in (*CHIRAL, "cap"):
            n[f"splitter {'mirrored' if f in mirrored else 'standard'} {part}"] += 1
    n["link_drive"] += 8
    return n


def compare(supply, demand):
    short = {k: v - supply[k] for k, v in demand.items() if supply[k] < v}
    return short, {k: v - demand[k] for k, v in supply.items() if v > demand[k]}


def stock(printed_by_option, chosen):
    s = Counter(printed_by_option.get("always", {}))
    s.update(printed_by_option.get("splitter_lot", {}))
    if "elastic" in chosen:
        s.update(printed_by_option.get("elastic_lot", {}))
    for o in chosen:
        s.update(printed_by_option.get(o, {}))
    if "reuse" in chosen:
        for b in ("proximal", "middle", "distal"):
            s[f"index_{b}"] += s.pop(f"trial index_{b}", 0)
    return +s


# ---------------------------------------------------------------- fasteners, counted from the joints
def fasteners():
    n = Counter()

    def joint(count, *items):
        for i in items:
            n[i] += count

    def holes(path, use, key="use"):
        return sum(r[key].startswith(use) for r in rows(path))

    rack = {k: p["quantity"] for k, p in data("rack/rack.json")["parts"].items()}
    drives, trays = rack["large_cradle"] + rack["small_cradle"], 6
    joint(2 * drives, "M3x16", "M3 washer", "M3 nut")  # feet
    joint(2 * drives + 2 * trays, "M3x8")  # guards, tray lids
    joint(4 * rack["large_cradle"], "M3x10", "M3 washer")  # ears
    joint(4 * rack["large_drum"], "M2x10", "M2 nut")  # round horns
    joint(2 * rack["small_cradle"], "M2x8", "M2 washer")  # ears
    joint(2 * rack["small_drum"], "M2x6")  # two-arm horns
    joint(2 * 4, "M2x6")  # spring covers. The elastic lanes have none
    joint(2 * trays, "M2x10")  # loop posts
    joint(trays, "M3x12", "M3 nut")  # tray front
    joint(trays, "M3x20", "M3 nut")  # tray rear, through the hood
    joint(2 * rack["port_single"], "M3x12", "M3 nut")
    joint(rack["port_single"], "M2x5 cup")
    joint(
        holes("bench_fit/holes.csv", "beam"),
        "M3x20",
        "M3 washer",
        "M3 washer",
        "M3 nut",
    )
    joint(holes("bench_fit/holes.csv", "rail"), "M3x16", "M3 washer", "M3 nut")
    joint(holes("bench_fit/holes.csv", "glide"), "M2x12", "M2 nut")
    joint(
        4 * len(data("equalizer/interface.json")["screws_M3_through"]["xy"]),
        "M3x30",
        "M3 nut",
    )
    joint(4, "M3x8", "M3 washer", "M3 nut")  # fixed line of each splitter
    joint(4 + 4, "M3x10")  # adapter to palm, caps
    joint(2, "M3x20")  # upper stand screws
    joint(2, "M3x25")  # lower stand screws, through the wrist comb
    joint(2, "M3x25", "M3 nut")  # upright to base
    joint(holes("power_value/installed/drill.csv", "board spacer"), "M3x16")
    joint(
        holes("power_value/installed/drill.csv", "control panel")
        + holes("bench_fit/holes.csv", "screw to"),
        "4x30 wood",
    )
    joint(holes("bench_fit/holes.csv", "pilot"), "4x16 wood")
    for name in data("kit/parts.json")["parts"]:
        for end, item in {
            "_play_screw": "M2x5 cup",
            "_splay_lock": "M3x4 cone",
            "assist_clamp_screw": "M2x8 button",
        }.items():
            n[item] += name.endswith(end)
        n["M2x4 cup"] += bool(
            re.search(r"_return_clamp$|_link_clamp\d$|^thumb_clamp_screw$", name)
        )
        n["M2x16"] += name.startswith("thumb_bolt")
        n["M2 nut"] += name.startswith("thumb_nut")
    return +n


def installed_metal():
    """{(diameter, length): count} of the pins and set screws, measured on the solids of the hand STEP."""
    from OCP.Bnd import Bnd_OBB
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer

    reader = STEPControl_Reader()
    reader.ReadFile(str(GRIP / "kit/right_hand_14.step"))
    reader.TransferRoots()
    e, solids = TopExp_Explorer(reader.OneShape(), TopAbs_SOLID), []
    while e.More():
        g, b = GProp_GProps(), Bnd_OBB()
        BRepGProp.VolumeProperties_s(e.Current(), g)
        BRepBndLib.AddOBB_s(e.Current(), b)
        c = g.CentreOfMass()
        solids.append(
            (
                [c.X(), c.Y(), c.Z()],
                sorted(2 * h for h in (b.XHSize(), b.YHSize(), b.ZHSize())),
            )
        )
        e.Next()
    centres, out = np.array([c for c, _ in solids]), {}
    for name, p in data("kit/parts.json")["parts"].items():
        if p["group"] in ("pin", "steel"):
            gap = np.linalg.norm(centres - p["center_mm"], axis=1)
            assert gap.min() < 0.01, name
            size = solids[int(gap.argmin())][1]
            out[name] = (round(size[1], 1), round(size[2], 1))
    return out


# ---------------------------------------------------------------- the two together
def mirror_errors():
    """The index splitter must be a true reflection, and must not be a standard part turned round."""
    out = []
    for part in (*CHIRAL, "cap"):
        a, b = (
            trimesh.load(GRIP / f"equalizer/stl/{s}/{part}.stl")
            for s in ("standard", "mirrored")
        )
        r = a.copy()
        r.vertices = r.vertices * [-1, 1, 1]
        if apart(r, b) > 0.01:
            out.append(
                f"splitter {part}: the mirrored STL is not a reflection of the standard one"
            )
        if (apart(a, b) < 1) != (part == "cap"):
            out.append(f"splitter {part}: handedness is not as expected")
    x = data("equalizer/interface.json")["lanes"][
        "rack_x_z_of_tube_exits_from_drum_line_height"
    ]
    line = data("equalizer/interface.json")["lanes"]["rack_x_of_drum_line"]
    outward = {f: x[f]["main"][0] > line[f] for f in FINGERS}
    if outward != {"index": False, "middle": True, "ring": True, "little": True}:
        out.append(f"splitter main tube leaves on the wrong side: {outward}")
    return out


def tongues(supply):
    """Break-link tongues that several positions share but the plates make once. {(use, lead MPa): {width: short}}"""
    out = {}
    for mpa, widths in {
        "160 MPa": (2.4, 1.8),
        "220 MPa": (1.6, 1.0),
    }.items():  # assist, main. equalizer/README.md
        want = Counter({f"link_hand_{w}": 4 for w in widths})
        out["splitters", mpa] = compare(supply, want)[0]
    webs, ideal = (
        data("spread_tune/parts.json")["webs"],
        data("spread_tune/report.json")["web_mm"],
    )
    inside = data("spread_tune/parts.json")["fork_inside"]
    for mpa in (
        "160 MPa",
        "220 MPa",
    ):  # nearest break force, as next_web in spread_tune/bench.py
        want = Counter(
            "tongue_"
            + f"{min(webs, key=lambda w: abs(1 / (inside - w) - 1 / (inside - ideal[f][mpa]))):.2f}".replace(
                ".", "p"
            )
            for f in FINGERS
        )
        out["elastic spreads", mpa] = compare(supply, want)[0]
    return out


def audit(projects=None, metal=True):
    errors, projects = [], projects or rows("delivery/projects.csv")
    made, builds = printed(projects, errors), {}
    expected_wheels = Counter({"wheel stand fork": 11, "wheel stand wheel": 11})
    if made.get("upright") != expected_wheels:
        errors.append("upright-only option must have 11 wheel and fork sets")
    for chosen in product(*OPTIONS.values()):
        supply, demand = stock(made, chosen), needed(*chosen)
        short, extra = compare(supply, demand)
        builds[chosen] = dict(supply=supply, extra=extra)
        errors += [f"{'/'.join(chosen)}: {v} x {k} missing" for k, v in short.items()]
        errors += [
            f"{'/'.join(chosen)}: {v} x {k} printed twice"
            for k, v in extra.items()
            if demand[k] and v != SPARE.get(k)
        ]
        errors += [
            f"{'/'.join(chosen)}: {k} printed for another option"
            for k in extra
            if not demand[k] and any(needed(*c)[k] for c in product(*OPTIONS.values()))
        ]
    for k, bld in builds.items():
        if any(k.startswith("wheel stand") for k in bld["supply"]):
            errors.append("upright wheel parts counted for desk")
        want = data("refill/choice.json")
        lot = Counter()
        for width in (want["splitter"]["assist_mm"], want["splitter"]["main_mm"]):
            lot["link_hand_" + str(float(width))] += 4
        if "elastic" in k:
            for v in want["spread"].values():
                lot["tongue_" + f"{v:.2f}".replace(".", "p")] += 1
        short, _ = compare(bld["supply"], lot)
        if short:
            errors.append(f"short selected widths {k} {short}")
    errors += mirror_errors()

    for b in ("base", "proximal", "middle", "distal"):
        if (
            apart(
                *(
                    trimesh.load(GRIP / f"{d}/index_{b}.stl")
                    for d in ("first_print/stl", "kit/print")
                )
            )
            > 0.01
        ):
            errors.append(f"trial index_{b} is not the hand's part")
    walls = {
        p: settings(GRIP / p)["wall_loops"]
        for p in (
            "first_print/plates/2_index_finger.3mf",
            "delivery/plates/links.3mf",
            "kit/plates/links.3mf",
            "kit/plates/carriers.3mf",
            "kit/plates/palm_14.3mf",
        )
    }
    if list(walls.values()) != ["4", "4", "4", "6", "6"]:
        errors.append(f"wall counts changed: {walls}")

    count, listed = (
        fasteners(),
        {r["fastener"]: int(r["count"]) for r in rows("order/fasteners.csv")},
    )
    errors += [
        f"{k}: joints need {count[k]}, order/fasteners.csv says {listed.get(k, 0)}"
        for k in sorted(set(count) | set(listed))
        if count[k] != listed.get(k, 0)
    ]
    grip = (
        data("equalizer/interface.json")["body_mm"]["z"][1]
        + trimesh.load(GRIP / "rack/stl/eq_spacer.stl").extents[2]
        + 6
        + 2.4
    )  # beam top, nut
    if not 25 < grip <= 30:
        errors.append(
            f"splitter stack is {grip:.1f} mm, M3x30 no longer the right screw"
        )
    if metal:
        size = installed_metal()
        pins = Counter(v for k, v in size.items() if "pin" in k)
        if pins != {(2.0, 10.0): 3, (2.0, 12.0): 13, (2.0, 14.0): 2, (3.0, 10.0): 1}:
            errors.append(f"hand pins changed: {dict(pins)}")
        sets = Counter(
            v[1]
            for k, v in size.items()
            if re.search("clamp\\d?$|play_screw|splay_lock|thumb_clamp_screw", k)
        )
        if sets != {4.0: 23, 5.0: 4}:
            errors.append(f"set screw lengths changed: {dict(sets)}")

    stem = next(iter(builds))
    return dict(
        errors=errors,
        builds=builds,
        fasteners=count,
        left_in_pack={
            k: PACK[k] - v
            for k, v in sorted(count.items())
            if PACK.get(k) and PACK[k] - v <= 4
        },
        pack_unknown={k: v for k, v in count.items() if k in PACK and PACK[k] is None},
        not_for_this_build={
            k: builds[stem]["supply"][k]
            for k in ("wheel stand fork", "wheel stand wheel")
        },
        tongues=tongues(builds["reuse", "stock", "elastic"]["supply"]),
        splitter_stack_mm=round(grip, 1),
    )


def main():
    r = audit()
    for chosen, b in r["builds"].items():
        print(
            "/".join(chosen),
            sum(b["supply"].values()),
            "bodies. Not installed:",
            sum(b["extra"].values()),
        )
    for k in (
        "left_in_pack",
        "pack_unknown",
        "not_for_this_build",
        "tongues",
        "splitter_stack_mm",
    ):
        print(f"open, {k}:", r[k])
    print("ERRORS" if r["errors"] else "no errors", *r["errors"], sep="\n  ")
    return bool(r["errors"])


if __name__ == "__main__":
    raise SystemExit(main())
