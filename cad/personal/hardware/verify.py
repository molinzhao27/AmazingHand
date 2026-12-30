"""Cross-check the saved hand, board and print files. No slicer, network or devices.

From cad/personal: python -m hardware.verify [--cad] [--tests] [--package]
A successful check means a consistent design package, never a working mechanism.
"""

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import csv
from hashlib import sha256
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
from zipfile import ZipFile

H = Path(__file__).resolve().parent
ROOT = H.parent


def read(stem):
    return json.loads((H / (stem + ".json")).read_text())


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def require(ok, what):
    if not ok:
        raise ValueError(f"Recheck {what}")


def verify_hand():
    parts = read("assembly/hand_10")["parts"]
    groups = Counter(p["group"] for p in parts.values())
    step = digest(H / "assembly/hand_10.step")
    access = read("access/audit")
    motion = read("assembly/interference")
    sim = read("dynamics/trajectory")
    replay = read("elastic/balanced/replay")
    cover = read("assembly/cover_fit")
    ports = read("assembly/hand_10")["wrist_ports_xz_mm"]
    require(
        groups
        == motion["parts"]
        == dict(frame=1, carrier=6, link=14, pin=14, steel=32),
        "part counts",
    )
    require(
        len(ports) == 10
        and set(ports)
        == set(motion["range_relative_rest_mm"])
        == set(sim["peak_line_N"]),
        "lines",
    )
    require(
        sorted(ports.values()) == read("bench/manifest")["interface"]["ports"]["xz"],
        "wrist",
    )
    require(
        access["step_sha256"] == step == sim["step_sha256"] and not access["failed"],
        "fastener access or trajectory",
    )
    require(
        sim["model_sha256"] == digest(H / "dynamics/trimmed.xml"), "trajectory model"
    )
    require(
        read("stiffness/results")["mesh_sha256"]
        == digest(H / "assembly/stl/palm_10.stl"),
        "frame mesh",
    )
    require(
        not motion["interferences"] and motion["evaluated"]["poses"] >= 193,
        "rigid motion",
    )
    require(
        min(row["bound_mm"] for row in motion["worst_cord_to_part"].values()) > 0,
        "cord clearance",
    )
    require(
        len(cover) == 8 and all(not r["escaped_mm3"] for r in cover.values()),
        "skin containment",
    )
    require(abs(cover["straight"]["size_mm"][1] - 199) < 0.5, "straight length")
    require(
        read("dynamics/report")["pass"]
        and not sim["overlaps"]
        and sim["counts"]["poses"] >= 103,
        "MuJoCo",
    )
    require(
        not replay["intersections"] and replay["checks"]["poses"] >= 294,
        "balanced replay",
    )
    require(all(read("synchronizer/fingers")["checks"].values()), "spring cartridge")
    require(
        read("trials/report")["all_checks_pass"]
        and read("pose_gauge/report")["all_checks_pass"],
        "index trial",
    )
    gauge = read("pose_gauge/gauge")
    refs = {
        "travel": "wear/travel.json",
        "postures": "assembly/postures.json",
        "hand": "assembly/hand_10.step",
        "trial_foot": "trials/trials.step",
        "interfaces": "interfaces.json",
        "guides": "assembly/guide_paths.json",
        "links": "dynamics/links.json",
        "loads": "transmission/budget.json",
    }
    require(
        {k: digest(H / v)[:16] for k, v in refs.items()} == gauge["sources_sha256_16"],
        "pose card source files",
    )
    for pose, pull in [("rest", 4.95), ("fist", 24.13)]:
        require(
            round(gauge["poses"][pose]["line_from_straight"], 2) == pull, f"{pose} pull"
        )
    bores = read("passage/report")
    stls = [ROOT / p["stl"] for p in parts.values() if "stl" in p]
    require(
        len(stls) == 21
        and bores["stl_sha256_16"] == {p.stem: digest(p)[:16] for p in stls},
        "passage meshes",
    )
    require(len(bores["passages"]) == 93, "passage count")
    for p in bores["passages"]:
        require(
            not p["support_inside"] and p["fits_sliced_mm"] >= p["holds_mm"],
            p["passage"],
        )
    m = read("printing/report")
    require(
        abs(m["dry_hand_g"] - m["petg_g"] - m["steel_envelopes_g"]) < 0.02, "dry mass"
    )
    require(
        abs(
            sum(m["plates"][k]["part_grams"] for k in ("links", "carriers", "palm_10"))
            - m["petg_g"]
        )
        < 0.03,
        "plastic mass",
    )
    print(
        f"67 solids, 10 lines, 93 passages. Sliced hand {m['dry_hand_g']} g before wrist and soft parts."
    )


def verify_layout():
    import ezdxf

    with (H / "layout/holes.csv").open(newline="") as f:
        holes = list(csv.DictReader(f))
    require(len(holes) == 62, "hole count")
    for part, count, x0, y0, width, length in (
        ("board", 25, -200, -55, 400, 820),
        ("shelf", 37, -186, 52, 372, 282),
    ):
        model = ezdxf.readfile(H / f"layout/{part}.dxf")
        drawing = model.modelspace()

        def at(x, y, d):
            return (round(x, 3), round(y, 3), round(d, 3))

        actual = Counter(
            at(c.dxf.center.x, c.dxf.center.y, 2 * c.dxf.radius)
            for c in drawing.query("CIRCLE")
        )
        expected = Counter()
        for r in holes:
            if r["part"] != part:
                continue
            x, y, d = at(
                *(float(r[k]) for k in ("rack_x_mm", "rack_y_mm", "diameter_mm"))
            )
            expected[x, y, d] += 1
            require(
                at(float(r["from_left_mm"]) + x0, float(r["from_motor_end_mm"]) + y0, d)
                == (x, y, d),
                r,
            )
        require(
            model.units == 4 and len(actual) == count and actual == expected,
            part + " drawing holes",
        )
        corners = {(x0 + i * width, y0 + j * length) for i in (0, 1) for j in (0, 1)}
        ends = Counter(
            tuple(p)[:2]
            for line in drawing.query("LINE")
            for p in (line.dxf.start, line.dxf.end)
        )
        require(ends == Counter({p: 2 for p in corners}), part + " outline")
    fit = read("desk_fit/report")
    require(
        fit["all_ok"]
        and all(fit["files"].values())
        and read("drum_test/report")["all_checks_pass"],
        "bench fit",
    )
    ports = read("assembly/hand_10")["wrist_ports_xz_mm"]
    budget = read("layout/budget")
    with (H / "layout/lines.csv").open(newline="") as f:
        lines = list(csv.DictReader(f))
    require(
        len(lines) == len(ports) and {r["channel"] for r in lines} == ports.keys(),
        "line IDs",
    )
    for r in lines:
        chan = r["channel"]
        require([float(r["wrist_x"]), float(r["wrist_z"])] == ports[chan], chan)
        cut = budget["first_cuts"][chan]
        require(
            [
                float(r[k])
                for k in (
                    "sheath_mm",
                    "hand_braid_rough_mm",
                    "drive_braid_rough_mm",
                    "spring_braid_rough_mm",
                )
            ]
            == [
                cut[k]
                for k in (
                    "sheath_mm",
                    "hand_braid_mm",
                    "drive_braid_mm",
                    "series_braid_mm",
                )
            ],
            chan + " cuts",
        )
        cases = budget["channels"]
        for case in cases:
            require(
                " & ".join(cases[case][chan]["issues"]) == r[case + "_issues"],
                chan + " " + case,
            )
        require(not r["nominal_issues"], chan + " nominal")
    require(
        abs(sum(float(r["sheath_mm"]) for r in lines) - 3935.7) < 0.1,
        "housing length in build sheet",
    )
    braid = [
        int(n)
        for r in lines
        for k, n in r.items()
        if k.endswith("braid_rough_mm") and int(n)
    ]
    require(sum(braid) == 11550 and len(braid) == 24, "braid lengths in build sheet")
    print(
        "62 drill positions, 10 sheath and 24 braid cuts match the CAD. Unpowered only."
    )
    for r in lines:
        if r["full_wrap_issues"]:
            print(f"Hold {r['channel']} at full wrap — {r['full_wrap_issues']}.")


def projects():
    """Map the expected plate object names to the current slicer reports."""
    plates = {}
    for folder, key in [
        ("printing", "report"),
        ("trials", "report"),
        ("desk", "plates"),
        ("layout", "printing"),
        ("lane", "printing"),
        ("relief", "slicing"),
        ("rail_test", "slicing"),
    ]:
        data = read(f"{folder}/{key}")
        if folder == "rail_test":
            data = {"rail_test": data}
        for name, row in data.get("plates", data.get("jobs", data)).items():
            require(all(row["checks"].values()) if "checks" in row else row["ok"], name)
            plates[H / f"{folder}/plates/{name}.3mf"] = row["parts"]
    from hardware.elastic.qualification import reference

    matched = read("elastic/balanced/coupon_report")
    require(
        reference(H / "elastic/balanced") == matched["targets"],
        "matched coupon sections",
    )
    strips = {
        k: v["slicer"] for k, v in read("elastic/balanced/screen")["digits"].items()
    }
    for folder, rows in (
        ("elastic", read("elastic/slicing")["plates"]),
        (
            "elastic/balanced",
            {
                **{"balanced_" + k: v for k, v in strips.items()},
                "matched_coupons": matched["slicer"],
            },
        ),
    ):
        for name, row in rows.items():
            require(
                row["project_clean"]
                and not row["settings_not_taken"]
                and not row.get("failed_checks"),
                name,
            )
            plates[H / f"{folder}/plates/{name}.3mf"] = list(row["strands"]) or [
                "hook_a",
                "hook_b",
            ]
    require(len(plates) == 47, "project count")
    return plates


def check_project(p, expected):
    with ZipFile(p) as z:
        cfg = json.loads(z.read("Metadata/project_settings.config"))
        require(cfg["printer_settings_id"] == "Anycubic Kobra X 0.4 nozzle", p)
        tpu = "elastic" in p.parts and p.stem != "hooks_petg"
        require(
            cfg["filament_type"] == ["TPU" if tpu else "PETG"], p.name + " material"
        )
        require(
            cfg["enable_support"]
            == str(int(p.stem in ("palm_10", "trial_thumb_heel"))),
            p.name + " supports",
        )
        for k, v in cfg.items():
            if re.search(
                r"^print_?host$|apikey|api_key|password|printhost_(user|port|cafile)|webui",
                k,
            ):
                require(
                    not any(v if isinstance(v, list) else [v]),
                    p.name + " printer connection",
                )
        names = []
        for f in z.namelist():
            require("gcode" not in f.lower(), p.name + " must have no G-code")
            if f.startswith("3D/Objects/") and f.endswith(".model"):
                names.append(re.sub(r"^\d+_", "", Path(f).name.split(".stl_")[0]))
                continue
            data = z.read(f)
            require(
                not any(
                    key in data for key in (b"/Users/", b"/private/", b"/var/folders/")
                ),
                p.name + " path",
            )
        require(
            Counter(names) == Counter(expected), f"{p.name} parts {names} vs {expected}"
        )
        require(z.testzip() is None, p.name + " CRC")


def verify_cad(plates):
    """Reopen STEP and compare each individual 3MF object with its print-oriented source."""
    import cadquery as cq
    from hardware.passage.check import on_bed, project_meshes
    from hardware.elastic import slicing

    parts = read("assembly/hand_10")["parts"]
    solids = cq.importers.importStep(str(H / "assembly/hand_10.step")).val().Solids()
    require(
        len(solids) == len(parts) and all(s.isValid() for s in solids), "STEP solids"
    )
    require(
        abs(
            sum(s.Volume() for s in solids)
            - sum(r["volume_mm3"] for r in parts.values())
        )
        < 2,
        "STEP volume",
    )
    stls = {}
    for folder in (
        "assembly",
        "trials",
        "rail_test",
        "desk",
        "splay",
        "return_tuning",
        "layout",
        "bench",
        "synchronizer",
        "lane",
        "relief",
        "release",
        "sheaths",
        "wear",
    ):
        for p in (H / folder / "stl").glob("*.stl"):
            if p.stem == "slider" and folder == "desk":
                continue
            require(p.stem not in stls, p.stem + " source ambiguous")
            stls[p.stem] = p
    for p in [
        ROOT / "digits/bench/pin_fit_coupon.stl",
        H / "elastic/hook.stl",
        H / "drum_test/dummy_servo.stl",
        *(H / "elastic/out").glob("trial_*.stl"),
        *(H / "elastic/balanced").glob("balanced_*.stl"),
    ]:
        stls[p.stem] = p
    count = 0
    with tempfile.TemporaryDirectory() as tmp:
        sys.path.insert(0, str(H / "elastic"))
        sections = read("elastic/balanced/coupon_report")["targets"].values()
        for short, pairs in [
            ("coupons", slicing.COUPONS),
            ("matched_coupons", [(r["layers"], r["width_mm"]) for r in sections]),
        ]:
            folder = Path(tmp) / short
            folder.mkdir()
            for f in slicing.coupon_files(folder, pairs):
                stls[(short, f.stem)] = f
        for p, names in plates.items():
            objects = project_meshes(p)
            require(len(objects) == len(names), p.name + " component count")
            for n, mesh in objects.items():
                key = re.sub(r"^\d+_|_copy$", "", n)
                if key in {"seat_b", "gate_b", "hook_b", "hook_a"}:
                    key = key[:-2]
                if p.stem in ("coupons", "matched_coupons"):
                    key = (p.stem, key)
                source = (
                    H / "desk/stl/slider.stl"
                    if key == "slider" and "desk" in p.parts
                    else stls[key]
                )
                on_bed(mesh, source)
                count += 1
    print(
        f"Reopened {len(solids)} valid STEP solids and matched all {count} project objects to source meshes."
    )


def tests():
    """Use fresh interpreters for legacy modules with the same local import names."""
    suites = [p for p in sorted(H.glob("*/test_*.py")) if p.parent.name != "pose_gauge"]

    def run(suite):
        result = subprocess.run(
            [sys.executable, "-m", "pytest", "-q", str(suite)],
            cwd=ROOT,
            timeout=360,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        print(
            f"{suite.stem} {result.stdout.strip().splitlines()[-1] if result.stdout else result.returncode}",
            flush=True,
        )
        if result.returncode:
            print(result.stdout[-3000:], flush=True)
        return result.returncode == 0

    with ThreadPoolExecutor(3) as pool:
        success = list(pool.map(run, suites))
    require(len(suites) >= 10 and all(success), "test suites")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--cad", action="store_true", help="Reopen STEP and match 3MF geometry"
    )
    parser.add_argument(
        "--tests", action="store_true", help="Run independent pytest suites"
    )
    parser.add_argument(
        "--package",
        action="store_true",
        help="Check geometry and make local archives from this checkout",
    )
    options = parser.parse_args()
    verify_hand()
    verify_layout()
    plates = projects()
    for p, expected in plates.items():
        check_project(p, expected)
    print(f"{len(plates)} offline Kobra X projects, no G-code.")
    if options.cad or options.package:
        verify_cad(plates)
    if options.tests:
        tests()
    if options.package:
        from hardware.deliver import package

        package(plates)


if __name__ == "__main__":
    main()
