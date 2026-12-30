"""Single source for the staged print list. Times and grams come from actual slice reports."""

import csv
import json
from pathlib import Path
from hashlib import sha256
from zipfile import ZipFile
import re

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent


def read(path):
    return json.loads((ROOT / path).read_text())


def plate(path, stage, label, copies=1, option="always"):
    p = ROOT / path
    k = p.stem
    folder = path.split("/")[0]
    if folder in ("short_lanes", "spread_tune", "equalizer", "first_print"):
        s = read(folder + "/slicing.json")
        r = (s["jobs"] if "jobs" in s else s["plates"])[k]
    elif folder == "rack_print":
        r = read(folder + "/report.json")["plates"][k]
        copies = r["times_to_print"]
    elif folder == "wrist":
        r = read("wrist/report.json")["slice_" + k]
    elif folder == "pad":
        r = read("pad/slice.json")
    elif folder == "study":
        r = read("study/saddle/slice.json")
    elif folder == "lip_trial":
        r = read("delivery/samples.json")
    else:
        r = json.loads(p.with_suffix(".json").read_text())
    with ZipFile(p) as z:
        if not any(n.lower().endswith(".model") for n in z.namelist()) or any(
            "gcode" in n.lower() for n in z.namelist()
        ):
            raise RuntimeError(f"Bad slicer package {path}")
    t = r.get("time_each", r.get("time"))
    seconds = sum(
        int(q) * {"h": 3600, "m": 60, "s": 1}[u]
        for q, u in re.findall(r"(\d+)\s*([hms])", t)
    )
    grams = r.get("grams_total", r.get("grams_each", r.get("grams")))
    if (
        not grams
        or not seconds
        or copies < 1
        or not all(r.get("checks", {}).values())
        or not r.get("pass", True)
    ):
        raise ValueError(path)
    return dict(
        stage=stage,
        description=label,
        copies=copies,
        option=option,
        grams_each=grams,
        seconds_each=seconds,
        path=path,
        sha256=sha256(p.read_bytes()).hexdigest(),
    )


def plan():
    rows = []

    def add(*a):
        rows.append(plate(*a))

    add("first_print/plates/1_lip_coupon.3mf", "01", "Pin fit and cord lip")
    add("first_print/plates/2_index_finger.3mf", "02", "Index, trial base and foot")
    add(
        "lip_trial/plate/samples.3mf",
        "03",
        "Destructive samples · three separate batches",
        3,
    )
    add(
        "kit/bench/heel_adapter.3mf",
        "03",
        "Heel adapter and both tube caps · retain for mounting",
    )
    add(
        "kit/bench/port_coupon.3mf",
        "03",
        "Tube port sample · clamp with a cap from the heel adapter",
    )
    add("wrist/plates/wrist_comb.3mf", "03", "Wrist guide and bore test")
    add("delivery/plates/links.3mf", "04", "Eleven remaining links", 1, "reuse")
    add("kit/plates/links.3mf", "04", "Fourteen new links", 1, "replace")
    add("kit/plates/carriers.3mf", "04", "Six-wall bases, carrier and tube clamp")
    add("kit/plates/palm_14.3mf", "04", "Open palm with internal support blockers")
    add("pad/palm_core.3mf", "04", "Original palm insert", 1, "stock")
    add(
        "study/saddle/palm_core_plus.3mf",
        "04",
        "Thicker insert · experimental",
        1,
        "thick",
    )
    add("kit/bench/stand_base.3mf", "05", "Stand base")
    add("wrist/plates/upright_slotted.3mf", "05", "Slotted upright")
    for name in ("front", "middle", "rear"):
        add(
            "wrist/plates/comb_" + name + ".3mf",
            "06",
            name.capitalize() + " guide comb",
        )
    add("fixture/plates/first_wheel.3mf", "07", "First fork and wheel", 1, "upright")
    add(
        "fixture/plates/idler_batch.3mf",
        "07",
        "Five fork and wheel sets · one spare overall",
        2,
        "upright",
    )
    add(
        "equalizer/plates/links.3mf",
        "08",
        "Release samples · repeat only after lot trials",
    )
    add(
        "refill/plates/splitter_tongues.3mf",
        "08",
        "Four pairs · select widths from measured breaks before use",
        1,
        "splitter_lot",
    )
    add("equalizer/plates/bench_bracket.3mf", "08", "Test bracket")
    for suffix, count in (("standard", 3), ("mirrored", 1)):
        for section in ("moving", "body"):
            add(
                f"equalizer/plates/{section}_{suffix}.3mf",
                "08",
                {"standard": "Regular", "mirrored": "Index"}[suffix]
                + " splitter · "
                + section,
                count,
            )
    for k in sorted(read("rack_print/report.json")["plates"]):
        add(
            "rack_print/plates/" + k + ".3mf",
            "09",
            k[3:].replace("_", " ").capitalize(),
        )
    add(
        "short_lanes/plates/spread_lane_first.3mf",
        "10",
        "Spring spread lane with hood",
        4,
        "spring",
    )
    add(
        "spread_tune/plates/soft_lane_first.3mf",
        "10",
        "Elastic spread lane with hood",
        4,
        "elastic",
    )
    add(
        "spread_tune/plates/break_test_set.3mf",
        "10",
        "Elastic release test samples",
        1,
        "elastic",
    )
    add(
        "refill/plates/spread_tongues.3mf",
        "10",
        "Four spread tongues · select widths from measured breaks before use",
        1,
        "elastic_lot",
    )
    add("delivery/plates/thumb_hoods.3mf", "10", "Two thumb hoods")
    add("power/plates/panel.3mf", "11", "Unpowered control panel and spacers")
    return rows


def save():
    data = plan()
    with (HERE / "projects.csv").open("w", newline="") as fp:
        w = csv.DictWriter(fp, fieldnames=list(data[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(data)
    return data


if __name__ == "__main__":
    save()
