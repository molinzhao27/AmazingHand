"""Build an exact section-test plate and check returns against a printed specimen.

No servo connection. Use from cad/personal with the project Python:
    python hardware/elastic/qualification.py --slice
    python hardware/elastic/qualification.py my_coupons.csv
"""

import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import tempfile

ROOT = Path(__file__).resolve().parent / "balanced"
G = 9.80665e-3  # N / gram
TOL = 0.10  # screening criterion only, see README
FIELDS = ("specimen", "width_mm", "layers", "dir", "mass_g", "gap_mm")


def reference(source):
    screen = json.loads((source / "screen.json").read_text())
    sections = {}
    for name, record in screen["digits"].items():
        for row in record["spans"]:
            key = row["layers"], row["width_mm"]
            entry = sections.setdefault(
                key,
                dict(
                    layers=key[0],
                    width_mm=key[1],
                    spans=[],
                    max_fist_N=0.0,
                    max_average_strain=0.0,
                    area_mm2=row["laid_mm2"],
                ),
            )
            entry["max_fist_N"] = max(entry["max_fist_N"], row["fist_N"])
            entry["max_average_strain"] = max(
                entry["max_average_strain"], row["strain_at_stop"]
            )
            entry["spans"].append(name + "_" + row["span"])
    targets = {}
    for i, ((layers, width), section) in enumerate(sorted(sections.items()), 1):
        name = f"coupon{i}_{layers}layers_{round(width * 100)}"
        section["target_slope_N"] = round(
            section["area_mm2"] * screen["assumed_linear_MPa"], 4
        )
        targets[name] = section
    return targets


def make(source):
    import slicing

    targets = reference(source)
    pairs = [(s["layers"], s["width_mm"]) for s in targets.values()]
    if not 1 <= len(pairs) <= 10:
        raise ValueError("split the specimen plate")
    with tempfile.TemporaryDirectory(prefix="hand_sections_") as tmp:
        folder = Path(tmp)
        files = slicing.coupon_files(folder, pairs)
        if [p.stem for p in files] != list(targets):
            raise ValueError("coupon labels do not match")
        old = slicing.HERE
        try:
            slicing.HERE = source
            report = slicing.plate("matched_coupons", files, folder)
        finally:
            slicing.HERE = old
    if (
        not report["project_clean"]
        or report["settings_not_taken"]
        or set(report["strands"]) != set(targets)
        or any(
            r["constant_sections"]["worst_error_pct"] > 5
            for r in report["strands"].values()
        )
    ):
        raise ValueError(report)
    (source / "coupon_report.json").write_text(
        json.dumps(dict(targets=targets, slicer=report), indent=2) + "\n"
    )
    with (source / "coupon_template.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(FIELDS)
        for name, item in targets.items():
            for phase, mass in [
                ("zero", 0),
                *[("load", "")] * 5,
                *[("unload", "")] * 5,
                ("released", 0),
            ]:
                w.writerow([name, item["width_mm"], item["layers"], phase, mass, ""])
    print(len(pairs), "sections", report["time"], report["grams"], "g")


def evaluate(rows, targets):
    """Compare net tensile force per strain, including loss on unloading."""
    groups = {name: {} for name in targets}
    for i, row in enumerate(rows, 2):
        name, phase = row["specimen"], row["dir"]
        if name not in targets or phase not in ("zero", "load", "unload", "released"):
            raise ValueError(f"row {i}: unknown specimen or direction")
        s = targets[name]
        if (float(row["width_mm"]), int(row["layers"])) != (s["width_mm"], s["layers"]):
            raise ValueError(
                f"row {i}: width or layer count does not match the specimen"
            )
        if not row["gap_mm"].strip():
            if phase in ("load", "unload") and row["mass_g"].strip():
                raise ValueError(f"row {i}: missing gap at load")
            continue
        mass, gap = float(row["mass_g"]), float(row["gap_mm"])
        if (
            not all(map(math.isfinite, (mass, gap)))
            or gap <= 0
            or mass < 0
            or ((phase in ("zero", "released")) != (mass == 0))
        ):
            raise ValueError(f"row {i}: invalid mass or gap")
        points = groups[name].setdefault(phase, {})
        if mass in points:
            raise ValueError(f"row {i}: repeated reading at same load and direction")
        points[mass] = gap

    report = {}
    for name, data in groups.items():
        if not data:
            report[name] = dict(status="untested")
            continue
        if set(data) != {"zero", "load", "unload", "released"} or len(data["load"]) < 4:
            raise ValueError(
                f"{name}: measure both zeroes and at least four loads each way"
            )
        if data["load"].keys() != data["unload"].keys():
            raise ValueError(f"{name}: use the same masses going up and down")
        spec = targets[name]
        relaxed = data["zero"][0.0]
        seen = []
        for phase in ("load", "unload"):
            last = relaxed
            for mass, gap in sorted(data[phase].items()):
                if gap <= last:
                    raise ValueError(f"{name}: gap must increase with load")
                last = gap
                strain = gap / relaxed - 1
                force = mass * G
                slope = force / strain
                seen.append(
                    (strain, force, slope, abs(slope / spec["target_slope_N"] - 1))
                )
        strain, force, slope, err = zip(*seen)
        set_fraction = data["released"][0.0] / relaxed - 1
        issues = []
        if max(force) < spec["max_fist_N"]:
            issues.append("does not cover calculated full-curl force")
        if max(strain) > 0.40:
            issues.append("over 40% strain, stop and discard")
        if max(err) > TOL:
            issues.append("force or hysteresis outside trial band")
        if abs(set_fraction) > 0.01:
            issues.append("permanent set over 1%")
        report[name] = dict(
            status="investigate" if issues else "coupon only",
            problems=issues,
            median_MPa=round(statistics.median(slope) / spec["area_mm2"], 2),
            max_error_pct=round(100 * max(err), 2),
            permanent_set_pct=round(100 * set_fraction, 2),
            peak_N=round(max(force), 3),
        )
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--folder", type=Path, default=ROOT)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--slice", action="store_true")
    mode.add_argument("readings", nargs="?", type=Path)
    opts = parser.parse_args()
    if opts.slice:
        make(opts.folder)
        return
    with opts.readings.open(newline="") as f:
        data = evaluate(csv.DictReader(f), reference(opts.folder))
    print(json.dumps(data, indent=2))
    if not all(r["status"] == "coupon only" for r in data.values()):
        raise SystemExit("Incomplete or outside trial band. Keep hand disconnected.")


if __name__ == "__main__":
    main()
