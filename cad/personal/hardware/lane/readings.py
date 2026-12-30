"""Screen hand-pulled cable readings. No motor, force rating or pass-to-power decision."""

import argparse
import csv
import json
from math import exp, isfinite, log, radians
from pathlib import Path

HERE = Path(__file__).resolve().parent
HW = HERE.parent
NAMES = ("index_flex", "middle_flex")
FIELDS = ("rest_pull_n", "rest_ease_n", "peak_n", "full_mm", "released_mm")
MODES = ("bare", "covered")


def load(stem):
    return json.loads((HW / (stem + ".json")).read_text())


def screen():
    """What the complete route would need, under each assumed case."""
    cases = load("layout/budget")
    drums = load("drum_test/report")["channels"]
    result = {}
    for name in NAMES:
        base, full = (cases["channels"][k][name] for k in ("nominal", "full_wrap"))
        turn = radians(full["hand_turn_deg"] + full["sleeve_turn_deg"])
        ceiling = full["maximum_work_N"]
        force = full["hand_N"]
        mu = cases["assumptions"]["full_wrap"]["mu"]
        if abs(force * exp(turn * mu) - full["desk_N"]) > 0.001:
            raise ValueError("Rebuild layout budget before using this sheet")
        capacity = drums[name]["at_recommended"]
        available = capacity["left_after_losses_mm"] + drums[name]["need_mm"]
        if abs(base["upper_mm"] - drums[name]["need_mm"]) > 0.01:
            raise ValueError("Rerun the drum sweep after changing the route")
        result[name] = dict(
            geometry_mm=base["geometric_mm"],
            nominal_pull_N=base["desk_N"],
            full_wrap_pull_N=full["desk_N"],
            design_working_ceiling_N=ceiling,
            max_uniform_mu_full_wrap=round(log(ceiling / force) / turn, 4),
            max_hand_N_full_wrap_at_assumed_mu=round(ceiling / exp(turn * mu), 3),
            travel_after_drum_losses_mm=round(available, 2),
            modeled_reserve_mm=capacity["left_after_losses_mm"],
        )
    return result


def evaluate(rows):
    scenarios = screen()
    runs = {}
    for number, row in enumerate(rows, 2):
        if (
            set(row) != set(("channel", "mode", "cycle", *FIELDS))
            or None in row.values()
        ):
            raise ValueError(f"Line {number} needs the template columns")
        channel, mode = row["channel"], row["mode"]
        if (
            channel not in NAMES
            or mode not in MODES
            or row["cycle"] not in ("1", "2", "3", "4", "5")
        ):
            raise ValueError(f"Check the channel, mode and cycle on line {number}")
        vals = [row[k].strip() for k in FIELDS]
        if not any(vals):
            continue
        if not all(vals):
            raise ValueError(
                f"Record all fields on line {number}. For an aborted pull stop the trial and log the reason separately."
            )
        data = list(map(float, vals))
        pull, ease, peak, travel, _ = data
        if not all(map(isfinite, data)) or not (
            pull > 0 and ease >= 0 and peak >= max(ease, pull) and travel > 0
        ):
            raise ValueError(f"Impossible travel or force on line {number}")
        series = runs.setdefault((channel, mode), {})
        if row["cycle"] in series:
            raise ValueError(f"Repeated cycle on line {number}")
        series[row["cycle"]] = data
    results = {}
    for (channel, mode), series in sorted(runs.items()):
        pulls, eases, peaks, stroke, offset = zip(*series.values())
        budget = scenarios[channel]
        problems = []
        if max(peaks) >= 8:
            problems.append("Stop at 8 N on the hand line")
        if max(map(abs, offset)) > 0.5:
            problems.append("Return misses zero by more than 0.5 mm")
        if min(e / p for p, e in zip(pulls, eases)) < 0.5:
            problems.append("Less than half the pull available on easing")
        if len(series) < 5:
            problems.append("Partial series")
        if max(stroke) - min(stroke) > 1.5:
            problems.append("Travel spread over 1.5 mm")
        if min(stroke) < budget["geometry_mm"] - 1.5:
            problems.append(
                "Check the full curl pose and zero before comparing strokes"
            )
        # Line is marked at a board datum next to the future drive, not at the finger.
        # Allow commanded release slack and play, in addition to measured travel.
        remaining = budget["travel_after_drum_losses_mm"] - max(stroke) - 1.3
        if remaining < 1.0:
            problems.append("Under 1 mm left with slack, play and drum allowances")
        result = dict(
            cycles=len(series),
            peak_N=max(peaks),
            longest_mm=max(stroke),
            worst_return_mm=max(map(abs, offset)),
            estimated_reserve_mm=round(remaining, 2),
            investigate=problems,
        )
        results.setdefault(channel, {})[mode] = result
    for r in results.values():
        if "covered" in r:
            if "bare" not in r:
                r["covered"]["investigate"].append("Missing bare comparison")
            elif abs(r["covered"]["longest_mm"] - r["bare"]["longest_mm"]) > 1:
                r["covered"]["investigate"].append("Cover changes travel by over 1 mm")
    return results


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv_file", type=Path, nargs="?")
    file = ap.parse_args().csv_file
    if file:
        with file.open(newline="") as f:
            report = evaluate(csv.DictReader(f))
        if not report:
            raise SystemExit("Empty record. No measurements yet.")
        print(json.dumps(report, indent=2))
        if any(r["investigate"] for modes in report.values() for r in modes.values()):
            raise SystemExit("Check the flagged readings. Leave power disconnected.")
    else:
        print("Calculated scenarios only, no readings. Do not use as force settings.")
        print(json.dumps(screen(), indent=2))
