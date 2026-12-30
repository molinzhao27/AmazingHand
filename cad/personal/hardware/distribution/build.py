"""Rebuild or verify the distribution pack. Talks to no hardware.

    python build.py          rewrite netlist.csv, bom.csv, report.json, sheets and fault plot (about 10 s)
    python build.py --check  recompute everything and compare with the files on disk
"""
import csv
import io
import json
import sys

import circuit
import draw
import sim

HERE = circuit.HERE


def rounded(x):
    if isinstance(x, dict):
        return {k: rounded(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [rounded(v) for v in x]
    return round(x, 3) if isinstance(x, float) else x


def table(header, rows):
    f = io.StringIO()
    w = csv.writer(f, lineterminator="\n")
    w.writerow(header)
    w.writerows(rows)
    return f.getvalue()


def main(check):
    parts = circuit.build()
    n = circuit.numbers()
    ratings, _ = circuit.rating_checks(parts, n)
    cases, traces = sim.simulate()
    net_rows, bom = circuit.rows(parts)
    sheets = {"schematic_1_control": draw.control_sheet(parts), "schematic_2_channel": draw.channel_sheet(parts)}
    drawn = set().union(*(s.drawn for s in sheets.values()))
    checks = {"connections": circuit.connection_checks(parts), "numbers": circuit.number_checks(n), "ratings": ratings,
              "drawing": {"every drawn part exists in the netlist": drawn <= set(parts)},
              "simulation": {f"{k}: {v['case']}": all(v["pass"].values()) for k, v in cases.items()}}
    report = rounded({"status": circuit.D["status"], "numbers": n, "simulation": cases, "checks": checks})
    files = {"report.json": json.dumps(report, indent=1) + "\n", "netlist.csv": table(["net", "part", "pin"], net_rows),
             "bom.csv": table(["quantity", "part", "value or use", "references"], bom)}
    for name, sheet in sheets.items():
        f = io.StringIO()
        sheet.save(f)
        files[f"{name}.svg"] = f.getvalue()
    failed = [k for group in checks.values() for k, ok in group.items() if not ok]
    if check:
        failed += [f"{f} is out of date" for f, text in files.items() if (HERE / f).read_text() != text]
    else:
        for f, text in files.items():
            (HERE / f).write_text(text)
        draw.fault_plot(traces, HERE / "faults.png")
    print(f"{sum(len(g) for g in checks.values())} checks, {len(parts)} parts, {len(failed)} failed")
    for k in failed:
        print("FAILED:", k)
    return bool(failed)


if __name__ == "__main__":
    sys.exit(main("--check" in sys.argv))
