"""What the weights do on every line. Plain arithmetic with guessed friction, nothing measured.

    python pulls.py                      reads inputs.json, writes pulls.json and pulls.csv
    python pulls.py --inputs mine.json   same for other weights, printed only. Exit code 1 if a cap is passed
"""

import argparse
import json
from math import cos, radians, sin
from pathlib import Path

import upright as u

G = u.G
PLY_RHO = 0.65e-3                      # g/mm3
FORK_WHEEL_G = 12.0                    # both prints and three screws
MU_SLIDE = {"waxed": 0.2, "plain": 0.4, "bad": 0.6}


def load(path=u.HERE / "inputs.json"):
    d = json.loads(Path(path).read_text())
    for s in d["stages_g"]:
        s["grams"] = {n: float(s.get("lines", {}).get(n, s[u.kind(n)])) for n in u.LINES}  # "lines" overrides single lines
    return d


def table(grams):
    """N at the wrist while the line creeps towards the weight (least) and while a finger is pushed open (most, anywhere on the line)."""
    out = {}
    for n in u.LINES:
        t = grams[n] / 1000 * G
        out[n] = {"grams": grams[n], "hanging_N": round(t, 2), "wrist_least_N": round(t * u.share(n, "adverse"), 2), "wrist_guess_N": round(t * u.share(n, "nominal"), 2),
                  "most_N": round(t / u.share(n, "adverse"), 2), "cap_N": u.CAP[u.kind(n)], "ok": t / u.share(n, "adverse") <= u.CAP[u.kind(n)]}
    return out


def slide_g():
    s = u.SLIDE
    return (s[1] - s[0]) * (s[3] - s[2]) * u.PLY * PLY_RHO + len(u.LINES) * FORK_WHEEL_G


def slide_forces(grams):
    """Pull towards the hand, pressure on the bed, and where the slide would tip. Bare line pulls forward and up, the drop pulls down."""
    ahead = up = down = tip = twist = 0.0
    for n in u.LINES:
        e, touch, off, wrap, yaw = u.bare(n)
        t = grams[n] / 1000 * G
        a = radians(90 - wrap)
        fy, fz = t * cos(a) * cos(radians(yaw)), t * sin(a)
        ahead, up, down = ahead + fy, up + fz, down + t
        twist += fy * u.WHEEL_X[n]
        # moment about the rear edge of the bed, + lifts the front of the slide
        tip += t * (u.BED[2] - off[1]) - fy * touch[2] + fz * (touch[1] - u.BED[2]) * 1.0
    weight = slide_g() / 1000 * G
    tip -= weight * ((u.SLIDE[2] + u.SLIDE[3]) / 2 - u.BED[2])
    press = weight + down - up
    return {"forward_N": round(ahead, 1), "on_the_bed_N": round(press, 1), "slides_if_friction_below": round(ahead / press, 2),
            "left_to_slide_N": {k: round(ahead - m * press, 1) for k, m in MU_SLIDE.items()}, "push_to_load_N": {k: round(ahead + m * press, 1) for k, m in MU_SLIDE.items()},
            "pin_pull_N": round(0.3 * 2 * ahead, 1), "front_lift_Nmm": round(tip), "load_centre_x_mm": round(twist / ahead, 1)}


def report(d):
    return {"status": d["status"], "stages": [{"name": s["name"], "total_g": sum(s["grams"].values()), "slide": slide_forces(s["grams"]), "lines": table(s["grams"])} for s in d["stages_g"]]}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--inputs", type=Path)
    a = ap.parse_args()
    out = report(load(a.inputs or u.HERE / "inputs.json"))
    if a.inputs is None:
        (u.HERE / "pulls.json").write_text(json.dumps(out, indent=1) + "\n")
        rows = [[s["name"], n, *q.values()] for s in out["stages"] for n, q in s["lines"].items()]
        u.f.write_csv(u.HERE / "pulls.csv", ["stage", "line", *out["stages"][0]["lines"][u.LINES[0]]], rows)
    for s in out["stages"]:
        print(s["name"], s["total_g"], "g", s["slide"])
        for n, q in s["lines"].items():
            print("  ", n, q)
    return 0 if all(q["ok"] for s in out["stages"] for q in s["lines"].values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
