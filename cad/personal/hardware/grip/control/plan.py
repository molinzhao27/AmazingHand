"""Does a whole sequence fit in the 30 s limit? Runs the real controller.cpp on a made-up clock. Moves nothing, opens no port.

./build.sh host && python3 plan.py                     the project's own fist: close, hold, open
python3 plan.py --file moves.txt --speed 200 --gap 3   your own lines: "index_flex 1550", "hold", "index_flex rest"

Exits with 1 if any row shown does not fit even with no hold. Speeds and pulses are examples, not approved limits.
"""

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
PLAN = HERE / ".build/plan"
US_PER_DEG = 2000 / 180  # nominal servo, not measured


def fist():
    """The simulated open-close-open sequence as pulses, around an invented 1500 us rest."""
    drums = json.loads((HERE.parent / "power/design.json").read_text(encoding="utf-8"))["servo"]
    seq = json.loads((HERE.parents[1] / "dynamics/trimmed.json").read_text(encoding="utf-8"))["trials"]["nominal"]
    at, moves = {}, []
    for stage in ("clear", "folded", "fist", "hold", "unfold_thumb", "open_fingers", "return"):
        if stage == "hold":
            moves.append("hold")
            continue
        for motor, mm in seq[stage]["input_mm_rel_rest"].items():
            servo = "MG996R" if motor.endswith("_flex") and motor != "thumb_flex" else "MG90S"
            us = round(math.degrees(max(mm, 0) / drums[servo]["drum_mm"]) * US_PER_DEG)
            if us != at.get(motor, 0):
                moves.append(f"{motor} {1500 + us if us else 'rest'}")
                at[motor] = us
    return moves


def check(moves, speed, gap_s):
    """(fits, words) for one speed and one delay before each command."""
    r = subprocess.run([str(PLAN), str(speed), str(round(gap_s * 1000))], input="\n".join(moves),
                       capture_output=True, text=True, timeout=60)
    if r.returncode:
        raise SystemExit(f"plan: {r.stdout.strip() or r.stderr.strip() or 'bad speed or gap'}")
    w = r.stdout.split()
    if w[0] == "ok":
        return True, f"fits. {w[1]} s with no hold, longest hold {w[3]} s"
    if w[0] == "refused":
        after = "opens with power on" if w[2] == "opened" else f"POWER CUT WHILE OPENING, {w[3]}"
        return False, f"DOES NOT FIT, even with no hold. Move {w[1]} refused, then {after}"
    return False, f"DOES NOT FIT, even with no hold. POWER CUT at move {w[1]}, {w[2]}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", type=Path, help="sequence to time. Leave out for the fist")
    ap.add_argument("--speed", type=int, nargs="+", default=[200, 400, 1000, 2000], help="us/s")
    ap.add_argument("--gap", type=float, nargs="+", default=[0, 3], help="seconds before each command. 0 = script")
    a = ap.parse_args()
    if not PLAN.exists():
        sys.exit("Run ./build.sh host first.")
    moves = a.file.read_text(encoding="utf-8").splitlines() if a.file else fist()
    print(f"{sum(m.split() != ['hold'] for m in moves if m.strip())} moves. Made-up clock, invented limits, no hardware.")
    good = True
    for speed in a.speed:
        for gap in a.gap:
            fits, words = check(moves, speed, gap)
            good &= fits
            print(f"  {speed:>5} us/s, {f'{gap:g} s apart' if gap else 'scripted':<10} {words}")
    return int(not good)


if __name__ == "__main__":
    sys.exit(main())
