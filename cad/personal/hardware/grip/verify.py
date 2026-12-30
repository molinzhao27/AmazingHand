"""Run each grip test suite with isolated imports, without launching the viewer.

From cad/personal run python -m hardware.grip.verify [kit study ...]. Heavy
slicing, the multi-minute sensitivity sweeps, and firmware have separate checks.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def run(suite):
    env = {
        **os.environ,
        "PYTHONPATH": str(ROOT),
        "OPENBLAS_NUM_THREADS": "1",
        "VECLIB_MAXIMUM_THREADS": "1",
    }
    try:
        p = subprocess.run(
            [
                sys.executable,
                "-m",
                "pytest",
                "--disable-warnings",
                "--tb=short",
                "-p",
                "no:cacheprovider",
                "-q",
                str(suite),
            ],
            cwd=ROOT,
            env=env,
            timeout=360,
            capture_output=True,
            text=True,
        )
    except subprocess.TimeoutExpired:
        return suite, False, "Timed out after 360 s"
    return suite, p.returncode == 0, (p.stdout + p.stderr).strip()


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("folders", nargs="*")
    cli.add_argument("-j", type=int, default=2)
    args = cli.parse_args()
    suites = sorted(HERE.glob("*/test_*.py"))
    if args.folders:
        unknown = set(args.folders) - {f.parent.name for f in suites}
        if unknown:
            cli.error("No tests in " + str(sorted(unknown)))
        suites = [s for s in suites if s.parent.name in args.folders]
    if not suites or args.j < 1:
        cli.error("No tests selected or invalid job count")
    failed = []
    with ThreadPoolExecutor(args.j) as pool:
        for suite, ok, log in pool.map(run, suites):
            print(
                suite.parent.name,
                next(
                    (
                        s
                        for s in reversed(log.splitlines())
                        if " passed" in s or " failed" in s
                    ),
                    log.splitlines()[-1] if log else "no output",
                ),
                flush=True,
            )
            if not ok:
                print(log[-2500:], flush=True)
                failed.append(suite.stem)
    print(len(suites), "suites,", len(failed), "failed", *failed)
    return bool(failed)


if __name__ == "__main__":
    raise SystemExit(main())
