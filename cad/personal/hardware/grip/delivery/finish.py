"""Build and re-slice the plates that finish a hand after passing the index tests."""

from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import json
from hashlib import sha256
from tempfile import TemporaryDirectory

from ..channel_check import audit
from ..kit import plates as kit
from ...frames import write

HERE = Path(__file__).resolve().parent
GRIP = HERE.parent
OUT = HERE / "plates"
REUSE = ("index_proximal", "index_middle", "index_distal")


def sources():
    return {
        "index": (
            GRIP / "first_print/plates/2_index_finger.3mf",
            json.loads((GRIP / "first_print/slicing.json").read_text())["plates"][
                "2_index_finger"
            ],
        ),
        "links": (OUT / "links.3mf", json.loads((OUT / "links.json").read_text())),
        "carriers": (GRIP / "kit/plates/carriers.3mf", None),
        "palm_14": (GRIP / "kit/plates/palm_14.3mf", None),
    }


def main():
    OUT.mkdir(exist_ok=True)
    kit.BUILD.mkdir(exist_ok=True, parents=True)
    info = json.loads((GRIP / "kit/parts.json").read_text())
    for n in REUSE:
        info["groups"]["links"].remove(n)
    kit.plate("links", info, OUT)
    with TemporaryDirectory(dir=kit.BUILD) as path:
        root = Path(path)
        a, b = [root / f"hood_{k}.stl" for k in ("a", "b")]
        a.write_bytes((GRIP / "short_lanes/stl/line_hood.stl").read_bytes())
        b.write_bytes(a.read_bytes())
        row = kit.slicer.job("thumb_hoods", [a, b], False, root, False)
        if not all(row["checks"].values()):
            raise RuntimeError(row["checks"])
        write(OUT / "thumb_hoods.json", row)
        (OUT / "thumb_hoods.3mf").write_bytes(
            (root / "thumb_hoods/clean.3mf").read_bytes()
        )

    projects = sources()
    with audit.scratch() as root, ProcessPoolExecutor(6) as pool:
        details, rows, walls, _ = audit.measure_all(
            root, pool, projects=projects, assignment=dict.fromkeys(REUSE, "index")
        )
    bad = audit.problems(rows, walls)
    summary = dict(
        status="Slicer only. Inspect the three reused links. Replace a stressed or abraded link. Use the six-wall base from carriers.",
        reuse=REUSE,
        sources={
            str(p.relative_to(GRIP)): sha256(p.read_bytes()).hexdigest()
            for p, _ in projects.values()
        },
        slices=details,
        problems=bad,
        passages=rows,
        walls={n: [w for w in ws if w["verdict"] != "step"] for n, ws in walls.items()},
    )
    write(HERE / "finish.json", summary)
    print(len(rows), "runs checked.", bad)
    if bad:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
