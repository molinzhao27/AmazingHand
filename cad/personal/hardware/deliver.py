"""Build two local archives, using only reviewed project paths and a portable viewer."""

import csv
from hashlib import sha256
from io import StringIO
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

H = Path(__file__).resolve().parent
ROOT = H.parent
REPO = ROOT.parents[1]
OUT = ROOT / "out"
BASE = H.relative_to(REPO).as_posix()
TRIAL = (
    "START.md",
    "trials/preview.png",
    "printing/plates/coupon.3mf",
    "trials/plates/trial_knuckle.3mf",
    "trials/plates/trial_finger.3mf",
    "build_guide/hand_assembly.pdf",
    *(
        "pose_gauge/" + n
        for n in (
            "pose_gauge.pdf",
            "pose_card.svg",
            "gauge.json",
            "limits.py",
            "projection.py",
            "reduce.py",
            "pulls_template.csv",
            "photo_template.csv",
        )
    ),
)


def start(full):
    folder = BASE if full else "hardware"
    photo = "renders/pair.png" if full else "trials/preview.png"
    extra = (
        ""
        if not full
        else """
    <h2>Complete prototype</h2>
    <p><a href="Right-hand.html">Explore the 3D hand and test bench</a> · <a href="@/README.md">Design notes</a> ·
    <a href="@/bom.csv">Staged parts list</a> · <a href="@/assembly/hand_10.step">Hand STEP</a> ·
    <a href="@/layout/ten_line_bench.glb">Bench GLB</a></p>
    <p><a href="@/lane/README.md">Unpowered cable test</a> · <a href="@/liner/pads_letter.pdf">Foam patterns</a> ·
    <a href="cad/personal/glove/out/glove_letter.pdf">Glove pattern</a> · <a href="@/REBUILD.md">Rebuild</a></p>
    <p>The full-wrap estimate for the middle finger exceeds the release budget. Measure the pull before considering motors.
    Alternate parts are separate experiments. Avoid printing the whole archive.</p>"""
    )
    title = "Right hand · 199 mm" if full else "First print · Right index"
    return (
        (
            """<!doctype html><html lang="en"><meta charset="utf-8">
    <meta name="viewport" content="width=device-width,initial-scale=1"><title>"""
            + title
            + """</title>
    <style>body{max-width:800px;margin:0 auto;padding:32px 5% 60px;color:#163638;background:#fafaf6;
    font:16px/1.6 system-ui,sans-serif}h1,h2{line-height:1.25;letter-spacing:-.03em;margin:.6em 0 .35em}
    h2{margin-top:1.5em;font-size:1.35rem}a{color:#006b63;text-underline-offset:3px;font-weight:560}
    img{display:block;width:100%;max-height:48vh;object-fit:contain;background:white;border-radius:8px}
    small{font:bold .8rem monospace;letter-spacing:.12em;color:#7f4316}li{padding:.15em 0}p{margin:.6em 0}
    @media print{img{max-height:5cm}}</style><main>
    <small>AMAZINGHAND &nbsp; / &nbsp; UNPOWERED PROTOTYPE</small><h1>"""
            + title
            + """</h1>
    <p>Read the <a href="@/START.md">index instructions</a> before printing. Keep motors disconnected.
    No physical tests have been performed.</p><img src="@/"""
            + photo
            + """" alt="Right hand prototype CAD">
    <h2>Begin with one finger</h2><p><a href="@/build_guide/hand_assembly.pdf">Assembly drawings</a> ·
    <a href="@/pose_gauge/pose_gauge.pdf">Pose gauge at 100%</a> · <a href="Index-parts.csv">Trial parts</a></p>
    <ol><li><a href="@/printing/plates/coupon.3mf">Pin fit coupon</a> — fit the dowel before printing more.</li>
    <li><a href="@/trials/plates/trial_knuckle.3mf">Knuckle and clamp foot</a></li>
    <li><a href="@/trials/plates/trial_finger.3mf">Three moving links</a></li></ol>
    <p>About 26 g PETG and 1 h 53 min on a Kobra X. Check the spool and bed settings before slicing.
    These projects contain no G-code.</p>
    <p><a href="@/pose_gauge/pulls_template.csv">Pull log</a> · <a href="@/pose_gauge/photo_template.csv">Photo measurements</a>
    — fill copies and keep the originals blank.</p>"""
            + extra
            + """</main></html>"""
        )
        .replace("@/", folder + "/")
        .encode()
    )


def stock():
    with (H / "bom.csv").open(newline="") as f:
        rows = csv.DictReader(f)
        buf = StringIO()
        writer = csv.DictWriter(
            buf,
            fieldnames=rows.fieldnames[:-1],
            extrasaction="ignore",
            lineterminator="\n",
        )
        writer.writeheader()
        writer.writerows(r for r in rows if r["assembly"] == "Index trial only")
        return buf.getvalue().encode()


def project(plates):
    # Do not glob the workspace. In particular, out/ can hold private image overlays.
    tracked = set(
        subprocess.check_output(["git", "ls-files", "-z"], cwd=REPO, timeout=25)
        .decode()
        .strip("\0")
        .split("\0")
    )
    names = {
        n
        for n in tracked
        if n.startswith((BASE + "/", "cad/personal/glove/"))
        and not n.endswith("/.gitignore")
    }
    names.update(
        "cad/personal/" + n
        for n in (
            "requirements.txt",
            "profile.json",
            "rig.py",
            "surface.py",
            "mechanism.py",
            "palm.py",
            "drape.py",
            "pattern.py",
            "components.py",
            "build_hand.py",
            "check_assembly.py",
            "check_palm.py",
            "digits/build_bench.py",
            "digits/render.py",
            "digits/digit.py",
            "digits/README.md",
            "digits/bench/pin_fit_coupon.stl",
            "assembly/hardware.json",
            "printing/check_slicing.py",
            "textile/prepare.py",
            "models/rest.stl",
            "models/curl.stl",
            "models/spread.stl",
        )
    )
    names.update(("LICENSE", "output/pdf/jig_alignment.pdf"))
    names.update(
        "Demo/AHSimulation/AHSimulation/AH_Right_5F_3S_Wrist/mjcf/assets/" + n + ".stl"
        for n in ("custom_servo_horn", "scs0009")
    )
    if missing := names - tracked:
        raise ValueError(f"Missing package files: {missing}")
    if {REPO / n for n in names if n.endswith(".3mf")} != set(plates):
        raise ValueError(
            "The set of tracked print projects differs from the verified set"
        )
    items = {n: REPO / n for n in names}
    items["cad/personal/README.md"] = (
        b"See [the ten-line hand](hardware/README.md). The earlier five-line build is excluded from this archive.\n"
    )
    items["Right-hand.html"] = OUT / "Right-hand.html"
    return items


def write_archive(dest, items):
    data_hash = {}
    with ZipFile(dest, "w", compression=ZIP_DEFLATED, compresslevel=6) as z:
        for name, source in sorted(items.items()):
            if (
                Path(name).is_absolute()
                or ".." in Path(name).parts
                or re.search(
                    r"(?i)(^|/)(img_|\.env|\.git|\.venv)|\.(gcode|pyc|heic|jpeg)$", name
                )
            ):
                raise ValueError(f"Unexpected path {name}")
            if isinstance(source, Path) and (
                not source.is_file() or source.resolve() != source
            ):
                raise ValueError(f"Not a regular project file: {name}")
            data = source if isinstance(source, bytes) else source.read_bytes()
            if name.endswith(".html") and any(
                k in data for k in (b"file:///", b"/Users/", b"/private/")
            ):
                raise ValueError(name)
            if name == "Start here.html":
                links = re.findall(r'(?:href|src)="([^"]+)"', data.decode())
                if missing := set(links) - items.keys():
                    raise ValueError(missing)
            data_hash[name] = sha256(data).hexdigest()
            z.writestr(ZipInfo(name), data, compress_type=ZIP_DEFLATED)
        z.writestr(
            ZipInfo("SHA256SUMS.txt"),
            "".join(f"{d}  {n}\n" for n, d in data_hash.items()),
        )
    with ZipFile(dest) as z:
        if len(z.namelist()) != len(data_hash) + 1:
            raise ValueError("Incomplete archive")
        for name, d in data_hash.items():
            if sha256(z.read(name)).hexdigest() != d:
                raise ValueError(name)
    print(
        f"{dest.name}: {len(data_hash)} files checked, {dest.stat().st_size / 1e6:.2f} MB",
        flush=True,
    )


def package(plates):
    OUT.mkdir(exist_ok=True)
    small = {"hardware/" + n: H / n for n in TRIAL}
    small["LICENSE"] = REPO / "LICENSE"
    with TemporaryDirectory(dir=OUT) as folder:
        created = []
        checks = ""
        for name, items in [
            ("Index-first.zip", small),
            ("Hand-10.zip", project(plates)),
        ]:
            items.update(
                {
                    "Index-parts.csv": stock(),
                    "Start here.html": start(items is not small),
                }
            )
            p = Path(folder) / name
            write_archive(p, items)
            checks += sha256(p.read_bytes()).hexdigest() + "  " + name + "\n"
            created.append(p)
        for p in created:
            p.replace(OUT / p.name)
        (OUT / "SHA256SUMS.txt").write_text(checks)
