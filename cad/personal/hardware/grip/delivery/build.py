"""Assemble the tracked hand revision and local offline viewer without a server."""

from __future__ import annotations

import csv
from concurrent.futures import ThreadPoolExecutor
from html import escape
from html.parser import HTMLParser
from io import StringIO
import json
from pathlib import Path
import os
import re
import shutil
import subprocess
import tempfile
from urllib.parse import unquote, urlsplit
from zipfile import ZipFile, ZIP_DEFLATED

from .plan import ROOT, HERE, plan

OUT = ROOT.parents[1] / "out"
BASE = "https://github.com/molinzhao27/AmazingHand/tree/main/"
PAGE = """<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>{}</title>
<style>
*{{box-sizing:border-box}}body{{margin:0 auto;color:#14322e;max-width:940px;font:16px/1.58 system-ui,sans-serif;padding:clamp(16px,4vw,48px);overflow-wrap:anywhere}}a{{color:#126451;text-underline-offset:3px}}img,svg{{max-width:100%;max-height:75vh;height:auto}}h1,h2,h3{{line-height:1.18;letter-spacing:-.02em}}h2{{margin-top:1.7em}}nav{{padding-bottom:16px;border-bottom:1px solid #bed1c4}}table,pre{{display:block;max-width:100%;overflow:auto;background:#f2f6f3;font-size:14px;border-collapse:collapse}}pre{{padding:12px}}td,th{{min-width:100px;border-bottom:1px solid #dee6e1;text-align:left;padding:9px}}td:last-child{{min-width:160px}}code{{font-size:.92em}}th{{background:#dcebe5}}
</style></head><body><nav><a href="{}">← Print guide</a></nav>{}</body></html>"""


def html_page(pair):
    src, dst = pair
    page = subprocess.run(
        ["pandoc", "-f", "gfm", "-t", "html5", "--wrap=none", str(src)],
        timeout=30,
        check=True,
        text=True,
        capture_output=True,
    ).stdout

    def url(m):
        value = m[2]
        path = urlsplit(value)
        if not path.path or path.scheme or path.netloc:
            return m[0]
        f = (src.parent / unquote(path.path)).resolve()
        if f.is_dir() and (f / "README.md").exists():
            f = f / "README.md"
        if f.is_relative_to(ROOT) and f.is_file():
            href = os.path.relpath(
                f.with_suffix(".html") if f.suffix == ".md" else f, src.parent
            )
        elif f.is_relative_to(ROOT.parents[3]):
            href = BASE + str(f.relative_to(ROOT.parents[3]))
        else:
            return m[0]
        if path.fragment:
            href += "#" + path.fragment
        return m[1] + escape(href, quote=True) + '"'

    page = re.sub(r'((?:href|src)=")([^"]+)"', url, page)
    dst.with_suffix(".html").write_text(
        PAGE.format(
            escape(src.parent.name.replace("_", " ")),
            os.path.relpath(ROOT.parent / "Start.html", src.parent),
            page,
        ),
        encoding="utf8",
    )


class Links(HTMLParser):
    def __init__(self, path):
        super().__init__()
        self.path = path
        self.feed(path.read_text())

    def handle_starttag(self, tag, attrs):
        for key, value in attrs:
            if key not in ("href", "src") or not value:
                continue
            u = urlsplit(value)
            if u.scheme or u.netloc or not u.path:
                continue
            if not (self.path.parent / unquote(u.path)).is_file():
                raise ValueError(f"Broken link in {self.path}: {value}")


def write(target):
    projects = plan()
    sheet = StringIO()
    writer = csv.DictWriter(sheet, fieldnames=list(projects[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(projects)
    if sheet.getvalue() != (HERE / "projects.csv").read_text():
        raise ValueError("Regenerate delivery/plan.py first")
    tracked = (
        subprocess.check_output(
            ["git", "ls-files", "-z", "--", "."], cwd=ROOT, timeout=20
        )
        .decode()
        .split("\0")
    )
    target.mkdir()
    docs = []
    for name in filter(None, tracked):
        src = ROOT / name
        if src.is_symlink() or src.suffix.lower() in {
            ".gcode",
            ".bin",
            ".elf",
            ".env",
            ".pyc",
        }:
            raise ValueError(name)
        dst = target / "grip" / name
        dst.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(src, dst)
        if src.suffix == ".md":
            docs.append((src, dst))
    shutil.copyfile(OUT / "Right-hand.html", target / "Right-hand.html")
    (target / "Start.html").write_text(
        (HERE / "start.template")
        .read_text()
        .replace("__DATA__", json.dumps(projects, ensure_ascii=False))
    )
    with ThreadPoolExecutor(4) as pool:
        list(pool.map(html_page, docs))
    for p in [target / "Start.html", *(d.with_suffix(".html") for _, d in docs)]:
        Links(p)
    for r in projects:
        assert (target / "grip" / r["path"]).is_file()
    return len(docs), len(projects)


def main():
    OUT.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=OUT) as temp:
        path = Path(temp) / "Bottle-hand"
        docs, jobs = write(path)
        pack = path.with_suffix(".zip")
        with ZipFile(pack, "w", compression=ZIP_DEFLATED, compresslevel=4) as z:
            for f in sorted(path.rglob("*")):
                if f.is_file():
                    z.write(f, f.relative_to(path.parent))
        with ZipFile(pack) as z:
            if z.testzip() is not None:
                raise RuntimeError("Archive check failed")
            print(
                len(z.namelist()),
                "files",
                docs,
                "guides",
                jobs,
                "projects",
                pack.stat().st_size,
                "bytes",
            )
        # Leave user notes and any additional files in the working folder alone.
        shutil.copytree(path, OUT / path.name, dirs_exist_ok=True)
        os.replace(pack, OUT / pack.name)


if __name__ == "__main__":
    main()
