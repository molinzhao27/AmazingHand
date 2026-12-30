"""Build a standalone HTML file from packed hand data and the local Three.js vendor files.

The studio normally shares the simulator's camera library. The portable
file embeds only the renderer, orbit controls, lighting and this project's
meshes. No new server, absolute paths, browser storage or controller access.
"""

from argparse import ArgumentParser
import base64
import gzip
import hashlib
import html
import json
from pathlib import Path

DIR = Path(__file__).resolve().parent
OUT = DIR.parents[1] / "out"
PACK = OUT / "hardware/viewer"
# Joined in this order into one module, for the installed and the portable page.
MODULES = ("motion.js", "remote.js", "glove.js", "bottle.js", "studio.js")


def scripts():
    return "\n".join((DIR / name).read_text() for name in MODULES)


def insert(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f"Expected one occurrence of {old[:60]}")
    return source.replace(old, new)


def data_block(key, blob):
    data = base64.b64encode(gzip.compress(blob, compresslevel=6, mtime=0)).decode()
    return f'<script id="payload-{key}" type="application/octet-stream">{data}</script>'


LOADER = """
async function embeddedBytes(key) {
  const el=document.getElementById('payload-'+key)
  const raw=atob(el.textContent)
  const bytes=new Uint8Array(raw.length)
  for(let i=0;i<raw.length;i++)bytes[i]=raw.charCodeAt(i)
  const stream=new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))
  return new Response(stream)
}
async function moduleURL(key,dependency) {
  let text=await (await embeddedBytes(key)).text()
  if(key==='module')text=text.replaceAll("'./three.core.js'",JSON.stringify(dependency))
  if(key==='orbit')text=text.replaceAll("'three'",JSON.stringify(dependency))
  return URL.createObjectURL(new Blob([text],{type:'text/javascript'}))
}
const coreUrl=await moduleURL('core')
const moduleUrl=await moduleURL('module',coreUrl)
const orbitUrl=await moduleURL('orbit',moduleUrl)
const T=await import(moduleUrl)
const {OrbitControls}=await import(orbitUrl)
for(const url of [orbitUrl,moduleUrl,coreUrl])URL.revokeObjectURL(url)
"""


def build(web, destination):
    vendor = web / "vendor"
    payload = []
    for key, name in (
        ("core", "three.core.js"),
        ("module", "three.module.js"),
        ("orbit", "OrbitControls.js"),
    ):
        payload.append(data_block(key, (vendor / name).read_bytes()))
    license_text = (vendor / "LICENSE").read_text()
    if "Copyright" not in license_text or "three" not in license_text.lower():
        raise ValueError("Need the matching Three.js license")
    scene = {}
    for name in ("hardware", "hand-bench"):
        data = (PACK / f"{name}.bin").read_bytes()
        info = json.loads((PACK / f"{name}.json").read_text())
        if len(data) != info["length"] or not hashlib.sha256(
            data
        ).hexdigest().startswith(info["revision"]):
            raise ValueError(f"Stale data for {name}")
        scene[name] = info
        payload.append(data_block(name, data))
    spec = scene["hardware"] | {"bench": scene["hand-bench"]}
    app = scripts()
    # Reuse only the self-contained, final studio-lighting function.
    source = (web / "look.js").read_text()
    mark = "export function studio(renderer, scene) {"
    light = source[source.index(mark) :].split("\n}", 1)[0] + "\n}"
    light = light.replace("export function studio(", "function studio(").replace(
        "THREE.", "T."
    )
    if any(
        t in light
        for t in [
            "import ",
            "fetch(",
            "window.",
            "document.",
            "location.",
            "</",
            "http:",
            "https:",
        ]
    ):
        raise ValueError("Expected just the studio lighting function")
    app = insert(app, "import * as T from 'three'", LOADER)
    app = insert(app, "import {OrbitControls} from './vendor/OrbitControls.js'", "")
    app = insert(app, "import {studio} from './look.js'", light)
    app = insert(
        app, "fetch('hardware.bin?rev='+spec.revision)", "embeddedBytes('hardware')"
    )
    app = insert(
        app,
        "fetch('hand-bench.bin?rev='+spec.bench.revision)",
        "embeddedBytes('hand-bench')",
    )
    if "fetch(" in app or "WebSocket" in app or "http:" in app:
        raise ValueError("Unexpected external asset")
    page = (DIR / "studio.html").read_text()
    page = insert(
        page,
        '<script type="importmap">{"imports":{"three":"./vendor/three.module.js"}}</script>',
        "<meta http-equiv=\"Content-Security-Policy\" content=\"default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline' blob:; img-src data: blob:; worker-src blob:\">"
        + '<meta name="referrer" content="no-referrer"><template id="three-license">'
        + html.escape(license_text)
        + "</template>",
    )
    page = insert(page, "/*SPEC*/", json.dumps(spec, separators=(",", ":")))
    page = insert(page, "/*APP*/", app)
    page = insert(
        page,
        '<script type="module">',
        "\n".join(payload)
        + """
<script>
window.addEventListener('unhandledrejection',function(e){
  const notice=document.getElementById('loading')
  notice.hidden=false
  notice.textContent='Use a recent browser with WebGL 2. '+String(e.reason)
})
</script>
<script type="module">""",
    )
    if any(t in page for t in ["/Users/", "127.0.0.1", "/home/", "/private/", "/tmp/"]):
        raise ValueError("Unexpected local reference")
    destination.write_text(page)
    print("Portable viewer", destination.name, destination.stat().st_size)


if __name__ == "__main__":
    ap = ArgumentParser(description=__doc__)
    ap.add_argument("--web", type=Path, required=True)
    ap.add_argument("--out", type=Path, default=OUT / "Right-hand.html")
    args = ap.parse_args()
    build(args.web, args.out)
