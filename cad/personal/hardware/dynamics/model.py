"""Ten-line personal hand in MuJoCo: 14 finger hinges, 5 side hinges, pull-only lines.

Finger hinges, line guides and elastic path come from ../../mechanism.py and
../../digits/digit.py; side hinges from interfaces.py. ASSUMED is everything that
is not in the CAD. SI inside the model; angles are flexion / outward splay, with
MCP angles measured from the digit's own tab (index +10, thumb -12 deg against
the palm). Commands are mm of line reeled in from the calibrated rest pose.
"""

import argparse
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[1]), str(HERE.parents[1] / "digits")]
import interfaces as side  # noqa: E402
from digits import digit  # noqa: E402
from hardware.anchors import knot_y, extension_limit  # noqa: E402
from mechanism import dimensions  # noqa: E402

NAMES = side.NAMES
ACTUATORS = [f"{n}_flex" for n in NAMES] + [f"{n}_side" for n in NAMES]
MM = 1e-3
GRAVITY = {
    "palm_down": (0, 0, -1), "palm_up": (0, 0, 1), "fingers_up": (0, -1, 0),
    "fingers_down": (0, 1, 0), "thumb_up": (1, 0, 0), "thumb_down": (-1, 0, 0),
}
WEIGHTLESS = {"none": (0, 0, 0)}
ASSUMED = dict(
    print_density=0.0,  # kg/m3 override. Zero uses measured slicer output by part family.
    hold_n=2.0,  # flexor tension at rest, the README's tuning value
    elastic_ea_n=20.0,  # cord force per unit strain; stiffness = this / free length
    knot_offset_mm=0.0,  # offset from the actual knot bearing face
    side_return_nmm=30.0,  # inward torque of the side spring at rest
    side_rate_nmm_deg=0.3,  # and its rise per degree outwards
    line_n_per_mm=10.0,  # line, sheath and servo in series
    line_cap_n=15.0,  # tension limit of every line
    damping_time=0.06,  # s, joint damping / return stiffness. Sets all settle times.
)
STIFF_FRICTION = 'solreffriction="0.001 1" solimpfriction="0.9999 0.9999 0.001"'
COLOR = dict(index="0.33 0.57 0.75", middle="0.38 0.66 0.58", ring="0.80 0.62 0.35",
             little="0.72 0.45 0.47", thumb="0.55 0.50 0.72")


def vec(a):
    return " ".join(f"{v:.10g}" for v in np.ravel(a))


def quat(r):
    return vec(Rotation.from_matrix(r).as_quat()[[3, 0, 1, 2]])


def hinges(n):
    return [f"{n}_{j}" for j in (("mcp", "ip") if n == "thumb" else ("mcp", "pip", "dip"))]


def inertial(parts, y0, density):
    """Printed part plus its steel pins, about the pivot at y0. XML element."""
    mass, first, second = 0.0, np.zeros(3), np.zeros((3, 3))
    for name, p in parts.items():
        rho = (p["density_kg_m3"] if p["is_metal"] or not density else density) * 1e-9
        m = rho * p["volume_mm3"]
        c = np.array(p["centre_mm"]) - [0, y0, 0]
        mass += m
        first += m * c
        second += rho * np.array(p["inertia_mm5"]) + m * (c @ c * np.eye(3) - np.outer(c, c))
    c = first / mass
    i = (second - mass * (c @ c * np.eye(3) - np.outer(c, c))) * MM**2
    full = [i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2]]
    return f'<inertial mass="{mass:.8g}" pos="{vec(c * MM)}" fullinertia="{vec(full)}"/>', mass


def design(path=None, **assume):
    """All geometry and assumed numbers, before calibration."""
    unknown = set(assume) - set(ASSUMED)
    if unknown:
        raise ValueError(f"unknown assumption {sorted(unknown)}")
    a = SimpleNamespace(**{**ASSUMED, **assume})
    hinge, source = side.load(path)
    links = json.loads((HERE / "links.json").read_text())
    out = {}
    for n, d in dimensions().items():
        if [d.lengths, d.widths] != [links[n]["lengths_mm"], links[n]["widths_mm"]]:
            raise ValueError(f"{n}: links.json is stale, rerun links.py")
        dims = digit.Dims(d.lengths, d.widths)
        clamps = [(knot_y(n, dims) + a.knot_offset_mm, dims.line_r[0])] + [digit._clamp(dims, j) for j in range(dims.n)]
        h, t = hinge[n], hinge[n]["table"]
        spans = [side.fit(t[:, 0], t[:, k]) for k in (1, 2)]
        for (_, err), what in zip(spans, ("side", "flex")):
            if err > side.FIT_TOL:
                raise ValueError(f"{n}: {what} pull table cannot be matched ({err:.3f} mm)")
        out[n] = SimpleNamespace(
            name=n, hold_n=a.hold_n, frame=d.frame, dims=dims, rest=np.array(d.rest, float),
            curl=np.array(d.curl, float), dims_in=(d.lengths, d.widths), parts=links[n]["parts"],
            clamps=clamps,
            hinge=h, side_spans=spans[0][0], flex_spans=spans[1][0],
            fit_mm=[s[1] for s in spans],
        )
    return out, a, source


def path_mm(g, q, qs):
    """Flexor and side reel-in from rest to finger angles q and side angle qs."""
    flex = sum(digit.flexor_at(g.dims, j, g.rest[j])[0] - digit.flexor_at(g.dims, j, q[j])[0]
               for j in range(g.dims.n))
    return flex + float(side.pulls(g.flex_spans, qs)), float(side.pulls(g.side_spans, qs))


def xml(geo, a, cal=None, friction=0.0, gravity="palm_down", source=None):
    """cal: calibrate() output. None gives the bare linkage used to calibrate."""
    bodies, tendons, motors, palm_sites, qrest = [], [], [], [], []
    for n, g in geo.items():
        D, h = g.dims, g.hinge
        rgba = COLOR[n]
        names = ("side", *digit.names(D.n))
        groups = [{k: p for k, p in g.parts.items() if p["group"] == j} for j in range(1+D.n)]
        # --- line guides
        pivot = h["pivot"]
        flex_path, side_path = [], []
        carrier = []
        for what, spans, out in (("side", g.side_spans, side_path), ("flex", g.flex_spans, flex_path)):
            for i, (p, c) in enumerate(side.points(spans, h["axis"])):
                tag = f"{n}_{what}_eq{i}"
                palm_sites.append(f'<site name="{tag}_palm" pos="{vec((pivot + p) * MM)}"/>')
                carrier.append(f'<site name="{tag}" pos="{vec(c * MM)}"/>')
                out += [f'<site site="{tag}_palm"/>', f'<site site="{tag}"/>', '<pulley divisor="1"/>']
        side_path.pop()
        sites, elastics = [[] for _ in names], []
        for j in range(D.n):
            r = D.line_r[j]
            back, front = digit._guide_y(D, j)
            wrap = r - digit.CHANNEL_D / 2 + 0.5  # 1 mm cord riding on the tongue groove
            top = r * np.tan(np.radians(digit.DORSAL_SPLIT + 1))
            joint = hinges(n)[j]
            y = D.piv[j] - (D.piv[j - 1] if j else 0)
            sites[j] += [
                f'<site name="{joint}_f0" pos="{vec(np.array([0, y + back, -r]) * MM)}"/>',
                f'<site name="{joint}_e0" pos="{vec(np.array([0, y + back, r]) * MM)}"/>',
                f'<site name="{joint}_es" pos="{vec(np.array([0, y, 3 * r]) * MM)}"/>',
                f'<site name="{joint}_c0" pos="{vec([0, (g.clamps[j][0] - (D.piv[j - 1] if j else 0)) * MM, g.clamps[j][1] * MM])}"/>',
                f'<geom name="{joint}_drum" class="drum" size="{wrap * MM:.8g}" '
                f'fromto="{vec(np.array([-2, y, 0, 2, y, 0]) * MM)}"/>',
            ]
            sites[j + 1] += [
                f'<site name="{joint}_f1" pos="{vec(np.array([0, front, -r]) * MM)}"/>',
                f'<site name="{joint}_e1" pos="{vec(np.array([0, top, r]) * MM)}"/>',
                f'<site name="{joint}_c1" pos="{vec([0, (g.clamps[j + 1][0] - D.piv[j]) * MM, g.clamps[j + 1][1] * MM])}"/>',
            ]
            flex_path += [f'<site site="{joint}_f0"/>', f'<site site="{joint}_f1"/>']
            free = cal[n]["elastic_free_mm"][j] if cal else 1000.0
            k = cal[n]["elastic_n_mm"][j] if cal else 0.0
            elastics.append(
                f'<spatial name="{joint}_elastic" stiffness="{k / MM:.10g}" '
                f'springlength="0 {free * MM:.10g}" rgba="0.2 0.6 0.3 1">'
                f'<site site="{joint}_c0"/><site site="{joint}_e0"/>'
                f'<geom geom="{joint}_drum" sidesite="{joint}_es"/>'
                f'<site site="{joint}_e1"/><site site="{joint}_c1"/></spatial>')
        sites[0] = (
            [f'<geom name="{n}_base" class="look" type="box" rgba="0.3 0.35 0.36 1" '
             f'pos="{vec(np.array([0, -12, 0]) * MM)}" size="{vec(np.array([D.W[0] / 2, 4, D.R[0]]) * MM)}"/>']
            + sites[0])
        # --- bodies, distal to proximal
        text = ""
        for j in reversed(range(D.n)):
            end = (D.piv[j + 1] if j + 1 < D.n else D.tip) - D.piv[j]
            damp = a.damping_time * (cal[n]["elastic_n_mm"][j] if cal else 0) * D.line_r[j] ** 2 * MM
            y = D.piv[j] - (D.piv[j - 1] if j else 0)
            tip = f'<site name="{n}_tip" pos="{vec([0, end * MM, 0])}"/>' if j + 1 == D.n else ""
            body, _ = inertial(groups[j + 1], D.piv[j], a.print_density)
            limits = np.radians([extension_limit(n, j), D.flex_max[j] + digit.STOP_GAP])
            text = (
                f'<body name="{n}_{names[j + 1]}" pos="{vec([0, y * MM, 0])}">{body}\n'
                f'<joint name="{hinges(n)[j]}" axis="-1 0 0" range="{vec(limits)}" '
                f'damping="{damp:.6g}" frictionloss="{friction:.6g}" {STIFF_FRICTION}/>\n'
                f'<geom name="{n}_{names[j + 1]}" class="look" type="capsule" rgba="{rgba} 1" '
                f'fromto="{vec(np.array([0, 2, 0, 0, max(end - D.R[j], 3), 0]) * MM)}" size="{D.R[j] * MM * 0.9:.6g}"/>\n'
                + "\n".join(sites[j + 1]) + tip + "\n" + text + "</body>\n")
        body, _ = inertial(groups[0], 0.0, a.print_density)
        rate = a.side_rate_nmm_deg * MM * 180 / np.pi
        ref = -a.side_return_nmm * MM / rate
        r, t = g.frame[:3, :3], g.frame[:3, 3]
        # Carrier axes stay parallel to the world, so the hinge axis is the CAD one.
        bodies.append(
            f'<body name="{n}_side" pos="{vec(pivot * MM)}">\n'
            f'<joint name="{n}_side" axis="{vec(h["axis"])}" range="{vec(np.radians(h["limits"]))}" '
            f'stiffness="{rate if cal else 0:.8g}" springref="{ref:.8g}" damping="{a.damping_time * rate:.6g}" '
            f'frictionloss="{friction:.6g}" {STIFF_FRICTION}/>\n<inertial mass="1e-6" pos="0 0 0" diaginertia="1e-10 1e-10 1e-10"/>\n'
            + "\n".join(carrier)
            + f'\n<body name="{n}_base" pos="{vec((t - pivot) * MM)}" quat="{quat(r)}">{body}\n'
            + "\n".join(sites[0]) + "\n" + text + "</body></body>")
        palm_sites.append(
            f'<geom class="look" type="cylinder" size="0.0012" rgba="0.8 0.3 0.2 1" '
            f'fromto="{vec(np.r_[pivot - 9 * h["axis"], pivot + 9 * h["axis"]] * MM)}"/>')
        for what, path in (("flex", flex_path), ("side", side_path)):
            free, lo, hi = cal[n][what] if cal else (0, 0, 1)
            tendons.append(f'<spatial name="{n}_{what}">' + "".join(path) + "</spatial>")
            k = a.line_n_per_mm / MM
            motors.append((what, (
                f'<general name="{n}_{what}" tendon="{n}_{what}" biastype="affine" '
                f'gainprm="{-k * MM:.8g}" biasprm="{vec([k * free, -k, 0])}" '
                f'ctrlrange="{lo:.6g} {hi:.6g}" forcerange="{-a.line_cap_n:.6g} 0"/>')))
        tendons += elastics
        qrest += [0, *np.radians(g.rest)]
    motors = [v for w in ("flex", "side") for k, v in motors if k == w]
    status = "PROVISIONAL side hinges" if source and source["provisional"] else "side hinges"
    label = f'{status} from {source["file"]} sha256 {source["sha256"]}' if source else "uncalibrated"
    nl = "\n"
    return f"""<mujoco model="personal_hand_ten_lines">
<!-- Generated by model.py, do not edit. {label}.
Controls: mm of line reeled in from the "rest" keyframe. No collisions: digits pass through each other.
*_eq* sites are equivalent guide points fitted to the pull tables, not CAD positions. -->
<compiler angle="radian" autolimits="true"/>
<option timestep="0.000125" integrator="implicitfast" gravity="{vec(np.array((GRAVITY | WEIGHTLESS)[gravity]) * 9.81)}"/>
<statistic center="0 0.08 -0.01" extent="0.25"/>
<visual><map znear="0.02"/><headlight ambient="0.4 0.4 0.4"/></visual>
<default>
<joint solreflimit="0.001 1" solimplimit="0.99 0.999 0.0005"/>
<geom contype="0" conaffinity="0"/>
<site size="0.0007" group="4"/>
<tendon width="0.0005" rgba="0.82 0.55 0.25 1"/>
<default class="look"><geom group="1"/></default>
<default class="drum"><geom type="cylinder" group="4"/></default>
</default>
<worldbody>
<light pos="-0.2 -0.1 0.6" dir="0.3 0.25 -0.9"/>
<geom class="look" type="box" pos="0 0.0057 0" size="0.0285 0.0057 0.0129" rgba="0.2 0.25 0.27 1"/>
{nl.join(palm_sites)}
{nl.join(bodies)}
</worldbody>
<tendon>
{nl.join(tendons)}
</tendon>
<actuator>
{nl.join(motors)}
</actuator>
<keyframe><key name="rest" qpos="{vec(qrest)}" ctrl="{vec(np.zeros(10))}"/></keyframe>
</mujoco>
"""


def calibrate(geo, a, trim="palm_down"):
    """Elastic free lengths and line offsets that balance the rest pose.

    Finger joints: hold_n on the flexor sets each clamp's cord tension. Side
    hinge: the side line takes whatever the spring, flexor and weight leave, or
    nothing if rest is the inner stop (lo = 0).
    """
    m = mujoco.MjModel.from_xml_string(xml(geo, a, gravity=trim))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    out = {}
    for n, g in geo.items():
        weight = np.array([d.joint(j).qfrc_bias[0] for j in hinges(n)]) / MM
        flex_arm = np.array([digit.flexor_at(g.dims, j, q)[1] for j, q in enumerate(g.rest)])
        cord_arm = np.array([digit.elastic_at(g.dims, j, q)[1] for j, q in enumerate(g.rest)])
        cord = (g.hold_n * flex_arm - weight) / cord_arm
        if (cord < 0).any():
            raise ValueError(f"{n}: rest needs the elastic to push ({cord.round(2)} N)")
        coupling = float(side.arms(g.flex_spans, 0)) if g.flex_spans else 0.0
        arm = float(side.arms(g.side_spans, 0))
        inward = a.side_return_nmm - g.hold_n * coupling + d.joint(f"{n}_side").qfrc_bias[0] / MM
        if inward < 0:
            raise ValueError(f"{n}: side spring is {-inward:.1f} N·mm too weak to hold rest")
        on_stop = g.hinge["limits"][0] > -0.05
        t_side = 0.0 if on_stop else inward / arm
        lo, hi = g.hinge["limits"]
        k, cap = a.line_n_per_mm, a.line_cap_n
        stops = [np.asarray([extension_limit(n, j) for j in range(g.dims.n)]), np.array(g.dims.flex_max) + digit.STOP_GAP]
        turn = side.pulls(g.flex_spans, np.linspace(lo, hi, 30)) if g.flex_spans else np.zeros(1)
        travel = {
            "flex": (g.hold_n, path_mm(g, stops[0], 0)[0] + turn.min(), path_mm(g, stops[1], 0)[0] + turn.max()),
            "side": (t_side, path_mm(g, g.rest, lo)[1], path_mm(g, g.rest, hi)[1]),
        }
        span = np.array([d.tendon(f"{j}_elastic").length[0] for j in hinges(n)]) / MM
        slack = span / (1 + cord / a.elastic_ea_n)
        out[n] = dict(
            elastic_n=cord, elastic_free_mm=slack, elastic_n_mm=a.elastic_ea_n / slack,
            side_line_n=t_side, side_inward_nmm=inward, on_stop=on_stop,
        )
        for what, (t0, low, high) in travel.items():
            free = d.tendon(f"{n}_{what}").length[0] - t0 / k * MM
            # Lowest command is slack in every pose, highest reaches the stop at full tension.
            out[n][what] = (free, low - t0 / k - 1.0, high + (cap - t0) / k)
    return out


def build(path=None, trim="palm_down", gravity="palm_down", friction=0.0, **assume):
    """friction: dry friction of every hinge, N·m."""
    geo, a, source = design(path, **assume)
    cal = calibrate(geo, a, trim)
    text = xml(geo, a, cal, friction, gravity, source)
    m = mujoco.MjModel.from_xml_string(text)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    return SimpleNamespace(m=m, d=d, text=text, geo=geo, a=a, cal=cal, source=source)


def assumption(text):
    k, v = text.split("=")
    return k, float(v)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="Write the MJCF file.")
    p.add_argument("--interfaces", help="side-hinge JSON, default ../interfaces.json, else provisional")
    p.add_argument("--set", type=assumption, action="append", default=[], metavar="NAME=VALUE",
                   help="override a number in ASSUMED")
    p.add_argument("--out", type=Path, default=HERE / "hand10.xml")
    o = p.parse_args()
    b = build(o.interfaces, **dict(o.set))
    o.out.write_text(b.text)
    print(o.out, f"{b.m.nq} hinges, {b.m.nu} lines, {len(b.text) // 1024} KiB,",
          "PROVISIONAL" if b.source["provisional"] else "supplied", "side hinges")
