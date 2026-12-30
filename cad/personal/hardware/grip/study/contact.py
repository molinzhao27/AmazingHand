"""Headless MuJoCo check with a free bottle. No tracking servos on the bend joints.

This is a local load test at a pre-positioned grip. Motor inputs (in N at the
fitted pose) act through five series-compliant, unilateral, coupled flexors.
The side hinges sit on load seats during this hold. All arms, return torques
and stiffnesses are linearized about the selected fitted pose. Contact is with
small round patches of the pad/skin, not the picture mesh or a welded prop.
"""

import json
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.optimize import nnls
from scipy.spatial.transform import Rotation

from ..sim.model import BASE, BONES, CACHE, DIGITS, TARGET, bundle, vec
from .statics import FITS, NOMINAL, PADS, SIDES, transmission

OUT = CACHE / "grip" / "hold"
HERE = Path(__file__).resolve().parent
G = 9.81
# Selected from a tension sweep to keep the thumb close to the fitted pose.
PRELOAD = (8.75, 8.75, 8.75, 8.75, 5.75)
HINGES = [
    n + "_" + j
    for n in DIGITS
    for j in (("side", "mcp", "ip") if n == "thumb" else ("side", "mcp", "pip", "dip"))
]
R = TARGET["diameter_mm"] * 0.0005
M = TARGET["filled_mass_g"] * 0.001


@dataclass(frozen=True)
class Case:
    mu: float = 0.8
    mass: float = M
    pose: int = 0
    contact_time: float = 0.002
    diameter_error_mm: float = 0.0
    # Scalar model of the effective line stiffness seen at the drum.
    line_n_mm: float = 1.75
    viscous_ns_m: float = 1.0
    dt: float = 0.00025
    impratio: float = 2000.0
    offset_mm: float = 0.0
    missing: tuple = ()
    step_out_mm: float = 0.0
    patch_radius_mm: float = 1.0
    probes: int = 25
    film_mm: float = 0.12
    palm_backing_mm: float = 0.0
    axial_backing: bool = False
    # Construction sensitivity. Shrink the available bend range, leaving
    # the original mechanical limits in every baseline study.
    stop_inset_deg: float = 0.0
    rigid_limits: bool = False
    directional: bool = True
    foam: str = "firm"
    foam_armature: float = 0.00065
    foam_damping: float = 2.5
    lock_deg: float = -0.5
    side_compliance_deg: float = 0.55
    thumb_stop_deg: float = 36.25
    free_side: bool = False
    no_pull: bool = False
    staged: bool = True
    seat_s: float = 4.0
    # Start measuring slip before the supporting surface begins to descend.
    transfer_s: float = 0.5
    transfer_mm: float = 7.0
    transfer_steps: int = 1
    noslip: int = 0
    # For a pre-seated upright test only, include the actual opposition line
    # and the thumb's modeled return. Other studies work from net seat torque.
    opposition_nmm: float | None = None
    # Near-seat sensitivity for the revised elastic. Values are the net
    # thumb swing torques at 0 and 36 deg, before gravity or object contact.
    net_thumb_nmm: tuple | None = None
    ceilings_n: tuple | None = None


@lru_cache(maxsize=2)
def assets(with_mesh):
    if with_mesh:
        return bundle() if with_mesh is True else bundle(with_mesh)
    return BASE.read_text(), {}


def crown(j, grade):
    """Fit k1*x+k2*x²+k3*x³ in N to the tabulated force vs strain.

    The little proximal pad is the stiffest. Give the coordinate a small
    numerical armature and check the result at more than one timestep.
    """
    if j == 0:
        # Approximate the contact patch from the three sampled areas on palm_face.
        # Integrate area against indentation, pressure = modulus*strain.
        # Add the measured-in-CAD compliance of the saddle in series.
        x = np.array([0.0, 0.25, 0.5, 1.0])
        a = np.array([0.0, 12.0, 34.0, 112.0])
        e = {"firm": 0.8, "middle": 0.4, "soft": 0.2}[grade]
        f = np.r_[0.0, np.cumsum(0.5 * (a[1:] + a[:-1]) * np.diff(x))] * e / 2.0
        x = x + f * 0.07 / 6
        # Odd cubic restores tiny positive and negative displacements.
        k = nnls(np.column_stack([x, x**3]), f)[0]
        return np.array([k[0], 0.0, k[1]]), x[-1]
    curve = PADS[j]["force_curves"][grade]
    x = np.array(curve["squash_mm"])
    k = nnls(np.column_stack([x, x * x, x * x * x]), curve["force_n"])[0]
    # Bound the 1D spring energy even if a contact briefly unloads.
    if k[1] ** 2 > 3 * k[0] * k[2]:
        k = nnls(np.column_stack([x, x * x * x]), curve["force_n"])[0]
        k = np.array([k[0], 0.0, k[1]])
    return k, x[-1]


def compressible(pad, j, c, axis, case):
    state = f"foam_{j}"
    k, _ = crown(j, case.foam)
    sub = ET.SubElement(pad, "body", name=state, pos=vec(c))
    ET.SubElement(
        sub, "inertial", mass="0.000025", pos="0 0 0", diaginertia="1e-9 1e-9 1e-9"
    )
    # Force curves stop at 50% strain. Crossing that is reported as failure,
    # with no artificial hard stop to improve the simulated hold.
    ET.SubElement(
        sub,
        "joint",
        name=state,
        type="slide",
        axis=vec(-axis),
        stiffness=vec(k * np.array([1e3, 1e6, 1e9])),
        damping=str(case.foam_damping),
        armature=str(case.foam_armature),
        limited="false",
    )
    return sub


def addresses(model):
    hand = np.array([model.joint(name).qposadr[0] for name in HINGES])
    foam = {
        int(name[5:]): model.joint(i).qposadr[0]
        for i in range(model.njnt)
        if (name := model.joint(i).name).startswith("foam_")
    }
    return hand, foam, int(model.joint("free_object").qposadr[0])


def add_contact_geometry(wb, root, fit, case, model, data):
    """Put contact spheres just behind measured points in the local body frame."""
    down = np.array(fit["axis_down"])
    center = np.array(fit["center_mm"]) * 0.001
    contact = {
        "condim": "3",
        "friction": vec([case.mu, 0.0, 0.0]),
        "solref": vec([case.contact_time, 1]),
        "solimp": ".90 .95 .001",
        "mass": "0",
    }
    pads = json.loads((HERE / "probes.json").read_text()) if case.probes else {}
    for record in fit["supports"]:
        j = record["bone"]
        if j == 13 or j in case.missing:
            continue
        bone = BONES[j]
        pad = wb if not j else root.find(f".//body[@name='{bone}']")
        origin = data.body(bone).xpos
        rotation = data.body(bone).xmat.reshape(3, 3)
        radius = case.patch_radius_mm * 0.001
        direction = np.array(record["directions"])[:, 0]
        center_w = np.array(record["skin_mm"]) * 0.001 - direction * radius
        pos = rotation.T @ (center_w - origin)
        centers = [pos.copy()]
        if case.probes:
            centers = [
                np.array(x["p"]) * 0.001
                + np.array(x["out"]) * (radius - 0.001 * case.film_mm)
                for x in pads[str(j)][: case.probes]
            ]
        if j == 0 and case.palm_backing_mm:
            # Rigid offset behind the palm face. Keep its flex unchanged.
            # The nominal sensitivity follows the central contact normal.
            # In the replacement saddle the face moves only along hand -Z.
            lift = np.array([0.0, 0.0, -1.0]) if case.axial_backing else direction
            centers = [
                c + case.palm_backing_mm * 0.001 * (rotation.T @ lift) for c in centers
            ]
        if case.foam != "rigid":
            pad = compressible(pad, j, pos, rotation.T @ direction, case)
            centers = [z - pos for z in centers]
        for ix, point in enumerate(centers):
            ET.SubElement(
                pad,
                "geom",
                name=f"patch{j}_{ix}",
                type="sphere",
                size=vec([radius]),
                pos=vec(point),
                contype="1",
                conaffinity="2",
                group="4",
                rgba=".74 .52 .16 1",
                **contact,
            )
    # Align local +Z with up so the free body can tilt or roll in any direction.
    reference = np.cross([0, 0, 1], down)
    reference /= np.linalg.norm(reference)
    orient = Rotation.from_matrix(
        np.column_stack([reference, np.cross(-down, reference), -down])
    )
    q = orient.as_quat(scalar_first=True)
    center = center + case.step_out_mm * 0.001 * reference
    body = ET.SubElement(wb, "body", name="bottle", pos=vec(center), quat=vec(q))
    ET.SubElement(body, "freejoint", name="free_object")
    r = R + case.diameter_error_mm * 0.0005
    length = 0.15
    axial = 0.5 * case.mass * r * r
    transverse = case.mass * (3 * r * r + length * length) / 12
    ET.SubElement(
        body,
        "inertial",
        pos=vec([0, 0, -0.001 * case.offset_mm]),
        mass=str(case.mass),
        diaginertia=vec([transverse, transverse, axial]),
    )
    ET.SubElement(
        body,
        "geom",
        name="PET",
        type="cylinder",
        size=vec([r, length / 2]),
        contype="2",
        conaffinity="1",
        rgba=".32 .74 .92 .65",
        **contact,
    )
    return np.r_[center, q]


def scene(case=Case(), rig=NOMINAL, with_mesh=False, fit=None):
    if fit is None:
        fit = FITS[case.pose]
    scalars = (
        case.mu,
        case.mass,
        case.dt,
        case.diameter_error_mm,
        case.contact_time,
        case.seat_s,
        case.transfer_s,
        case.transfer_mm,
        case.palm_backing_mm,
        case.patch_radius_mm,
        case.line_n_mm,
        case.viscous_ns_m,
        case.film_mm,
        case.stop_inset_deg,
        case.impratio,
        case.foam_armature,
        case.foam_damping,
    )
    if (
        not np.isfinite(scalars).all()
        or min(case.contact_time, case.impratio) <= 0
        or case.diameter_error_mm <= -R * 2000
        or min(
            case.film_mm, case.foam_damping, case.foam_armature, case.palm_backing_mm
        )
        < 0
        or type(case.transfer_steps) is not int
        or case.transfer_steps < 1
        or case.probes < 0
        or case.probes > 25
        or case.patch_radius_mm <= 0
        or case.viscous_ns_m < 0
        or case.dt <= 0
        or case.mu < 0
        or case.mass <= 0
        or (
            case.opposition_nmm is not None
            and (case.opposition_nmm < 0 or not np.isfinite(case.opposition_nmm))
        )
        or case.line_n_mm < 0
        or min(case.seat_s, case.transfer_s, case.transfer_mm) < 0
    ):
        raise ValueError("invalid physical parameter")
    xml, pack = assets(with_mesh)
    root = ET.fromstring(xml)
    root.attrib["model"] = "Local body grip / freely moving cylinder"
    root.find("option").attrib.update(
        gravity=vec(np.array(fit["axis_down"]) * G),
        timestep=str(case.dt),
        solver="Newton",
        noslip_iterations=str(case.noslip),
        iterations="50",
        cone="elliptic",
        impratio=str(case.impratio),
        tolerance="1e-11",
    )
    for tag in ("tendon", "actuator", "keyframe"):
        if (node := root.find(tag)) is not None:
            root.remove(node)
    world = root.find("worldbody")
    if with_mesh:
        mount = world.find("body")
        mount.set("quat", "1 0 0 0")
        mount.remove(mount.find("body[@name='Bottle guide']"))
        root.find("statistic").attrib.update(center="0 .095 -.04", extent=".285")
    else:
        mount = world
        for node in world.iter():
            for c in list(node):
                if c.tag in ("site", "geom"):
                    node.remove(c)
    model = mj.MjModel.from_xml_path(str(BASE))
    data = mj.MjData(model)
    q = np.deg2rad(np.concatenate([fit["angles_deg"][name] for name in DIGITS]))
    data.qpos[:] = q
    mj.mj_forward(model, data)
    flex, spring, rate = transmission(fit, rig)
    # millimetres to metres for tendon arms and torques
    flex *= 0.001
    spring *= 0.001
    rate *= 0.001
    names = []
    for k, j in enumerate(mount.iter("joint")):
        names.append(j.get("name"))
        if k in SIDES:
            # The splay screws seat against the printed stop at -0.5 deg.
            # Bound compliance to the neighborhood where the support calculation applies.
            j.attrib.update(
                stiffness="0",
                damping=".001",
                armature="0",
                solreflimit=".001 1",
                solimplimit=".998 .9999 .0002",
            )
            if k == 16:
                j.set("range", vec([0, np.deg2rad(case.thumb_stop_deg)]))
                if case.net_thumb_nmm is not None:
                    if case.opposition_nmm is not None:
                        raise ValueError("two thumb laws specified")
                    start_nm, end_nm = np.asarray(case.net_thumb_nmm) * 0.001
                    rate0 = (start_nm - end_nm) / np.deg2rad(36.0)
                    if not np.isfinite(rate0) or rate0 <= 0:
                        raise ValueError("net torque must fall toward the seat")
                    j.set("stiffness", str(rate0))
                    j.set("springref", str(start_nm / rate0))
                elif case.opposition_nmm is not None:
                    # Add the fixed line torque to the return spring by
                    # shifting its zero. No position actuator on this joint.
                    rate0 = model.jnt_stiffness[k]
                    j.set("stiffness", str(rate0))
                    j.set(
                        "springref",
                        str(model.qpos_spring[k] + case.opposition_nmm * 0.001 / rate0),
                    )
            elif case.free_side:
                j.set("stiffness", str(model.jnt_stiffness[k]))
                j.set("springref", str(model.qpos_spring[k]))
            else:
                rest = np.deg2rad(case.lock_deg)
                compliance = (
                    (0.27, 0.2, 0.56, 0.58)[k // 4]
                    if case.directional
                    else case.side_compliance_deg
                )
                span = np.deg2rad(0.0001 if case.rigid_limits else 2.0)
                j.attrib.update(
                    range=vec([rest - span, rest + span]),
                    stiffness=str(0.1 / np.deg2rad(compliance)),
                    springref=str(rest),
                    damping=".003",
                )
        else:
            if case.stop_inset_deg:
                if not 0.0 <= case.stop_inset_deg <= 1.0:
                    raise ValueError("bend stop inset must be between 0 and 1 degree")
                lo, hi = model.jnt_range[k]
                amount = np.deg2rad(case.stop_inset_deg)
                j.set("range", vec([lo + amount, hi - amount]))
            j.attrib.update(
                stiffness=str(rate[k]),
                springref=str(q[k] - spring[k] / rate[k]),
                damping=str(model.dof_damping[k]),
                armature="0",
            )
    assert names == [model.joint(k).name for k in range(19)]
    tendons = ET.SubElement(root, "tendon")
    controls = ET.SubElement(root, "actuator")
    for i, name in enumerate(DIGITS):
        link = ET.SubElement(tendons, "fixed", name=name + "_drive")
        for k in np.flatnonzero(flex[:, i]):
            ET.SubElement(link, "joint", joint=names[k], coef=str(flex[k, i]))
        limit = rig.max_input if i < 4 else rig.max_thumb
        if case.ceilings_n is not None:
            if (
                len(case.ceilings_n) != len(DIGITS)
                or not 0 < case.ceilings_n[i] <= limit
            ):
                raise ValueError("invalid drive ceiling")
            limit = case.ceilings_n[i]
        stiffness = case.line_n_mm * 1000.0
        # Motor tension decreases with a shortening tendon. Saturate at zero
        # and at the declared force ceiling. No ideal torque on individual bends.
        ET.SubElement(
            controls,
            "general",
            name=name + "_load",
            tendon=name + "_drive",
            gainprm="0" if case.no_pull else "1",
            biastype="affine",
            biasprm="0 0 0"
            if case.no_pull
            else vec([stiffness * (flex[:, i] @ q), -stiffness, -case.viscous_ns_m]),
            ctrlrange=vec([0, limit]),
            forcerange=vec([0, limit]),
        )
    cylinder = add_contact_geometry(world, root, fit, case, model, data)
    if not case.free_side:
        q[:16:4] = np.deg2rad(case.lock_deg)
    q[16] = min(q[16], np.deg2rad(case.thumb_stop_deg))
    # MuJoCo numbers joints depth-first. Compression coordinates are
    # interleaved with hinges. Match by name, not by insertion order.
    initial = dict(zip(names, q, strict=True))
    start = np.r_[
        [initial.get(node.get("name"), 0.0) for node in world.iter("joint")], cylinder
    ]
    reference = (
        np.zeros(5)
        if case.no_pull
        else np.array(case.ceilings_n if case.ceilings_n is not None else PRELOAD)
    )
    ET.SubElement(
        ET.SubElement(root, "keyframe"),
        "key",
        name="grip",
        qpos=vec(start),
        ctrl=vec(reference),
    )
    ET.indent(root)
    return ET.tostring(root, encoding="unicode"), pack


def build(case=Case(), rig=NOMINAL, **kwargs):
    text, pack = scene(case, rig, **kwargs)
    model = mj.MjModel.from_xml_string(text, pack)
    assert (
        model.nu == 5
        and model.nq == model.njnt + 6
        and model.nv == model.njnt + 5
        and model.neq == 0
    )
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, 0)
    mj.mj_forward(model, data)
    return model, data


def measure(m, d, hinges):
    total = np.zeros(16)
    temp = np.empty(6)
    for i, c in enumerate(d.contact):
        mj.mj_contactForce(m, d, i, temp)
        name = m.geom(c.geom[0]).name
        if not name.startswith("patch"):
            name = m.geom(c.geom[1]).name
        if name.startswith("patch"):
            total[int(name[5:].split("_")[0])] += temp[0]
    moment = np.zeros(m.njnt)
    idx = d.efc_type == int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)
    moment[d.efc_id[idx]] = np.abs(d.efc_force[idx]) * 1000.0
    moment += np.abs(d.qfrc_spring[: m.njnt]) * 1000.0
    return total, moment[hinges[SIDES]]


def settle(case, rig, fit, ctrl, m, d):
    """Let the fingers seat with the object supported on a horizontal plane.

    Only the seating model contains the plane. Transfer both positions and
    velocities into the released scene so no support force carries over.
    """
    hand_idx, foam, bottle = addresses(m)
    seating_squash = np.zeros(16)
    if case.seat_s == 0:
        return {
            "on_table_mm": 0.0,
            "table_reaction_n": 0.0,
            "on_table_deg": 0.0,
            "seating_peak_nmm": np.zeros(5),
            "seating_drive_n": np.zeros(5),
            "seating_contact_n": np.zeros(16),
            "seating_foam_mm": seating_squash,
            "transfer_end_support_n": 0.0,
            "transfer_mm": 0.0,
            "transfer_tilt": 0.0,
            "transfer_axial_mm": 0.0,
            "before_mm": d.qpos[bottle : bottle + 3].copy() * 1000,
        }
    xml, _ = scene(case, rig, fit=fit)
    root = ET.fromstring(xml)
    center = d.body("bottle").xpos
    down = np.array(fit["axis_down"])
    carrier = ET.SubElement(
        root.find("worldbody"),
        "body",
        name="shelf",
        mocap="true",
        pos=vec(center + 0.075 * down),
    )
    ET.SubElement(
        carrier,
        "geom",
        name="stand",
        type="plane",
        zaxis=vec(-down),
        size=".1 .1 .002",
        contype="1",
        conaffinity="2",
        priority="1",
        friction=".4 0 0",
        condim="3",
        solref=".002 1",
        solimp=".90 .95 .001",
    )
    stage = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    settled = mj.MjData(stage)
    mj.mj_resetDataKeyframe(stage, settled, 0)
    assert all(stage.joint(i).name == m.joint(i).name for i in range(m.njnt))
    # This mocap body carries the shelf only, never the bottle.
    # Apply the selected staged or simultaneous ramp. Equivalent tensions are
    # a preload assumption. They are not servo pulse or weight recommendations.
    peak, inputs = np.zeros(5), np.zeros(5)
    peaks = np.zeros(16)
    n = round(case.seat_s / case.dt)
    if n < 1 or (case.staged and case.seat_s < 3.5):
        raise ValueError("not enough seating time")
    for steps in np.array_split(
        np.arange(n), min(n, max(100, round(case.seat_s / 0.002)))
    ):
        if case.staged:
            # Separate input ramps with a 0.5 s dwell, opposed thumb first.
            stages = np.array([1, 2, 3, 4, 0])
            ratio = np.clip((steps[-1] * case.dt - 0.8 * stages) / 0.3, 0, 1)
            settled.ctrl[:] = np.asarray(ctrl) * (0.6 + 0.4 * ratio)
        else:
            settled.ctrl[:] = np.asarray(ctrl) * min(1, 0.6 + 0.8 * steps[-1] / n)
        mj.mj_step(stage, settled, nstep=len(steps))
        normal, side = measure(stage, settled, hand_idx)
        peaks = np.maximum(peaks, normal)
        peak = np.maximum(peak, side)
        inputs = np.maximum(inputs, settled.actuator_force)
        if foam:
            seating_squash[list(foam)] = np.maximum(
                seating_squash[list(foam)], 1000 * settled.qpos[list(foam.values())]
            )
    if np.any(settled.warning.number) or abs(settled.time - case.seat_s) > case.dt:
        raise RuntimeError("unstable seating")
    travel = (
        np.linalg.norm(d.qpos[bottle : bottle + 3] - settled.qpos[bottle : bottle + 3])
        * 1000
    )
    drift = np.max(np.rad2deg(abs(settled.qpos[hand_idx] - d.qpos[hand_idx])))
    tmp = np.zeros(6)
    base = stage.geom("stand").id

    def table_load():
        total = 0.0
        for i, c in enumerate(settled.contact):
            if base in c.geom:
                mj.mj_contactForce(stage, settled, i, tmp)
                total += tmp[0]
        return total

    support = table_load()
    before = settled.qpos[bottle : bottle + 3].copy()
    origin = settled.mocap_pos[0].copy()
    count = round(case.transfer_s / case.dt)
    axial = move = tilt = 0.0
    settled.ctrl[:] = ctrl
    for i in range(count):
        u = (i + 1) / count
        if case.transfer_steps > 1:
            # Each card leaves a small drop followed by a dwell. Vary
            # transfer time in the study because hand speed is unknown.
            k = min(int(u * case.transfer_steps), case.transfer_steps - 1)
            w = min(1.0, (u * case.transfer_steps - k) * 4.0)
            advance = (k + w * w * (3 - 2 * w)) / case.transfer_steps
            settled.mocap_pos[0] = origin + case.transfer_mm * 0.001 * advance * down
        else:
            settled.mocap_pos[0] = (
                origin + case.transfer_mm * 0.001 * u * u * (3 - 2 * u) * down
            )
        mj.mj_step(stage, settled)
        dz = (settled.qpos[bottle : bottle + 3] - before) * 1000
        axial = max(axial, abs(dz @ down))
        move = max(move, np.linalg.norm(dz))
        tilt = max(
            tilt,
            np.degrees(
                np.arccos(
                    np.clip(
                        -settled.body("bottle").xmat.reshape(3, 3)[:, 2] @ down, -1, 1
                    )
                )
            ),
        )
        if i % 4 == 0 or i == count - 1:
            normal, side = measure(stage, settled, hand_idx)
            peaks = np.maximum(peaks, normal)
            peak = np.maximum(peak, side)
            inputs = np.maximum(inputs, settled.actuator_force)
            if foam:
                seating_squash[list(foam)] = np.maximum(
                    seating_squash[list(foam)], 1000 * settled.qpos[list(foam.values())]
                )
    if (
        np.any(settled.warning.number)
        or abs(settled.time - (case.seat_s + case.transfer_s)) > case.dt
    ):
        raise RuntimeError("unstable transfer")
    d.qpos[:] = settled.qpos
    d.qvel[:] = settled.qvel
    mj.mj_forward(m, d)
    return {
        "on_table_mm": travel,
        "table_reaction_n": support,
        "transfer_end_support_n": table_load() if count else 0.0,
        "transfer_axial_mm": axial,
        "transfer_tilt": tilt,
        "transfer_mm": move,
        "before_mm": before * 1000,
        "seating_foam_mm": seating_squash,
        "on_table_deg": drift,
        "seating_peak_nmm": peak,
        "seating_drive_n": inputs,
        "seating_contact_n": peaks,
    }


def trial(
    case=Case(),
    rig=NOMINAL,
    ctrl=None,
    duration=TARGET["hold_seconds"],
    detail=False,
    fit=None,
    with_mesh=False,
):
    """Release after optional seating. No floor, external wrench or reset during hold."""
    if fit is None:
        fit = FITS[case.pose]
    m, d = build(case, rig, fit=fit, with_mesh=with_mesh)
    if ctrl is None:
        ctrl = (
            np.zeros(5)
            if case.no_pull
            else (case.ceilings_n if case.ceilings_n is not None else PRELOAD)
        )
    if np.shape(ctrl) != (len(DIGITS),):
        raise ValueError("one control for each digit")
    d.ctrl[:] = ctrl
    if (
        not np.all(np.isfinite(ctrl))
        or np.any(d.ctrl < 0)
        or np.any(d.ctrl > m.actuator_ctrlrange[:, 1] + 1e-6)
    ):
        raise ValueError("outside model limits")
    hinges, foam, bottle = addresses(m)
    coordinates = np.r_[hinges, bottle : bottle + 7]
    start = d.qpos[coordinates]
    condition = settle(case, rig, fit, ctrl, m, d)
    q0 = d.qpos[coordinates]
    q0[19:22] = condition["before_mm"] * 0.001
    squash = condition["seating_foam_mm"].copy()
    pad_ids = list(foam)
    pad_index = list(foam.values())
    capacities = np.array([crown(j, case.foam)[1] for j in pad_ids])
    jidx = hinges[SIDES]
    down = np.array(fit["axis_down"])
    samples = []
    peak_reaction = np.zeros(5)
    peak = condition["seating_peak_nmm"].copy()
    peak_forces = condition["seating_drive_n"].copy()
    worst = condition["transfer_axial_mm"]
    tilt_max = condition["transfer_tilt"]
    force_totals = condition["seating_contact_n"].copy()
    bend_max = 0.0
    translation_max = condition["transfer_mm"]
    step = 0
    if duration < case.dt:
        raise ValueError("trial must include at least one time step")
    count = round(duration / m.opt.timestep)
    window = round(0.01 / m.opt.timestep)
    while step < count:
        n = min(count - step, max(1, window if d.time > 0.1 else window // 5))
        mj.mj_step(m, d, nstep=n)
        step += n
        delta = (d.qpos[bottle : bottle + 3] - q0[19:22]) * 1000.0
        slip = delta @ down
        tilt = np.degrees(
            np.arccos(
                np.clip(-d.body("bottle").xmat.reshape(3, 3)[:, 2] @ down, -1.0, 1.0)
            )
        )
        worst = max(worst, abs(slip))
        translation_max = max(translation_max, np.linalg.norm(delta))
        tilt_max = max(tilt_max, tilt)
        bend_max = max(bend_max, np.degrees(abs(d.qpos[hinges] - start[:19])).max())
        normals, support = measure(m, d, hinges)
        if foam:
            squash[pad_ids] = np.maximum(squash[pad_ids], d.qpos[pad_index] * 1000)
        peak = np.maximum(peak, support)
        if d.time > 0.2:
            peak_reaction = np.maximum(peak_reaction, support)
        peak_forces = np.maximum(peak_forces, d.actuator_force)
        force_totals = np.maximum(force_totals, normals)
        if detail and (
            len(samples) == 0 or d.time - samples[-1][0] > 0.0499 or step == count
        ):
            samples.append(
                (
                    d.time,
                    slip,
                    tilt,
                    normals.sum(),
                    d.ncon,
                    d.qpos[coordinates],
                    normals,
                    d.actuator_force.copy(),
                    support,
                )
            )
        if translation_max > 30 or tilt > 30:
            break
    if (
        np.any(d.warning.number)
        or abs(d.time - step * m.opt.timestep) > 1.0e-5
        or not np.isfinite(d.qpos).all()
    ):
        raise RuntimeError("unstable simulation")
    result = {
        **condition,
        "simulated_s": float(d.time),
        "axial_mm": slip,
        "max_axial_mm": worst,
        "max_travel_mm": translation_max,
        "max_tilt_deg": tilt_max,
        "max_angle_change_deg": bend_max,
        "final_contacts": np.flatnonzero(normals > 1e-4),
        "normal_n": normals.sum(),
        "peak_contact_n": force_totals,
        "peak_seat_nmm": peak,
        "settled_seat_nmm": peak_reaction,
        "peak_drive_n": peak_forces,
        "input_n": np.asarray(ctrl),
        "complete": bool(step == count),
        "max_2mm_5deg": bool(
            step == count
            and worst <= 2
            and tilt_max <= 5
            and condition["transfer_end_support_n"] < 1e-5
        ),
        "peak_foam_mm": squash,
        "over_compressed": np.array(pad_ids, dtype=int)[squash[pad_ids] > capacities],
        "final_slip_mm_s": float(d.qvel[bottle : bottle + 3] @ down * 1000),
        "final_angles_deg": np.degrees(d.qpos[hinges]),
        "final_drive_n": d.actuator_force.copy(),
        "final_contact_n": normals,
        "final_side_deg": np.degrees(d.qpos[jidx]),
    }
    # Conservative bound relative to a fixed catch. Add maxima even when
    # translation and tilt peaks occur at different times. The cosmetic
    # bottle has a solid, flat base. A real foot ring needs a fresh check.
    result["max_bottom_drop_bound_mm"] = float(
        worst
        + (R * 1000 + case.diameter_error_mm / 2)
        * np.sin(np.deg2rad(min(90.0, tilt_max)))
    )
    result["minimum_catch_clearance_bound_mm"] = (
        3.0 - result["max_bottom_drop_bound_mm"]
    )
    result["max_tip_n"] = float(force_totals[[3, 6, 9, 12, 15]].max())
    result["within_seat_estimates"] = bool(
        peak[:4].max() <= rig.max_side_nmm and peak[-1] <= rig.max_seat_nmm
    )
    result["screen"] = bool(
        result["max_2mm_5deg"]
        and result["max_travel_mm"] <= 2.0
        and result["within_seat_estimates"]
        and not result["over_compressed"].size
        and result["max_tip_n"] <= 5.0
        and d.time >= TARGET["hold_seconds"] - 1e-6
    )
    if detail:
        result["trace"] = samples
    return result
