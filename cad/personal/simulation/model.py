"""Generate a MuJoCo rig of the measured right hand. SI units inside the model.

Geometry and rest pose come only from ../rig.py and ../profile.json. Everything
in ASSUMED is a placeholder until the real mechanism exists: replace, do not cite.

World axes are the rig axes: +X little finger, +Y distal, +Z dorsal (palm down).
Joint angle = anatomical flexion, so qpos 0 is a straight digit.
"""

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np
import trimesh as tm
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from rig import NAMES, Hand  # noqa: E402

MM = 1e-3
G = 9.81
# Direction of gravity in the hand frame.
ORIENTATIONS = {
    "palm_down": (0, 0, -1),
    "palm_up": (0, 0, 1),
    "fingers_up": (0, -1, 0),
    "fingers_down": (0, 1, 0),
    "thumb_up": (1, 0, 0),
    "thumb_down": (-1, 0, 0),
}
ASSUMED = {
    "density": 500.0,  # kg/m³, partly hollow print
    "moment_arm_mm": {"mcp": 8.0, "pip": 6.0, "dip": 4.0, "ip": 6.0},
    # Only sets the ratio of tendon load to spring stiffness. Not a rating.
    "nominal_tension": 10.0,
    "tension_cap": 15.0,
    "tendon_stiffness": 8000.0,  # N/m
    "damping_time": 0.06,  # s, joint damping / stiffness
    "range_deg": {"mcp": (-10, 90), "pip": (0, 105), "dip": (0, 80), "ip": (-5, 80)},
    "slack_mm": 1.0,
}
# Default friction rows creep back to zero error within a second and would hide
# the effect of dry friction on return. These settings hold it for many seconds.
STIFF_FRICTION = 'solreffriction="0.002 1" solimpfriction="0.9999 0.9999 0.001"'
COLORS = {
    "palm": "0.80 0.78 0.74 1",
    "index": "0.33 0.57 0.75 1",
    "middle": "0.38 0.66 0.58 1",
    "ring": "0.80 0.62 0.35 1",
    "little": "0.72 0.45 0.47 1",
    "thumb": "0.55 0.50 0.72 1",
}


def vec(a):
    return " ".join(f"{v:.9g}" for v in np.ravel(a))


def quat(r):
    return vec(Rotation.from_matrix(r).as_quat()[[3, 0, 1, 2]])


def link_mesh(length, r0, r1, tip):
    """Hull of two spheres along Y. A tip link ends exactly at its length."""
    ball = tm.creation.icosphere(subdivisions=2).vertices
    # Orient poles so the hull touches the axial end point exactly.
    ball = ball @ Rotation.align_vectors([[0, 1, 0]], [ball[0]])[0].as_matrix().T
    end = length - r1 if tip else length
    return tm.convex.convex_hull(np.vstack([ball * r0, ball * r1 + [0, end, 0]]))


def palm_mesh(hand):
    """Superelliptic loft through the measured palm sections."""
    s = hand.sections
    y = np.linspace(s[0, 0], s[-1, 0], 28)
    left, right, back, pad = PchipInterpolator(s[:, 0], s[:, 1:])(y).T
    t = np.linspace(0, 2 * np.pi, 40, endpoint=False)
    c, d = (np.sign(f(t)) * np.abs(f(t)) ** (2 / 2.48) for f in (np.cos, np.sin))
    x = (left + right)[:, None] / 2 + (right - left)[:, None] / 2 * c
    z = (back - pad)[:, None] / 2 + (back + pad)[:, None] / 2 * d
    rings = np.stack([x, np.broadcast_to(y[:, None], x.shape), z], -1)
    v = np.vstack([rings.reshape(-1, 3), rings[0].mean(0), rings[-1].mean(0)])
    n, faces = len(t), []
    j = np.arange(n)
    k = (j + 1) % n
    for i in range(len(y) - 1):
        a, b = i * n, (i + 1) * n
        faces += [np.c_[a + j, b + j, b + k], np.c_[a + j, b + k, a + k]]
    faces += [np.c_[np.full(n, len(v) - 2), j, k]]
    faces += [np.c_[np.full(n, len(v) - 1), b + k, b + j]]
    mesh = tm.Trimesh(v, np.vstack(faces), process=False)
    mesh.fix_normals()
    return mesh


def flexion(hand, pose):
    """14 moving flexion angles in degrees, digit order as in rig.NAMES."""
    p = hand.pose(pose)
    return np.concatenate([p[n][3:] if n == "thumb" else p[n][2:] for n in NAMES])


def rig_pose(hand, q_deg, base="rest"):
    """Inverse of flexion(): full rig parameters with the fixed base angles."""
    out, i = {}, 0
    for n in NAMES:
        k = 2 if n == "thumb" else 3
        out[n] = [*hand.pose(base)[n][: 5 - k], *q_deg[i : i + k]]
        i += k
    return out


def joint_names():
    return [
        f"{n}_{j}"
        for n in NAMES
        for j in (("mcp", "ip") if n == "thumb" else ("mcp", "pip", "dip"))
    ]


def parameters(hand):
    """Arms, springs and tendon travel. Stiffness is chosen so that one shared
    tension moves every joint of a digit from rest to its flexed target."""
    names = joint_names()
    kind = [n.split("_")[1] for n in names]
    rest = flexion(hand, "rest")
    flexed = flexion(hand, "curl")
    arm = np.array([ASSUMED["moment_arm_mm"][k] for k in kind]) * MM * hand.scale
    limits = np.deg2rad([ASSUMED["range_deg"][k] for k in kind])
    k = arm * ASSUMED["nominal_tension"] / np.deg2rad(flexed - rest)
    return dict(
        names=names,
        rest=np.deg2rad(rest),
        flexed=np.deg2rad(flexed),
        arm=arm,
        limits=limits,
        stiffness=k,
    )


def skin_xml(hand, step=1.4, faces=24000):
    """Native MuJoCo skin using the weights from ../surface.py."""
    import surface

    skin = surface.make(hand, step, faces)
    bind = hand.frames("spread").reshape(-1, 4, 4)
    names = ["palm"] + [f"{n}_{i}" for n in NAMES for i in (1, 2, 3)]
    bones = []
    for i, name in enumerate(names):
        m = np.eye(4) if i == 0 else bind[i - 1]
        w = skin.weights[:, i]
        ids = np.flatnonzero(w > 1e-4)
        bones.append(
            f'<bone body="{name}" bindpos="{vec(m[:3, 3] * MM)}" '
            f'bindquat="{quat(m[:3, :3])}" vertid="{" ".join(map(str, ids))}" '
            f'vertweight="{vec(w[ids])}"/>'
        )
    text = (
        f'<deformable><skin name="envelope" rgba="0.92 0.93 0.92 1" '
        f'vertex="{vec(skin.mesh.vertices * MM)}" '
        f'face="{" ".join(map(str, skin.mesh.faces.ravel()))}">'
        + "".join(bones)
        + "</skin></deformable>"
    )
    return text, skin


def xml(hand, springref=None, friction=0.0, gravity="palm_down", skin=""):
    p = parameters(hand)
    springref = p["rest"] if springref is None else springref
    base = hand.frames(rig_pose(hand, np.zeros(14)))
    meshes, bodies, tendons, motors = [], [], [], []

    def geom(name, mesh, color):
        meshes.append(
            f'    <mesh name="{name}" smoothnormal="true" '
            f'vertex="{vec(mesh.vertices * MM)}" '
            f'face="{" ".join(map(str, mesh.faces.ravel()))}"/>'
        )
        # Each digit sees the other four and external objects, never its own
        # overlapping joint volumes or the palm loft that contains its root.
        bit = 0 if color == "palm" else 4 << NAMES.index(color)
        mask = 2 if not bit else 126 ^ bit
        return (
            f'<geom name="{name}" class="link" mesh="{name}" rgba="{COLORS[color]}" '
            f'contype="{1 | bit}" conaffinity="{mask}"/>'
        )

    palm = geom("palm", palm_mesh(hand), "palm")
    j = 0
    for i, n in enumerate(NAMES):
        w = hand.widths[n] / 2
        moving = 2 if n == "thumb" else 3
        text = ""
        first = j
        # Build proximal to distal, then close the nested bodies.
        for b in range(3):
            pos = hand.roots[n] if b == 0 else [0, hand.lengths[n][b - 1], 0]
            rot = base[i, 0, :3, :3] if b == 0 else np.eye(3)
            g = geom(
                f"{n}_{b + 1}",
                link_mesh(hand.lengths[n][b], w[b], w[b + 1], b == 2),
                n,
            )
            text += (
                f'<body name="{n}_{b + 1}" pos="{vec(np.array(pos) * MM)}" '
                f'quat="{quat(rot)}">\n'
            )
            if b >= 3 - moving:
                k = p["stiffness"][j]
                text += (
                    f'<joint name="{p["names"][j]}" axis="-1 0 0" '
                    f'range="{vec(p["limits"][j])}" stiffness="{k:.9g}" '
                    f'springref="{springref[j]:.12g}" '
                    f'damping="{k * ASSUMED["damping_time"]:.9g}" '
                    f'frictionloss="{friction:.9g}" {STIFF_FRICTION}/>\n'
                )
                j += 1
            text += g + "\n"
        text += (
            f'<site name="{n}_tip" pos="{vec([0, hand.lengths[n][2] * MM, 0])}"/>\n'
            + "</body>" * 3
        )
        bodies.append(text)
        s = slice(first, j)
        arm, low = p["arm"][s], p["limits"][s, 0]
        # Longest path inside the joint range, plus slack: zero command
        # cannot load the digit in any reachable pose.
        slack = ASSUMED["slack_mm"] * MM
        free = -arm @ low + slack
        kp, cap = ASSUMED["tendon_stiffness"], ASSUMED["tension_cap"]
        travel = free + arm @ p["flexed"][s] + ASSUMED["nominal_tension"] / kp
        tendons.append(
            f'    <fixed name="{n}_flexor">'
            + "".join(
                f'<joint joint="{a}" coef="{-r:.9g}"/>'
                for a, r in zip(p["names"][s], arm)
            )
            + "</fixed>"
        )
        # Pull-only: force = clip(kp * (free - spool - length), -cap, 0).
        motors.append(
            f'    <general name="{n}_spool_mm" tendon="{n}_flexor" '
            f'biastype="affine" gainprm="{-kp * MM:.9g}" '
            f'biasprm="{vec([kp * free, -kp, 0])}" '
            f'ctrllimited="true" ctrlrange="0 {travel / MM:.6g}" '
            f'forcelimited="true" forcerange="{-cap:.9g} 0"/>'
        )
    nl = "\n"
    return f"""<mujoco model="personal_right_hand_{hand.variant}">
  <!-- Generated by model.py. Visual proxies and assumed springs, not the mechanism. -->
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.001" integrator="implicitfast" gravity="{vec(np.array(ORIENTATIONS[gravity]) * G)}"/>
  <visual><global offwidth="1600" offheight="1200"/><map znear="0.02"/><headlight ambient="0.3 0.3 0.3" diffuse="0.4 0.4 0.4" specular="0.1 0.1 0.1"/></visual>
  <statistic center="0 0.085 -0.01" extent="0.25"/>
  <default>
    <!-- External objects use contype 2 and conaffinity 1. Digit bits start at 4. -->
    <default class="link"><geom type="mesh" contype="1" conaffinity="2" density="{ASSUMED["density"]:g}"/></default>
    <site size="0.002" rgba="0.9 0.2 0.1 1" group="3"/>
  </default>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.95 0.96 0.97" rgb2="0.78 0.81 0.85" width="64" height="384"/>
{nl.join(meshes)}
  </asset>
  <worldbody>
    <light pos="-0.2 -0.1 0.6" dir="0.3 0.25 -0.9" diffuse="0.3 0.3 0.3" specular="0.1 0.1 0.1"/>
    <body name="palm">
{palm}
{nl.join(bodies)}
    </body>
  </worldbody>
  <tendon>
{nl.join(tendons)}
  </tendon>
  <actuator>
{nl.join(motors)}
  </actuator>
  {skin}
  <keyframe><key name="rest" qpos="{vec(p["rest"])}"/></keyframe>
</mujoco>
"""


def trimmed_springref(hand, gravity="palm_down"):
    """Neutral angles whose spring torque holds link weight at the rest pose."""
    p = parameters(hand)
    m = mujoco.MjModel.from_xml_string(xml(hand, gravity=gravity))
    d = mujoco.MjData(m)
    d.qpos[:] = p["rest"]
    mujoco.mj_forward(m, d)
    return p["rest"] + d.qfrc_bias / p["stiffness"]


def build(hand=None, trim="palm_down", gravity="palm_down", friction=0.0, skin=""):
    """trim: orientation the springs are preloaded for, or None for no preload."""
    hand = hand or Hand()
    ref = trimmed_springref(hand, trim) if trim else None
    text = xml(hand, ref, friction, gravity, skin)
    m = mujoco.MjModel.from_xml_string(text)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    return m, d, text


if __name__ == "__main__":
    a = argparse.ArgumentParser(description="Write the MJCF file.")
    a.add_argument("--variant", default="slim", choices=["slim", "photo"])
    a.add_argument("--out", type=Path, default=HERE / "hand.xml")
    args = a.parse_args()
    m, _, text = build(Hand(args.variant))
    args.out.write_text(text)
    print(args.out, f"{m.nq} joints, {m.nu} tendons, {len(text) // 1024} KiB")
