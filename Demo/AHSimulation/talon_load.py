"""Static reach check. Run with the path to Talon's sim/deskarm.xml."""

import argparse
from pathlib import Path

import mujoco as mj
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("arm", type=Path)
    args = parser.parse_args()
    scene = (
        Path(__file__).parent
        / "AHSimulation/AH_Right_5F_3S_Wrist/mjcf/scene_shells.xml"
    )
    hand = mj.MjModel.from_xml_path(str(scene))
    print("Hand subtree, grams (excludes powered wrist)")
    print(float(hand.body("r_wrist_interface").subtreemass[0]) * 1000)

    arm = mj.MjModel.from_xml_path(str(args.arm))
    data = mj.MjData(arm)
    axes = ["shoulder", "elbow", "pitch"]
    indices = [arm.joint(name).dofadr[0] for name in axes]
    print("Limits, Nm", [float(arm.actuator(name).forcerange[1]) for name in axes])
    # Gravity is linear in mass. Remove both moving gripper bodies, then
    # restore J5 and its support as an estimated point load on the roll axis.
    for angles in [(12, -12, 0), (89, -99, -80)]:
        for name, angle in zip(axes, angles):
            data.joint(name).qpos[0] = np.deg2rad(angle)
        mj.mj_forward(arm, data)
        wrist = data.body("wrist")
        print(
            "Shoulder, elbow, pitch (deg)",
            angles,
            "J4 radius (mm)",
            round(wrist.xpos[0] * 1000),
        )
        original = data.qfrc_bias.copy()

        def gravity(grams, point, body="hand"):
            torque = np.zeros(arm.nv)
            mj.mj_applyFT(
                arm,
                data,
                arm.opt.gravity * (grams / 1000),
                np.zeros(3),
                point,
                arm.body(body).id,
                torque,
            )
            return torque

        def load(grams, mm, wrist=wrist):
            point = wrist.xpos + wrist.xmat.reshape(3, 3) @ [mm / 1000, 0.011781, 0]
            return gravity(grams, point)

        bare = original.copy()
        for name in ("hand", "hook"):
            bare += gravity(arm.body(name).mass[0] * 1000, data.body(name).xipos)
        base = bare - load(80, 60)
        # Hypothetical HX-65HM at J3, replacing the 45 g motor.
        elbow_delta = gravity(143.5 - 45, data.body("fore").xpos, "fore")
        print("Original", np.abs(original[indices]).round(3))
        for grams, mm, payload in [
            (500, 190, 0),
            (500, 190, 100),
            (500, 150, 100),
            (350, 150, 100),
        ]:
            result = base - load(grams, mm) - load(payload, mm + 100)
            print(
                grams,
                mm,
                payload,
                np.abs(result[indices]).round(3),
                "with heavier J3",
                np.abs((result - elbow_delta)[indices]).round(3),
            )


if __name__ == "__main__":
    main()
