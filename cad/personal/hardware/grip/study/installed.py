"""Resolve the actual two branches, fourteen backing pads and elastic laws in each pose.

Do not put a virtual actuator at each joint. Keep all lever arms, even the small
cross-coupling at a spread hinge. Use one fixed contact centre per installed pad,
transformed with its own phalanx, also in the alternative bottle placements.
"""

import argparse
import csv
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from hardware.assist.geometry import Assist
from hardware.frames import write
from hardware.wear import paths, travel

from ..distal import route
from ..sim.model import BASE, BONES, DIGITS, GRIP
from .fit import HERE, RADIUS, unit


def revise(fit, a, sleeves, law, glove):
    pose = {n: np.array(q) for n, q in fit["angles_deg"].items()}
    states, branches = a.state(pose), a.routes(pose)
    revised = {}
    for n in DIGITS:
        q = pose[n]
        one, rims, p = route.solve(n, q)
        arms, turns = travel.moment_arms(route.kin(), one, n + "_flex", rims, p)
        spring = law["thumb" if n == "thumb" else "fingers"]
        if n != "thumb":
            spring = spring[n]
        force, rate = [], []
        keys = ("mcp", "ip") if n == "thumb" else ("mcp", "pip", "dip")
        for x, key in zip(q[1:], keys, strict=True):
            row = spring["joints"][key]
            tab = np.array(row["table"])
            if not tab[0, 0] <= x <= tab[-1, 0]:
                raise ValueError((n, key, x))
            arm = np.interp(x, tab[:, 0], tab[:, 2])
            force.append(np.interp(x, tab[:, 0], tab[:, 4]))
            rate.append(arm**2 * row["rate_N_per_mm"])
        drag = {
            k: glove[n]["poses"]["bottle"]["web_" + k]["opening_moment_Nmm"]
            for k in ("seated", "floating")
        }
        line = {
            "arm_mm": arms,
            "wrap_rad": np.deg2rad(sleeves[n + "_flex"] + turns),
            "spring_nmm": force,
            "return_rate_nmm_rad": rate,
            "film_nmm": drag,
        }
        if n != "thumb":
            key = n + "_assist"
            s = states[key]
            # First four points end at the fixed eyelet. The subsequent
            # tongue and anchor contacts are all on the same moving part.
            wrap = paths.turns(branches[key])[:4].sum()
            line["assist_arm_mm"] = [s["spread_arm_mm"], s["mcp_arm_mm"]]
            line["assist_wrap_rad"] = np.deg2rad(sleeves[key] + wrap)
        revised[n] = line
    return revised


def installed_contacts(fit, model, pads, first):
    down, center = np.array(fit["axis_down"]), np.array(fit["center_mm"])
    data = mj.MjData(model)
    data.qpos[:] = np.deg2rad(np.concatenate([fit["angles_deg"][n] for n in DIGITS]))
    mj.mj_forward(model, data)
    for r in fit["supports"]:
        j = r["bone"]
        if j not in pads:
            continue
        pad = pads[j]
        body = model.body(BONES[j]).id
        assert BONES[j] == pad["body"]
        rot = data.xmat[body].reshape(3, 3)
        # Curves start at first film contact, not the closest surface sample to the load centroid.
        # Calibrate height there once. Keep that location fixed for every other placement.
        if first and j:
            skin0 = (
                np.asarray(pad["bottle_pose_hand_mm"]["contact_mm"])
                - pad["gap_before_foam_mm"]
                * np.asarray(pad["bottle_pose_hand_mm"]["directions"])[:, 0]
            )
            pad["local_first_mm"] = rot.T @ (skin0 - data.xpos[body] * 1000)
        skin = rot @ pad["local_first_mm"] + data.xpos[body] * 1000
        along = (skin - center) @ down
        spoke = skin - center - along * down
        radial = unit(spoke)
        hit = center + along * down + RADIUS * radial
        basis = np.column_stack([-radial, np.cross(radial, down), -down])
        jac = np.zeros((3, 19))
        if j:
            mj.mj_jac(model, data, jac, None, 0.001 * hit, body)
        r.update(
            skin_mm=skin,
            contact_mm=hit,
            axis_mm=float(along),
            directions=basis,
            gap_mm=float(np.linalg.norm(spoke) - RADIUS),
            levers_mm=jac.T @ basis * 1000,
        )
    return fit


def recalculate(path=GRIP / "returns/law.json"):
    law = json.loads(path.read_text())
    glove = json.loads((GRIP / "glove/report.json").read_text())["sizes"]["S"]["along"]
    with (GRIP / "bench_fit/lines.csv").open() as stream:
        sleeves = {
            row["tube"]: float(row["wrap_deg"]) for row in csv.DictReader(stream)
        }
    pads = {
        v["bone"]: v
        for v in json.loads((GRIP / "contact_pads/contacts.json").read_text())[
            "contacts"
        ].values()
    }
    assert sorted(pads) == list(range(1, 13)) + [14, 15]
    # The little finger sweeps past the visually closest point of the skin.
    # Place the load on the real 2 mm EVA face, not on that unsupported film.
    palm = json.loads((GRIP / "pad/report.json").read_text())["bottle"]
    contact = np.array(palm["first_touch_xyz"])
    ray = contact - np.array(palm["bottle_centre_mm"])
    down = np.array(json.loads((GRIP / "target.json").read_text())["axis_down"])
    normal = unit(ray - down * (ray @ down))
    first_touch = contact - normal * 0.12
    pads[0] = {"body": "world", "local_first_mm": first_touch}
    model = mj.MjModel.from_xml_path(str(BASE))
    assist = Assist()
    fits = json.loads((HERE / "fits.json").read_text())
    for fit in fits:
        fit["revised"] = revise(fit, assist, sleeves, law, glove)
        installed_contacts(fit, model, pads, fit is fits[0])
    write(HERE / "installed.json", fits)
    for n, line in fits[0]["revised"].items():
        print(n, np.round(line["arm_mm"], 2), np.round(line["spring_nmm"], 2))
    print(
        "Installed gaps in mm", np.round([r["gap_mm"] for r in fits[0]["supports"]], 3)
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--law", type=Path, default=GRIP / "returns/law.json")
    recalculate(parser.parse_args().law)
