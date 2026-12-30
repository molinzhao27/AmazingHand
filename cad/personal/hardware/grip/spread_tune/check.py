"""Fit, travel and stop checks of the soft link in the rack's tray. Writes check.json.   python check.py   (under a minute)"""

import json
from itertools import combinations
from math import pi

import link as k
import model as m
import trimesh

r = k.r
RUN_ON = m.RADIUS * pi - m.SLACK - m.PLAY       # most the fork can move in a full 180 degree turn
vol = lambda a, b: sum(v.Volume() for v in a.intersect(b).solids().vals())  # noqa: E731


FIXED = {"link_base", "link_lid", "line_hood"}


def overlaps(name, first, **state):
    parts, bad = k.unit(**state), []
    box = {n: s.val().BoundingBox() for n, s in parts.items()}
    hit = lambda p, q: all(min(getattr(p, c + "max"), getattr(q, c + "max")) > max(getattr(p, c + "min"), getattr(q, c + "min")) for c in "xyz")  # noqa: E731
    for a, b in combinations(parts, 2):
        if not first and {a, b} <= FIXED:   # they never move, the first state covers them
            continue
        if hit(box[a], box[b]) and (v := vol(parts[a], parts[b])) > 0.01:
            bad.append([name, a, b, round(v, 3)])
    # a 1 mm rod, twice the braid, along both lines as far as their knots
    for n, y0, y1 in (("drum line", -60, box["fork"].ymin + 5), ("hand line", box["hand_shuttle"].ymax - 5, r.BAY_L + 20)):
        rod = r.ycyl(0, k.AX, y0, y1, 0.5)
        bad += [[name, n, p, round(v, 3)] for p, s in parts.items() if (v := vol(rod, s)) > 0.001]
    heads = [round(f(parts[n].val().BoundingBox()), 1) for n, f in (("post_tongue", lambda q: q.ymin), ("post_hand", lambda q: q.ymax))]
    gaps = dict(post_heads_y=heads, fork_to_rear_wall=round(box["fork"].ymin - r.TRAY_IN[0], 2), hand_shuttle_to_front_wall=round(r.TRAY_IN[1] - box["hand_shuttle"].ymax, 2),
                lead_to_lid=round(16.2 - box["lead"].zmax, 2) if "lead" in box else None, tongue_to_hand_shuttle=round(box["hand_shuttle"].ymin - box["tongue"].ymax, 2))
    return bad, gaps


def main():
    lo, hi = k.LOOP_L
    states = {f"rest, {x:g} mm loop": dict(loop=x) for x in (lo, k.LOOP_SHOWN, hi)}
    states |= {"hand shuttle on the front wall": dict(pull=-k.REST), "working": dict(pull=4, stretch=6), "drum run on to 180 degrees, longest loop": dict(loop=hi, pull=0, stretch=RUN_ON),
               "narrowest web": dict(web=k.WEBS[0]), "widest web": dict(web=k.WEBS[-1]), "pin broken": dict(pull=2, stretch=5, broken=True, back=10)}
    bad, gaps = [], {}
    for n, st in states.items():
        b, gaps[n] = overlaps(n, not gaps, **st)
        bad += b
    mesh = {p.stem: trimesh.load(p) for p in sorted((k.HERE / "stl").glob("*.stl"))}
    u = k.unit()
    pin, fork, tongue = u["lead"], u["fork"], u["tongue"]
    cheek = r.box(-m.FORK / 2, m.FORK / 2, -50, 200, 0, 30)
    pushed = lambda s, d: vol(pin.translate((0, d, 0)), s)  # noqa: E731
    # push the pin 0.25 mm each way: the fork must stop it in front, only outside the fork gap, the tongue only at the web
    fork_touch, web_touch = pin.translate((0, 0.25, 0)).intersect(fork), pin.translate((0, -0.25, 0)).intersect(tongue)
    web_box = web_touch.val().BoundingBox()
    lanes = json.loads((k.HERE / "report.json").read_text())["lanes"]
    need = max(v["loop_mm"] for q in lanes.values() for v in q.values())
    slot = (r.TRAY[0] + 10 - 2.5, r.TRAY[1] - 10 + 2.5)     # ../rack link_lid
    checks = {
        "no overlap and a clear line path in every state": not bad,
        "the fork stops the pin only at its cheeks": pushed(fork, 0.25) > 0.01 and vol(fork_touch, cheek) < 1e-6,
        "only the web pushes the pin, over its own width": abs(web_box.xlen - k.WEBS[6]) < 0.05,
        "a pin that bounces meets the lid before it leaves its slots": k.Z1 - (16.2 - m.LEAD_D) > 0.1,
        "a full 180 degree turn never puts the fork on the rear wall": k.retreat(hi) > RUN_ON + 1,
        "post screws M2x10 do not stand out below": 10 <= k.Z1 - (k.Z0 + k.FLOOR + 0.3),
        "post heads stay inside the lid slot": all(slot[0] <= g["post_heads_y"][0] and g["post_heads_y"][1] <= slot[1] for g in gaps.values()),
        "webs cover 160 to 290 MPa lead for every lane": all(k.WEBS[0] <= m.web_for(t, s) <= k.WEBS[-1] for t in json.loads((k.HERE / "report.json").read_text())["break_target_N"].values() for s in (160, 290)),
        "the shortest loop stretches 50 % or less at work": need / lo <= 0.5,
        "meshes closed": all(q.is_watertight for q in mesh.values()),
        "web steps change the break by 12 % or less": max(m.lead_break(b, 220) / m.lead_break(a, 220) for a, b in zip(k.WEBS, k.WEBS[1:])) <= 1.12,
    }
    cheek_t = (r.SHUTTLE["w"] - m.FORK) / 2
    loads = {"pin on one cheek at 8 N, MPa (0.2 mm wide contact)": round(4 / (cheek_t * 0.2), 1), "cheek pulled at 8 N, MPa": round(4 / (cheek_t * 5.7), 2),
             "narrowest web as a stub at 8 N, MPa": round(8 * 0.5 * 6 / (k.WEBS[0] * 3.0**2), 1)}
    rep = dict(status="CAD and hand calculation only", run_on_mm=round(RUN_ON, 1), overlaps=bad, gaps_mm=gaps, loads=loads, checks=checks, failed=[c for c, v in checks.items() if not v])
    (k.HERE / "check.json").write_text(json.dumps(rep, indent=1) + "\n")
    print(json.dumps(rep, indent=1))
    raise SystemExit(bool(rep["failed"]))


if __name__ == "__main__":
    main()
