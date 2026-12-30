"""Do the middle, ring and little check cord cartridges fit the finished hand, and do they slice?

    cd cad/personal && export PYTHONPATH=. PY=/Users/molin/AmazingHand/.venv/bin/python
    $PY hardware/synchronizer/check_fingers.py            # fit, fingers.json
    $PY hardware/synchronizer/check_fingers.py --slice    # Kobra X, fingers_slicing.json. Can run alongside

Uses the 67 solids of ../assembly/hand_10.step (via ../access), all ten lines, the return cords and all fitted
cords together. Rigid nominal CAD, sampled poses: no print error, friction, knots under load or glove.
"""

import json
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from itertools import combinations
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh as tm

import cad
import fingers as F
import study
from strap import A, BRAID, HERE, M, NONE, SPRING, Statics, digit, fitted_for, hand, into_mujoco, poses
from hardware import cords
from hardware.access import audit
from hardware.access.probes import EPS, FINGERS, K, META, link_frame, move, placed, reach
from hardware.frames import ASM, CARRIER, ROOT, write
from hardware.poses import presets
from hardware.wear.lips import tools as lip
from printing import check_slicing as slicer

HAND = presets(K)
SPREADS = (0.0, 0.5, 1.0)
NEAR = 3.0  # gaps are searched up to here, mm
cartridge = lru_cache(F.Cartridge)


def body(shape):
    v, f = shape.tessellate(0.01, 0.15)
    m = tm.Trimesh([p.toTuple() for p in v], f)
    m.merge_vertices(digits_vertex=5)
    out = mf.Manifold(mf.Mesh(m.vertices.astype(np.float32), m.faces.astype(np.uint32)))
    assert out.status() == mf.Error.NoError and abs(out.volume() - shape.Volume()) < max(0.02, 0.01 * shape.Volume()), out.status()
    return out


# ------------------------------------------------------------------ one finger on the bench
def walls(c):
    """Least plastic between each new cut and the voids already there, or the next cut. Measured on the cutters."""
    D, y, side = c.D, c.D.piv, c.f.screw_side * c.s  # side: the dorsal clamps, with the cord drawn at +X
    gap = lambda a, *b: min(a.distance(x) for x in b)
    chan = lambda j, s: F.rod((0, y[j], s * D.line_r[j]), (0, y[j + 1], s * D.line_r[j + 1]), digit.CHANNEL_D)
    pin = lambda j, d: digit._cyl_x(y[j], d / 2, -20, 20)
    clamp = lambda j: digit._screw(*digit._clamp(D, j), side)
    lips = lambda j, fork: lip(D, j, fork, y[j] + digit._guide_y(D, j)[0 if fork else 1], -D.line_r[j], np.array([0, -1.0 if fork else 1.0, 0]))
    p, m, t, b = (c.cuts[k] for k in ("proximal", "middle", "distal", "base"))
    ears = digit._cyl_x(0, D.R[0] + digit.RADIAL_GAP, D.t[0] / 2, 25)
    slot = digit._cyl_x(y[1], D.R[1] + digit.RADIAL_GAP, -D.t[1] / 2 - digit.SIDE_GAP, D.t[1] / 2 + digit.SIDE_GAP)
    q, w = y[2] + digit._guide_y(D, 2)[1] + digit.STOPPER_Y, digit.POCKET_W / 2
    pocket = F.box(-w, w, q, q + digit.POCKET_L, -20, -D.line_r[2] + 1.7)
    elastic = F.rod((0, y[2], D.line_r[2]), (0, digit._clamp(D, 2)[0] + 2, D.line_r[2]), digit.CHANNEL_D)
    g = F.K.Geometry(c.name, c.spec)
    lug = F.box(g.k.arm - 1.7, g.k.arm + 1.7, g.y(2.0), g.y(4.8), -20, -g.r + 1.7)
    centre = F.rod((0, -20, -g.r), (0, 0, -g.r), digit.CHANNEL_D)
    screw = t["pilot"].fuse(t["recess"])
    return {
        "base: tunnel to curl line": gap(b["tunnel"], centre, *lip(D, 0, True, digit._guide_y(D, 0)[0], -D.line_r[0], np.array([0, -1.0, 0]))),
        "base: plastic the knot bears on": digit._guide_y(D, 0)[0] - c.rear - F.KNOT_DEEP,
        "base: knot seat to spread line pocket": gap(b["knot"], lug),
        "proximal: trough to centre tunnels": gap(p["trough"], chan(0, -1), chan(0, 1), *lips(0, False), *lips(1, True)),
        "proximal: trough to MCP socket": gap(p["trough"], ears),
        "proximal: trough to PIP slot": gap(p["trough"], slot),
        "proximal: trough to PIP dowel": gap(p["trough"], pin(1, digit.PIN_PRESS_D)),
        "proximal: trough to dorsal clamp": gap(p["trough"], clamp(0)),
        "proximal: funnels to centre tunnels": min(gap(p[k], chan(0, -1), chan(0, 1)) for k in ("funnel_a", "funnel_b")),
        "middle: tunnel to centre tunnels": gap(m["tunnel"], chan(1, -1), chan(1, 1)),
        "middle: tunnel to dowels": gap(m["tunnel"], pin(1, digit.PIN_RUN_D), pin(2, digit.PIN_PRESS_D)),
        "middle: tunnel to dorsal clamp": gap(m["tunnel"], clamp(1)),
        "distal: groove floor to dowel": F.DIP_FLOOR - digit.PIN_RUN_D / 2,
        "distal: tunnel to dorsal elastic": gap(t["tunnel"], elastic),
        "distal: tunnel to flexor pocket": gap(t["tunnel"], pocket),
        "distal: screw to flexor pocket": gap(screw, pocket),
        "distal: screw to dorsal elastic and clamp": gap(screw, elastic, clamp(2)),
        "distal: side hole to screw": gap(t["side_hole"], t["pilot"]),
        "rib between the two grooves": F.RIB - digit.GROOVE_W / 2,
    }


def bench(name):
    c = cartridge(name)
    old, new = c.parts
    ref = json.loads((ASM / "hand_10.json").read_text())["parts"]
    parts = {k: dict(approved_mm3=ref[f"{name}_{k}"]["volume_mm3"], start_error_mm3=old[k].Volume(1e-7) - ref[f"{name}_{k}"]["volume_mm3"],
                     removed_mm3=old[k].Volume(1e-7) - new[k].Volume(1e-7), added_mm3=new[k].cut(old[k]).Volume(), solids=len(new[k].Solids()))
             for k in F.BONES}
    outside = {k: s.cut(old[F.BONES[b]]).Volume() for k, (b, s) in c.bits.items() if k != "knot"}
    ys = np.linspace(0.15, 0.85, 15) * c.D.piv[1]
    kept = np.min([cad.section(new["proximal"], y) / cad.section(old["proximal"], y) for y in ys], axis=0)
    rng = np.random.default_rng(1)
    L, hooks = c.seat, [c.hooks(q) for q in (c.lo, c.hi, *rng.uniform(c.lo, c.hi, (200, 3)))]
    spare = min(min(h[0] - L["trough"][0], L["trough"][1] - h[1]) for h in hooks)
    opened = {k: np.subtract(*c.hooks(q)[::-1]) - L["body"] for k, q in {**poses(name), "MCP open, rest bent": [c.lo[0], 100, 75]}.items()}
    # Same law as the simulation: the drawn cord against Path3, and Path3 inside MuJoCo.
    law = {k: opened[k] - (c.path(q) - c.path(c.rest)) for k, q in poses(name).items()}
    _, tendon = into_mujoco(A.trimmed(A.REFERENCE_K), fitted_for(name), name)
    return dict(parts=parts, walls_mm=walls(c), bought_parts_outside_outline_mm3=outside,
                section_kept=dict(zip(("area", "finger_bending", "sideways_bending"), kept)),
                trough_mm=L["trough"][1] - L["trough"][0], least_spare_travel_mm=spare, spring_open_mm=opened,
                drawn_cord_minus_law_mm=law, mujoco_length_law_error_mm=tendon,
                cord_length_mm=sum(np.linalg.norm(np.diff(x, axis=0), axis=1).sum() for x in c.line(c.rest)))


# ------------------------------------------------------------------ in the hand
def index_bodies(q):
    a, b = cad.line(q)
    out = {"cord_a": cad.tube(a, BRAID - 0.06), "cord_b": cad.tube(b, BRAID - 0.06), "spring": F.rod(tuple(a[-1]), tuple(b[0]), SPRING["od"] - 0.02)}
    return out | {k: cad.pose(s, q, b) for k, (b, s) in cad.hardware().items() if k != "spring"}


def test_poses():
    """Eight hand poses, each with the four long fingers at three spreads, and hard cases for the cord itself."""
    out = {}
    for k, p in HAND.items():
        for s in SPREADS:
            out[f"{k}, spread {s:.0%}"] = {n: np.r_[K.interfaces[n]["limits"][1] * s, v[1:]] if n in FINGERS else v for n, v in p.items()}
    hard = {"MCP held": (28, 90, 60), "middle joints bent": (10, 100, 75), "all joints at the end": (90, 100, 75)}
    for k, q in hard.items():
        for one in F.FITS:  # neighbours stay at rest, or all bend alike
            out[f"{one}, {k}"] = {**HAND["rest"], one: np.r_[0.0, q]}
        out[f"all, {k}"] = {**HAND["rest"], **{n: np.r_[0.0, q] for n in FINGERS}}
    return out


def ten_lines(pose):
    """The ten tendons and the four return cords, as the hand's own checks draw them."""
    guides = json.loads((ASM / "hand_10.json").read_text())["approach"]["guides"]
    fixed, w, out = audit.line_paths(), K.world(pose), {}
    for n in M.NAMES:
        local = fixed[n](pose[n][0])
        for k, pts in local.items():
            out[f"{n}_{k}"] = np.vstack([guides[f"{n}_{k}"]["path_mm"], pts[1:]]) if f"{n}_{k}" in guides else np.asarray(pts)
        out[f"{n}_flex"] = np.vstack([out[f"{n}_flex"], cords.finger_path(K, n, pose, w)])
    return out


def in_hand(job):
    """One pose: every cord, spring, screw and knot against the hand, the lines and each other."""
    label, pose = job
    cart = {n: cartridge(n) for n in F.FITS}
    T, new = K.transforms(pose), {}
    for n in F.FITS:
        for k in F.BONES:
            new[f"{n}_{k}"] = move(SOLIDS[f"{n}_{k}"], T[META[f"{n}_{k}"]["bone"]])
    for k in F.BONES:
        new[f"index_{k}"] = move(SOLIDS[f"index_{k}"], T[META[f"index_{k}"]["bone"]])
    world = {p: new.get(p) or placed(p, pose) for p in META}
    extra = {}
    for n in ("index", *cart):
        q = pose[n][1:]
        base = T[CARRIER[n]] @ K.specs[n].frame
        for k, s in (index_bodies(q) if n == "index" else cart[n].bodies(q)).items():
            extra[f"{n}_{k}"] = move(body(s), base)
    lines = {k: audit.tube(v) for k, v in ten_lines(pose).items()}
    hit, near = {}, dict.fromkeys(("other digit", "ten lines", "fixed knuckle", "other cartridge"), NEAR)
    box = {id(o): np.array(o.bounding_box()) for o in (*extra.values(), *world.values(), *lines.values())}

    def test(a, s, b, o, group=None):
        A, B = box[id(s)], box[id(o)]
        apart = np.linalg.norm(np.maximum(0, np.maximum(A[:3] - B[3:], B[:3] - A[3:])))
        if apart == 0 and (v := (s ^ o).volume()) > EPS:
            hit[f"{label}: {a} in {b}"] = round(v, 4)
        if group and apart < near[group]:
            near[group] = min(near[group], s.min_gap(o, near[group]))

    for e, s in extra.items():
        n, k = e.split("_", 1)
        for p, o in world.items():
            if (k, p) != ("clamp_screw", f"{n}_distal"):  # its thread cuts into the 1.6 mm pilot
                d = p.split("_")[0]
                test(e, s, p, o, "fixed knuckle" if p == "palm_10" else "other digit" if d in M.NAMES and d != n else None)
        for p, o in lines.items():
            test(e, s, "line " + p, o, "ten lines")
    for a, b in combinations(extra, 2):
        if a.split("_")[0] != b.split("_")[0]:
            test(a, extra[a], b, extra[b], "other cartridge")
    # The cartridges only lose material. Checked all the same against everything outside their own finger.
    for a, s in new.items():
        for p, o in world.items():
            if a.split("_")[0] != p.split("_")[0]:
                test(a, s, p, o)
    return label, hit, near


def controls(name):
    """Probes that must collide, or a clear result means nothing. Then: does the base slide on with its knot in?"""
    c = cartridge(name)
    new, bits = {k: body(s) for k, s in c.parts[1].items()}, {k: body(s) for k, s in c.bodies(c.rest).items()}
    prox = body(c.pose(c.parts[1]["proximal"], c.rest, 1))
    hit = lambda a, b, by: (a.translate(by) ^ b).volume() > EPS
    must = {"spring 0.4 mm inwards": hit(bits["spring"], prox, (-0.4 * c.s, 0, 0)), "cord 0.6 mm inwards": hit(bits["cord_b"], prox, (-0.6 * c.s, 0, 0)),
            "knot 0.6 mm forwards": hit(bits["knot"], new["base"], (0, 0.6, 0))}
    fixed = body(F.K._local(name)[1])
    slide = max((bits["knot"].translate((0, float(d), 0)) ^ fixed).volume() for d in np.arange(0, 25, 0.25))
    return dict(must_collide=must, knot_overlap_while_sliding_on_mm3=slide)


def load(solids):
    global SOLIDS
    SOLIDS = {k: mf.Manifold(mf.Mesh(v.astype(np.float32), f.astype(np.uint32))) for k, (v, f) in solids.items()}


def meshes(name):
    if name == "index":
        place, new = F.K._loc(np.asarray(K.specs["index"].frame, float)), cad.build()[1]
        ms = {k: F.Part(k, "link", cad.pose(new[k], np.array(cad.SPEC.rest, float), F.BONES.index(k)).moved(place)).mesh() for k in F.BONES}
    else:
        c = cartridge(name)
        ms = {k: F.hand_mesh(c, k) for k in F.BONES}
    return {f"{name}_{k}": (m.vertices, m.faces) for k, m in ms.items()}


def access(name):
    """A straight driver on the new clamp screw: how far out from its head is it free?"""
    c = cartridge(name)
    j, z, out = 2, c.hole[1], {}
    rows = {"rest": HAND["rest"], "straight": HAND["straight"]}
    for other in FINGERS:
        if other != name:  # one neighbour folded away
            rows[f"rest, {other} folded"] = {**HAND["rest"], other: HAND["folded"][other]}
    rows["rest, all others folded"] = {n: v if n in (name, "thumb") else HAND["folded"][n] for n, v in HAND["rest"].items()}
    for label, pose in {"finger alone": None, **rows}.items():
        T = K.transforms(pose or HAND["rest"])
        bone = T[META[f"{name}_distal"]["bone"]]
        f = bone @ link_frame(name, j)
        head = f[:3, :3] @ np.array([c.s * (c.f.recess + BRAID + F.HEAD_H), c.f.screw, z]) + f[:3, 3]
        names = [p for p in META if (p.startswith(name + "_") if pose is None else True) and p != f"{name}_distal"]
        u = f[:3, 0] * c.s
        out[label] = {f"{d:g} mm": (lambda h: h[0][:2] if h else ">60")(reach(head, u, d / 2, 60, names, pose or HAND["rest"])) for d in (4, 10)}
    return out


# ------------------------------------------------------------------ print files
def sliced(name):
    files = [HERE / f"stl/{name}_{k}_trial.stl" for k in F.BONES]
    with tempfile.TemporaryDirectory() as tmp:
        r = slicer.job(f"{name}_check_cord", files, False, Path(tmp), False)
    base = {k: ROOT / f"assembly/stl/{name}_{'splay_base' if k == 'base' else k}.stl" for k in F.BONES}
    r["approved_part_overhangs"] = {k: slicer.overhangs(tm.load(f), {}) for k, f in base.items()}
    return {k: r[k] for k in ("parts", "time", "grams_total", "printed_xy_mm", "slicer_warnings", "overhangs_reaching_2mm_or_starting_in_air",
                              "approved_part_overhangs", "checks")}


def files(name):
    out = {}
    for k in F.BONES:
        m = tm.load_mesh(HERE / f"stl/{name}_{k}_trial.stl")
        hand_file = tm.load_mesh(ROOT / f"assembly/stl/{name}_{'splay_base' if k == 'base' else k}.stl")
        out[k] = dict(closed=bool(m.is_volume and m.body_count == 1), on_bed=bool(abs(m.bounds[0, 2]) < 0.005), size_mm=m.extents,
                      size_change_mm=float(np.abs(m.extents - hand_file.extents).max()), volume_mm3=m.volume)
    return out


def effect(name):
    def worst(s):
        i, want = M.NAMES.index(name), poses(name)
        return {p: max(s.drift(s.settle(hand()[1][p][i], o, start=want[p]), want[p]) for o in M.GRAVITY) for p in ("rest", "straight", "fist")}
    return dict(no_cord=worst(Statics(NONE, name)), with_cord=worst(Statics(fitted_for(name), name)))


def slice_all():
    with ProcessPoolExecutor(3) as pool:
        plates = dict(zip(F.FITS, pool.map(sliced, F.FITS)))
    ok = all(all(p["checks"].values()) for p in plates.values())
    write(HERE / "fingers_slicing.json", dict(scope="Sliced only, nothing printed. No supports.", ok=ok, plates=plates,
          settings=slicer.SETTINGS | {"printer": slicer.MACHINE.stem, "filament": slicer.FILAMENT.stem}))
    print({n: (p["time"], p["grams_total"], p["slicer_warnings"], [k for k, v in p["checks"].items() if not v]) for n, p in plates.items()})
    raise SystemExit(not ok)


def blocked(name):
    """An object stops the proximal bone. Longest and hardest the spring can then be pulled, and the curl line it takes.

    The joint stops end the motion, so this is a limit for any curl force. The cord is taken as rigid and set 0.2 mm
    tight, the spring 10 % stiff and at the top of its initial tension. Stresses: Wahl for the coils, bending at the loop,
    against 2211 / d^0.145 MPa for music wire (ASTM A228, minimum).
    """
    c, s = cartridge(name), F.spring_for(name)
    stops = c.hi + digit.STOP_GAP
    open_at = lambda m: float(np.subtract(*c.hooks([m, *stops[1:]])[::-1]) - c.seat["body"])
    room, d, D = s["max_length"] - s["free"], s["wire"], s["od"] - s["wire"]
    C, su = D / d, 2211 / d**0.145
    st, rows = Statics(fitted_for(name), name), {}
    plain = Statics(NONE, name)
    for m in (c.lo[0], 10, 24, 45):
        need = {}
        for label, x in (("cord", st), ("no_cord", plain)):
            q, wrap, end = [m, 35, 15], None, None
            for u in np.arange(0, 30, 0.2):
                q = x.settle(u, "none", start=q, mcp=m)
                f = x.flexor(q, u)
                wrap = f if wrap is None and q[1] >= 80 and q[2] >= 50 else wrap
                if q[1] >= c.hi[1] - 0.5 and q[2] >= c.hi[2] - 0.5:
                    end = f
                    break
            need[label] = dict(curl_N_for_pip80_dip50=wrap, curl_N_at_both_stops=end)
        rows[f"MCP held at {m:g}"] = dict(spring_opens_mm=open_at(m), load_N=s["initial"] + s["rate"] * open_at(m), **need)
    x = max(r["spring_opens_mm"] for r in rows.values())
    hard = s["initial"] + s["initial_tol"] + 1.1 * s["rate"] * (x + 0.2)
    peak = study.free_travel(st)
    return dict(spring=s, rows=rows, worst_open_mm=x, share_of_allowed_stretch=x / room, share_when_set_0p2_tight=(x + 0.2) / room,
                worst_load_N=s["initial"] + s["rate"] * x, share_of_allowed_load=(s["initial"] + s["rate"] * x) / s["max_load"],
                worst_load_with_tolerances_N=hard, share_of_allowed_load_with_tolerances=hard / s["max_load"],
                coil_stress_share_of_strength=8 * hard * D / np.pi / d**3 * ((4 * C - 1) / (4 * C - 4) + 0.615 / C) / su,
                loop_stress_share_of_strength=hard * (16 * D / np.pi / d**3 * (4 * C * C - C - 1) / (4 * C * (C - 1)) + 4 / np.pi / d**2) / su,
                most_cord_pull_posing_freely_N=peak["cord_n"], most_extra_curl_pull_posing_freely_N=peak["extra_flexor_n"])


def main():
    with ProcessPoolExecutor(6) as pool:
        jobs = {f.__name__: {n: pool.submit(f, n) for n in F.FITS} for f in (bench, access, files, effect, controls, blocked)}
        solids = {k: v for part in pool.map(meshes, ("index", *F.FITS)) for k, v in part.items()}
        rep = {n: {k: v[n].result() for k, v in jobs.items()} for n in F.FITS}
    with ProcessPoolExecutor(6, initializer=load, initargs=(solids,)) as crew:
        rows = list(crew.map(in_hand, test_poses().items()))
    hits = {k: v for _, h, _ in rows for k, v in h.items()}
    near = {k: min((n[k], label) for label, _, n in rows) for k in rows[0][2]}
    held = {n: rep[n]["blocked"] for n in F.FITS}
    b = [rep[n]["bench"] for n in F.FITS]
    checks = dict(
        starts_from_the_approved_parts=all(abs(p["start_error_mm3"]) < 0.02 for r in b for p in r["parts"].values()),
        only_removes_material=all(p["added_mm3"] < 1e-3 and p["solids"] == 1 for r in b for p in r["parts"].values()),
        walls_as_index_or_thicker=min(v for r in b for v in r["walls_mm"].values()) >= F.MIN_WALL - 1e-6,
        spring_and_screw_inside_the_old_outline=max(v for r in b for v in r["bought_parts_outside_outline_mm3"].values()) < 1e-3,
        spring_free_over_the_whole_joint_range=min(r["least_spare_travel_mm"] for r in b) > 0.55,
        spring_under_80_percent_of_its_stretch=max(r["share_when_set_0p2_tight"] for r in held.values()) < 0.8,
        spring_load_within_rating_with_tolerances=max(r["share_of_allowed_load_with_tolerances"] for r in held.values()) < 1,
        spring_shut_while_posing=all(r["most_cord_pull_posing_freely_N"] < r["spring"]["initial"] - r["spring"]["initial_tol"] for r in held.values()),
        cord_follows_the_simulated_law=max(abs(v) for r in b for v in r["drawn_cord_minus_law_mm"].values()) < 0.05
        and max(r["mujoco_length_law_error_mm"] for r in b) < 1e-4,
        nothing_overlaps_in_any_pose=not hits,
        probes_do_collide=all(all(rep[n]["controls"]["must_collide"].values()) for n in F.FITS),
        base_slides_on_with_the_knot_in=max(rep[n]["controls"]["knot_overlap_while_sliding_on_mm3"] for n in F.FITS) < 1e-3,
        clamp_screw_open_on_the_bench=all(rep[n]["access"]["finger alone"]["10 mm"] == ">60" for n in F.FITS),
        print_files_closed=all(p["closed"] and p["on_bed"] and p["size_change_mm"] < 0.05 for n in F.FITS for p in rep[n]["files"].values()))
    checks = {k: bool(v) for k, v in checks.items()}
    write(HERE / "fingers.json", dict(
        scope="Middle, ring and little check cord cartridges. Calculated from CAD. Nothing printed, threaded or loaded.",
        checks=checks, poses_checked=len(rows), overlaps_mm3=hits, least_gap_mm_up_to_3=near,
        fingers=rep))
    print(json.dumps(dict(checks=checks, near=near, hits=dict(list(hits.items())[:20]), blocked={n: {k: v for k, v in r.items() if k not in ("spring", "rows")} for n, r in held.items()}), indent=1, default=str))
    raise SystemExit(not all(checks.values()))


if __name__ == "__main__":
    slice_all() if "--slice" in sys.argv else main()
