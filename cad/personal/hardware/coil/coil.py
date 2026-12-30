"""Optional closed steel coil over the ten PTFE sheaths, and the metal end stops that carry its push. mm, N.

    python coil.py      # about 1 min: step/, dxf/, cut_list.csv, report.json

Rack frame as in layout/paths.py unless a name says `hand`. Nothing in bench/, release/ or layout/ is changed: their
solids are imported and only checked against. New parts: two flat keepers, C-shims. Bought: coils, M2 washers.
"""

import csv
import importlib
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from math import pi, radians
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[1]), str(HERE.parent / "sheaths")]
P = importlib.import_module("hardware.layout.paths")
B = importlib.import_module("hardware.layout.board")
R = importlib.import_module("hardware.release.release")
W = importlib.import_module("hardware.bench.bench")
import loss  # noqa: E402

V = cq.Vector
OD, WIRE = 3.175, 0.457  # Lee LEC018A 24 S: 1/8 in and 0.018 in
ID, CREST = OD - 2 * WIRE, (OD - WIRE) / 2  # CREST: radius where the last turn touches a flat stop
OD_TOL = 0.13  # Lee's figure for stock EXTENSION springs of 3.05 to 6.10 mm. Not confirmed for this coil
OD_MAX = OD + OD_TOL
STOCK = 610.0
PTFE = P.od

# --- keeper, hand frame, +X side. Flat 304 sheet
SHEET, HOLE = 0.8, 2.2
KEEP_X, KEEP_Z, KEEP_R = (21.8, 29.5), 9.2, 1.5
CAP_GAP = 0.2  # cap() starts this far in front of the adapter's rear face
# --- release face
WASHER = dict(od=5.0, id=2.2, t=0.3)  # DIN 125 A, M2
SHIMS = {0.1: 1, 0.2: 2}  # thickness: pieces per line. Any gap up to 0.5 in steps of 0.1
FIRST_CUT_EXTRA = 3.0
COMB_DRILLS = (3.4, 3.5, 3.6)
TO_RACK = np.array([0.0, P.y_wrist, P.axis])
TRIP = 12.0  # release/README.md: never above this


def disc(d, y0, y1, x=0.0, z=0.0):
    return W.rod(d, x, z, y0, y1)


def hand(s):
    return s.translate(V(*TO_RACK))


# ---------------------------------------------------------------- new parts
def keeper():
    """+X side in the hand frame, front face on the adapter. The other side is the same part turned about Y."""
    s = W.box(*KEEP_X, W.REAR - SHEET, W.REAR, -KEEP_Z, KEEP_Z)
    s = cq.Workplane(obj=s).edges("|Y").fillet(KEEP_R).val()
    return s.cut(*[disc(HOLE, W.REAR - 5, W.REAR + 5, W.PORT_X, z) for z in W.PORT_Z]).clean().Solids()[0]


def washer(y0):
    return disc(WASHER["od"], y0, y0 + WASHER["t"]).cut(disc(WASHER["id"], y0 - 1, y0 + 2))


def shim(t, y0=0.0):
    """Opening down, so it hangs on the tube."""
    r = WASHER["id"] / 2
    return disc(WASHER["od"], y0, y0 + t).cut(disc(2 * r, y0 - 1, y0 + 2), W.box(-r, r, y0 - 1, y0 + 2, -9, 0)).clean().Solids()[0]


def flat(s):
    """XZ part laid on XY for the cutter."""
    s = s.rotate(V(), V(1, 0, 0), 90)
    b = s.BoundingBox()
    return s.translate(V(-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))


# ---------------------------------------------------------------- lines
Y_COIL = (P.y1 + WASHER["t"], P.y2 - SHEET)  # between washer and keeper, no shim


def centreline(name, n=25):
    # The straight ends get their own points, so that one smooth edge can follow the whole run.
    y = np.r_[np.linspace(Y_COIL[0], P.y_start, 3)[:-1], np.linspace(P.y_start, P.y_end, n), np.linspace(P.y_end, Y_COIL[1], 3)[1:]]
    return P.paths(y, P.lift)[P.keys.index(name)]


def sweep(name, d, bore=0.0):
    q = [V(*p) for p in centreline(name)]
    path = cq.Wire.assembleEdges([cq.Edge.makeSpline(q, tangents=[V(0, 1, 0), V(0, 1, 0)])])
    s = cq.Solid.sweep(cq.Wire.makeCircle(d / 2, q[0], V(0, 1, 0)), [], path)
    long = np.linalg.norm(np.diff(P.paths(np.linspace(*Y_COIL, 2001), P.lift)[P.keys.index(name)], axis=0), axis=1).sum()
    if not s.isValid() or abs(s.Volume() / (pi / 4 * d**2 * long) - 1) > 1e-3:  # isValid alone lets twisted sweeps through
        raise ValueError(f"bad sweep: {name}")
    return s.cut(sweep(name, bore)).Solids()[0] if bore else s


def helix(turns, x, y0, z):
    """Real wire, for the joint detail. A hair thin so that closed turns do not merge."""
    w = cq.Wire.makeHelix(WIRE, turns * WIRE, CREST, V(x, y0 + WIRE / 2, z), V(0, 1, 0))
    p, t = w.positionAt(0), w.tangentAt(0)
    return cq.Workplane(cq.Plane(p, normal=t)).circle(WIRE / 2 - 0.004).sweep(cq.Workplane(obj=w), isFrenet=True).val()


def cut_list():
    y = np.linspace(P.y1, P.y2, 6401)
    q = P.paths(y, P.lift)
    m = P.metrics(q)
    out = {}
    for i, name in enumerate(P.keys):
        arc, turn = m[i, 0], radians(m[i, 1])
        gap = arc - WASHER["t"] - SHEET  # along the axis
        # Closed turns touch on the inside of a bend, so the coil is longer on its axis than when it lies straight.
        straight = gap - CREST * turn
        turns = int(straight / WIRE)
        out[name] = dict(line=i + 1, release_x=float(P.x[i]), wrist_x=float(P.target[i, 0]), wrist_z=float(P.target[i, 1]),
                         ptfe_mm=round(arc + W.STOP_Y - W.REAR + R.SHEATH_DEPTH, 1), space_on_axis_mm=round(gap, 1),
                         bend_allowance_mm=round(CREST * turn, 2), coil_first_cut_mm=round(straight + FIRST_CUT_EXTRA, 1),
                         coil_expected_mm=round(turns * WIRE, 1), turns=turns, expected_shim_mm=round(straight - turns * WIRE, 2),
                         min_radius_mm=round(m[i, 2], 1))
    return out


# ---------------------------------------------------------------- keeper on the split wrist
def hole_rows():
    """Worst case: the coil rests on one side of the tube and the tube on one side of the hole."""
    rows = []
    for h in (2.1, 2.2, 2.3, 2.4, 2.5):
        crest = PTFE / 2 + WIRE / 2 - (h - PTFE) / 2
        rows.append(dict(hole_mm=h, web_mm=round(3.6 - h, 2), lowest_crest_radius_mm=round(crest, 3), last_turn_stays_on_metal=crest >= h / 2,
                         tube_play_mm=round((h - PTFE) / 2, 2)))
    return rows


def seat(loads, off=0.0, bed=400.0, cell=0.05):
    """Rigid strip on a springy PETG bed that can push but not pull. The cap half lies CAP_GAP lower.

    loads: N on the five ports, lowest z first. off: resultant of every coil this far out from its axis (+ = over the cap).
    bed: N/mm3, from 2000 MPa over 5 mm, assumed. Returns loads and movements.
    """
    gx, gz = np.meshgrid(np.arange(KEEP_X[0] + cell / 2, KEEP_X[1], cell), np.arange(-KEEP_Z + cell / 2, KEEP_Z, cell))
    x, z = gx.ravel(), gz.ravel()
    solid = np.ones(len(x), bool)
    for c in W.PORT_Z:  # flared mouths, in both halves
        solid &= (x - W.PORT_X) ** 2 + (z - c) ** 2 > ((W.SEAT_D + 0.7) / 2) ** 2
    solid &= (x < W.PORT_X) | (abs(z) < 9.6)
    x, z = x[solid] - W.PORT_X, z[solid]
    g = np.where(x < 0, 0.0, CAP_GAP)
    A = np.column_stack([np.ones(len(x)), x, z])
    F = np.asarray(loads, float)
    rhs = np.array([F.sum(), F.sum() * off, (F * W.PORT_Z).sum()])
    u, k = np.array([0.01, 0.0, 0.0]), bed * cell**2

    def energy(u):
        return k / 2 * (np.maximum(A @ u - g, 0) ** 2).sum() - rhs @ u

    for _ in range(200):
        d = A @ u - g
        on = d > 0
        grad = k * A[on].T @ d[on] - rhs
        if abs(grad).max() < 1e-7:
            break
        step = -np.linalg.solve(k * A[on].T @ A[on] + 1e-9 * np.eye(3), grad)
        t = 1.0
        while energy(u + t * step) > energy(u) + 1e-14 and t > 1e-9:
            t /= 2
        u = u + t * step
    else:
        raise RuntimeError("keeper contact did not settle")
    p = np.maximum(A @ u - g, 0) * bed
    on_cap = p[x > 0].sum() * cell**2
    move = [u[0] + u[2] * c for c in W.PORT_Z]
    net = 2 * KEEP_Z - 5 * HOLE
    # Bending where the strip leaves the adapter: the cap's push times its arm.
    m = (p * x)[x > 0].sum() * cell**2 if on_cap else F.sum() * max(off, 0)
    return dict(push_N=round(F.sum(), 1), off_centre_mm=off, on_cap_N=round(on_cap, 2), tilt_deg=round(float(np.degrees(np.hypot(u[1], u[2]))), 2),
                worst_axis_movement_mm=round(float(max(move)), 3), peak_PETG_MPa=round(float(p.max()), 1),
                strip_bending_MPa=round(6 * m / (net * SHEET**2), 1))


def side_loads():
    d = loss.lines()
    by = {(-24): {}, 24: {}}
    for n, (x, z) in zip(P.keys, P.target):
        by[int(x)][z] = d[n]["desk"]
    return {("thumb" if s < 0 else "little"): [v[z] for z in W.PORT_Z] for s, v in by.items()}


def seat_cases():
    out = {}
    for side, F in side_loads().items():
        for off in (-1.36, 0.0, 1.36):
            out[f"{side} side, working pull, {off:+.2f}"] = seat(F, off)
    for off in (0.0, 1.36):
        out[f"all five at {TRIP:g} N, {off:+.2f}"] = seat([TRIP] * 5, off)
        out[f"only the top line at {TRIP:g} N, {off:+.2f}"] = seat([0, 0, 0, 0, TRIP], off)
    return out


# ---------------------------------------------------------------- solids
def release_end():
    """Last 16 mm of one release box, module frame moved so the hand face is y = 0 and the line is the Y axis."""
    keep = W.box(-20, 20, -16, 1, -30, 30)
    t = V(0, -R.LEN, -R.AXIS_Z)
    return {n: s.translate(t).intersect(keep) for n, s in (("base", R.base()), ("lid", R.lid(False)))}


def fixed():
    """Existing solids in the rack frame that a coil or end stop could touch."""
    out = {n: hand(s) for n, s in (("adapter", W.adapter()), ("cap_little", W.cap()), ("cap_thumb", W.turned(W.cap(), 180)),
                                   ("upright", W.upright()), ("stand_base", W.base()))}
    out |= {n: s for n, s in B.assemble() if not n.startswith("pillar")}
    out |= {f"cap_tool_{i}": hand(W.rod_x(W.TOOL_D, k * 27.0, k * 60.0, W.CAP_BOLT_Y, z)) for i, (k, z) in enumerate((a, b) for a in (-1, 1) for b in (-W.CAP_BOLT_Z, W.CAP_BOLT_Z))}
    end = release_end()
    for name, x in zip(P.keys, P.x):
        out |= {f"release_{n}_{name}": s.translate(V(x, P.y1, P.z)) for n, s in end.items()}
    return out


def stops():
    k = keeper()
    out = {"keeper_little": hand(k), "keeper_thumb": hand(W.turned(k, 180))}
    w = washer(P.y1)
    return out | {f"washer_{n}": w.translate(V(x, 0, P.z)) for n, x in zip(P.keys, P.x)}


def overlap(a, b):
    p, q = a.BoundingBox(), b.BoundingBox()
    if any(getattr(p, c + "max") < getattr(q, c + "min") or getattr(q, c + "max") < getattr(p, c + "min") for c in "xyz"):
        return 0.0
    return sum(s.Volume() for s in a.intersect(b).Solids())


def bearing(part, bodies, d):
    """Area on a flat face: push the part 0.05 into it along d."""
    return sum(overlap(part.translate(V(0, d * 0.05, 0)), b) for b in bodies) / 0.05


def solids_report(d=OD_MAX):
    old, new = fixed(), stops()
    coils = {n: sweep(n, d) for n in P.keys}
    assert all(s.isValid() for s in [*coils.values(), *new.values()])
    hits = {f"{a}/{b}": round(v, 3) for a, s in {**new, **coils}.items() for b, t in old.items() if (v := overlap(s, t)) > 1e-3}
    k = keeper()
    turned = {}
    for a in (0, 90, 180, 270):
        moving = [W.turned(k, a), W.turned(k, a + 180)]
        moving += [W.turned(disc(d, W.REAR - SHEET - 25, W.REAR - SHEET, x, z), a) for x, z in W.ports()]
        turned[a] = round(sum(overlap(m, s) for m in moving for s in (W.upright(), W.base())), 4)
    palm_tool = sum(overlap(k, disc(W.TOOL_D, -90, -W.WEB, x, z)) for x, z in W.four(*W.PALM_BOLT))
    end = release_end()
    w = washer(0.0)
    full = pi / 4 * (WASHER["od"] ** 2 - WASHER["id"] ** 2)
    return dict(coil_od_checked_mm=d, overlaps_mm3=hits, stand_overlap_by_hand_turn_mm3=turned, keeper_in_palm_driver_path_mm3=round(palm_tool, 3),
                keeper_on_adapter_mm2=round(bearing(k, [W.adapter()], 1), 1), keeper_touches_cap_mm2=round(bearing(k, [W.cap()], 1), 3),
                washer_on_release_mm2=round(bearing(w, end.values(), -1), 1), washer_full_mm2=round(full, 1))


def closest():
    q = P.paths(np.linspace(P.y1, P.y2, 6401), P.lift)
    near = list(P.distances(q).items())
    step = np.linalg.norm(np.diff(q, axis=1), axis=2).max()
    combs = []
    for title, y, *_ in P.slides:
        a = P.paths([y - P.guide_t / 2, y + P.guide_t / 2], P.lift)
        c = np.linspace(0, 1, 41)[None, :, None]
        pts = a[:, :1] * (1 - c) + a[:, 1:] * c
        pair = min((np.linalg.norm(pts[i][:, None] - pts[j][None], axis=2).min(), P.keys[i] + "/" + P.keys[j]) for i, j in P.indices)
        # Over the 5.2 mm hole the line is an arc, the hole is straight.
        r = min(P.metrics(P.paths(np.linspace(y - 5, y + 5, 201), P.lift))[:, 2])
        for d in COMB_DRILLS:
            combs.append(dict(comb=title, drill_mm=d, thinnest_web_mm=round(pair[0] - d, 2), between=pair[1],
                              play_nominal_mm=round((d - OD - P.guide_t**2 / 8 / r) / 2, 3), play_largest_coil_mm=round((d - OD_MAX - P.guide_t**2 / 8 / r) / 2, 3)))
    k, v = near[0]
    return dict(closest_pair=k, at_y=round(float(v[1]), 1), centres_mm=round(float(v[0] - step), 3), gap_nominal_mm=round(float(v[0] - step - OD), 3),
                gap_two_largest_coils_mm=round(float(v[0] - step - OD_MAX), 3), wrist_pitch_gap_mm=[round(3.6 - OD, 3), round(3.6 - OD_MAX, 3)], combs=combs)


def tool_room():
    """Straight driver room behind the wrist at the four palm screws before a line crosses it, bare tube and coil."""
    y = np.linspace(P.y2 - 200, P.y2, 4001)
    q = P.paths(y, P.lift) - TO_RACK
    out = {}
    for x, z in W.four(*W.PALM_BOLT):
        far = np.hypot(q[..., 0] - x, q[..., 2] - z)
        row = {}
        for k, d in (("tube", PTFE), ("coil", OD), ("largest_coil", OD_MAX)):
            hit = y[(far < (W.TOOL_D + d) / 2).any(axis=0)]
            row[k + "_mm"] = round(float(P.y2 - hit.max()), 1) if len(hit) else None
        out[f"x{x:+g} z{z:+g}"] = row
    return out


def travel():
    """Existing sheaths/loss.py model, only repeated here for the ten lines."""
    return {n: dict(desk_N=round(r["desk_N"], 2), lost_ptfe_mm=round(r["ptfe"], 2), lost_coil_mm=round(r["coil"], 2),
                    drum_left_ptfe_mm=round(r["left_ptfe"], 2), drum_left_coil_mm=round(r["left_coil"], 2)) for n, r in loss.table().items()}


def report():
    wire_len = pi * 2 * CREST / WIRE
    cuts = cut_list()
    return dict(status="CAD and calculation only. Nothing cut, printed, fitted or pulled",
                coil=dict(part="Lee LEC018A 24 S", od=OD, wire=WIRE, inside=round(ID, 3), od_tolerance_assumed=OD_TOL,
                          grams_all_ten=round(sum(c["coil_expected_mm"] for c in cuts.values()) * wire_len * pi / 4 * WIRE**2 * 7.9e-3)),
                end_faces_y=dict(release=P.y1, coil_from=Y_COIL[0], coil_to=round(Y_COIL[1], 3), wrist=P.y2),
                clearances=closest(), palm_driver_room=tool_room(), solids=solids_report(), keeper_holes=hole_rows(), keeper_seating=seat_cases(), travel=travel(), cut_list=cuts)


# ---------------------------------------------------------------- files
def detail_wrist():
    a = cq.Assembly(name="coil_joint_wrist_hand_frame")
    grey, steel = cq.Color(0.3, 0.45, 0.6), cq.Color(0.75, 0.77, 0.8)
    a.add(W.adapter(), name="adapter_existing", color=grey)
    for n, t in (("little", 0), ("thumb", 180)):
        a.add(W.turned(W.cap(), t), name=f"cap_{n}_existing", color=cq.Color(0.9, 0.55, 0.2))
        a.add(W.turned(keeper(), t), name=f"keeper_{n}", color=steel)
    for i, (x, z) in enumerate(W.ports()):
        end = W.REAR - SHEET
        a.add(disc(PTFE, end - 9, W.STOP_Y, x, z).cut(disc(1.0, end - 10, 0, x, z)), name=f"ptfe_{i}", color=cq.Color(1, 1, 1))
        a.add(helix(12, x, end - 13 * WIRE, z), name=f"coil_end_{i}", color=steel)
    return a


def detail_release():
    a = cq.Assembly(name="coil_joint_release_line_on_y")
    for n, s in release_end().items():
        a.add(s, name=f"{n}_existing", color=cq.Color(0.3, 0.45, 0.6))
    a.add(shim(0.2, 0.0), name="c_shim_0.2", color=cq.Color(0.9, 0.55, 0.2))
    a.add(washer(0.2), name="washer_M2", color=cq.Color(0.75, 0.77, 0.8))
    a.add(disc(PTFE, -R.SHEATH_DEPTH, 11).cut(disc(1.0, -10, 12)), name="ptfe", color=cq.Color(1, 1, 1))
    a.add(helix(12, 0, 0.2 + WASHER["t"], 0), name="coil_end", color=cq.Color(0.75, 0.77, 0.8))
    return a


def assembly():
    a = cq.Assembly(name="coil_option_rack_frame")
    for n, s in stops().items():
        a.add(s, name=n)
    for n in P.keys:
        a.add(sweep(n, OD, ID), name=f"coil_{n}")
    return a


def export():
    for d in ("step", "dxf"):
        (HERE / d).mkdir(exist_ok=True)
    flats = {"keeper": keeper(), **{f"c_shim_{t}": shim(t) for t in SHIMS}}
    for n, s in flats.items():
        f = flat(s)
        cq.exporters.export(cq.Workplane(obj=f), str(HERE / f"step/{n}.step"))
        if n != "c_shim_0.2":  # both thicknesses share one outline
            face = cq.Workplane(obj=f).faces("<Z").wires()
            cq.exporters.exportDXF(cq.Workplane("XY").newObject([w for w in face.vals()]), str(HERE / f"dxf/{'c_shim' if 'shim' in n else n}.dxf"))
    detail_wrist().export(str(HERE / "step/joint_wrist.step"))
    detail_release().export(str(HERE / "step/joint_release.step"))
    assembly().export(str(HERE / "step/coil_option.step"))


def main():
    with ProcessPoolExecutor(max_workers=2) as pool:
        files, result = pool.submit(export), pool.submit(report)
        files.result()
        out = result.result()
    (HERE / "report.json").write_text(json.dumps(out, indent=1) + "\n")
    with (HERE / "cut_list.csv").open("w", newline="") as f:
        rows = [dict(channel=n, **r) for n, r in out["cut_list"].items()]
        w = csv.DictWriter(f, rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    print(json.dumps({k: v for k, v in out.items() if k != "cut_list"}, indent=1))
    for r in rows:
        print(*r.values())


if __name__ == "__main__":
    main()
