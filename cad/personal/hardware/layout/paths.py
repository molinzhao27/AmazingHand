"""Ten real sheath centrelines, from the releases to the bench wrist (mm)."""

import itertools
import json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
HW = HERE.parent
WORK = HW.parent / "out/hardware/layout"
WORK.mkdir(exist_ok=True, parents=True)


def read(rel):
    return json.loads((HW / rel).read_text())


rack = read("desk/rack.json")
hand = read("assembly/hand_10.json")
release = read("release/release.json")
tensioner = read("splay/module.json")
wrist = read("bench/manifest.json")["interface"]
keys = list(rack["ports"])
splay = keys[5:9]
posts = list(itertools.product((-177, 0, 177), (64, 190, 323)))
axis = wrist["hand_axis_above_desk_mm"]
x = np.array([rack["ports"][n]["xyz"][0] for n in keys])
z = rack["ports"]["index_flex"]["xyz"][2]
y_release = 320.0 - release["envelope"]["length"]  # keep hand-side exits fixed
y_spring = 170.0
y_wrist = 675.0
y1 = y_release + release["envelope"]["length"]
y2 = y_wrist - 20.0
y_start, y_end = y1 + 18.0, y2 - 25.0
target = np.array([hand["wrist_ports_xz_mm"][n] for n in keys])
indices = list(itertools.combinations(range(10), 2))


def paths(y, lift):
    """Tangent to the line and sheath seats, with straight sleeves at both ends."""
    y = np.array(y, dtype=float)
    t = np.clip((y - y_start) / (y_end - y_start), 0.0, 1.0)
    t = t[None, :]
    s = (3 - 2 * t) * t * t
    u = 16 * (t * (1 - t)) ** 2
    px = x[:, None] + (target[:, 0] - x)[:, None] * s
    pz = z + (axis + target[:, 1] - z)[:, None] * s + lift[:, None] * u
    return np.stack([px, np.broadcast_to(y, px.shape), pz], axis=-1)


def distances(q):
    trees = [cKDTree(p) for p in q]
    gaps = {}
    for i, j in indices:
        ds, ids = trees[j].query(q[i])
        k = ds.argmin()
        gaps[keys[i] + "/" + keys[j]] = (ds[k], q[i, k, 1], q[j, ids[k], 1])
    return dict(sorted(gaps.items(), key=lambda p: p[1][0]))


def metrics(q):
    d = np.diff(q, axis=1)
    l = np.linalg.norm(d, axis=-1)
    u = d / l[:, :, None]
    phi = np.arccos(np.clip(np.einsum("ijk,ijk->ij", u[:, :-1], u[:, 1:]), -1.0, 1.0))
    inv_r = phi / ((l[:, 1:] + l[:, :-1]) * 0.5)
    return np.stack(
        (
            np.sum(l, axis=1),
            np.degrees(np.sum(phi, axis=1)),
            1.0 / np.max(inv_r, axis=1),
        ),
        axis=1,
    )


# Offsets near the middle of the run. Sorting the tubes only by port height
# would make ring bend cross middle spread, and thumb spread cross little.
lift = np.array([0.0, 4.2, 1.7, -6.4, 14.4, 2.2, 15.7, -11.8, -15.3, -4.7])

# Sections and holes all use the rack origin. Each guide is fitted to a
# different part of the fan. Negative Y is the side facing the motor rack.
slides = (("rear", 450.0, 119.0, 57.0, 107.0), ("front", 544.0, 64.0, 91.0, 141.0))
plate_top = z - release["line"]["z"]
shelf = (-186.0, 186.0, 52.0, 334.0, plate_top - 4.0, plate_top)
board = (-200.0, 200.0, -55.0, 765.0, -12.0, 0.0)
springs_shim = z - tensioner["envelope_mm"]["axis_above_base"] - plate_top
od = 2.0
guide_d = 3.4
guide_t = 5.2


def holes():
    from ..desk import rack as r

    assert r.ports() == rack["ports"]
    for i in (-1, 1):
        for j in (-1, 1):
            for k in (-27.0, 27.0):
                yield "board", "rack", i * r.MODULE_X + j * (r.half(5) + 6.5), k, 4.5
    for a, b in posts:
        for part in ("board", "shelf"):
            yield part, "pillar", a, b, 4.5
    for a, name in zip(x, keys, strict=True):
        for dx, dy in release["mount"]["holes_xy"]:
            yield "shelf", "release_" + name, a + dx, y_release + dy, 3.4
        if name in splay:
            for delta in tensioner["mount_holes_from_front_wall_mm"]:
                yield "shelf", "spring_" + name, a, y_spring - delta, 3.4
    for title, y, w, _, _ in slides:
        for side in (-1, 1):
            yield "board", "guide_" + title, side * (w - 7.0), y + 14.0, 4.5
    for a, b in itertools.product((-52.0, 52.0), (-64.0, 64.0)):
        yield "board", "stand", a, y_wrist + b, 4.5


def report():
    # Independent sample-point cover. Every point along a centreline is no
    # farther than half an arc step from some tested point on that same line.
    Y = np.linspace(y1, y2, 6401)
    q = paths(Y, lift)
    step = np.linalg.norm(np.diff(q, axis=1), axis=2).max()
    sep = distances(q)
    lower = min(sep.values())[0] - step - od - 0.001
    assert lower > 1.3
    props = metrics(q)
    assert min(props[:, 2]) > 60.0
    assert np.allclose(q[:, 0, 0], x) and np.allclose(q[:, 0, 2], z)
    assert np.allclose(q[:, -1, 0], target[:, 0]) and np.allclose(
        q[:, -1, 2], target[:, 1] + axis
    )
    assert sorted(target.tolist()) == sorted(wrist["ports"]["xz"])
    # Include the hidden length to both stop faces. Nothing can be added
    # under compression for slack. Leave rough ends long, then trim in place.
    seats = (
        release["sheath_seat"]["depth"] + y_wrist + wrist["ports"]["sheath_stop_y"] - y2
    )
    out = {}
    for i, n in enumerate(keys):
        l, t, r = props[i]
        out[n] = dict(
            port_mm=[x[i], z],
            hand_port_mm=target[i].tolist(),
            embedded_mm=seats,
            sheath_mm=round(l + seats, 2),
            turn_deg=round(t, 2),
            min_radius_mm=round(r, 2),
            vertical_offset_mm=lift[i],
        )
    return dict(
        rack_to_hand_y_mm=y_wrist,
        start_arc_y_mm=y_start,
        end_arc_y_mm=y_end,
        worst_pair=next(iter(sep)),
        min_gap_bound_mm=round(float(lower), 3),
        tube_OD_mm=od,
        biggest_sample_mm=round(float(step), 4),
        lines=out,
    )


if __name__ == "__main__":
    print(json.dumps(report(), indent=2))
