"""Open metacarpal truss and the ten guide approaches in wrist coordinates."""

from itertools import combinations, pairwise

import numpy as np

from palm import PLATE, beam, rod
from rig import NAMES

from .frames import PORTS
from .parts import Part


def heel_lines(data):
    result = {}
    for key, (x, z) in PORTS.items():
        n, kind = key.split("_")
        if n not in data:
            continue
        end = data[n]["entry"][kind]
        result[key] = np.array([[x, 0, z], [x, PLATE, z], end], dtype=float)
    return result


def closest(a, b, c, d):
    """Minimum distance between finite 3-D line segments including parallel ones."""
    u, v = b - a, d - c

    def to_line(p, start, vec):
        return np.linalg.norm(
            p - start - vec * np.clip((p - start) @ vec / max(vec @ vec, 1e-15), 0, 1)
        )

    k = np.cross(u, v)
    if k @ k > 1e-12:
        s = np.cross(c - a, v) @ k / (k @ k)
        t = np.cross(c - a, u) @ k / (k @ k)
        if 0 <= s <= 1 and 0 <= t <= 1:
            return float(np.linalg.norm((a + s * u) - (c + t * v)))
    return min(to_line(a, c, v), to_line(b, c, v), to_line(c, a, u), to_line(d, a, u))


def route_report(traces):
    bends = {}
    for k, q in traces.items():
        v = np.diff(q, axis=0)
        v /= np.linalg.norm(v, axis=1)[:, None]
        bends[k] = {
            "path_mm": q,
            "turn_deg": np.degrees(
                np.arccos(np.clip(np.sum(v[1:] * v[:-1], axis=1), -1, 1))
            ),
        }
    gap = {}
    for a, b in combinations(traces, 2):
        aa, bb = traces[a], traces[b]
        gap[f"{a}/{b}"] = round(
            float(
                min(
                    closest(r, s, t, u)
                    for r, s in pairwise(aa)
                    for t, u in pairwise(bb)
                )
            ),
            4,
        )
    return {
        "guides": bends,
        "closest_centerlines_mm": dict(sorted(gap.items(), key=lambda i: i[1])[:10]),
    }


def truss(data):
    # Dorsal diagonal braces keep the palm center and all five knuckle
    # hinges exposed. Finish on the solid mounting land of each module.
    roots = {n: np.asarray(d["root"]) for n, d in data.items()}
    rails = {
        "index": [(-17.6, 8.8, 7.6), (-20.5, 46.0, 8.3)],
        "middle": [(-11.5, 8.8, 7.6), (-6.0, 47.0, 8.3)],
        "ring": [(11.5, 8.8, 7.6), (14.0, 45.0, 8.2)],
        "little": [(20.5, 8.8, 7.6), (30.0, 38.0, 5.7)],
        "thumb": [(-24.6, 2.9, -2.3)],
    }
    # Keep the palmar edge of each rail at the old height to preserve
    # the ten exposed tendon runs. Put extra depth on the dorsal side.
    # The little finger has less room under the curved glove.
    extra = dict(index=3.5, middle=3.5, ring=3.5, little=2.5)
    ties = {}
    for n, end in roots.items():
        path = [*rails[n], end]
        for i, (a, b) in enumerate(pairwise(path)):
            a, b = np.asarray(a), np.asarray(b)
            # Give adjoining segments positive overlap at each bend.
            if i:
                a = a - 0.8 * (b - a) / np.linalg.norm(b - a)
            if abs(b[1] - a[1]) < 0.01:
                raise ValueError((n, a, b))
            if n == "thumb":
                yield beam(a, b, 7.4, 5.2)
                continue
            rise = np.array([0, 0, extra[n] / 2])
            yield beam(a + rise, b + rise, 8.5, 6.4 + extra[n])
        if n != "thumb":
            ties[n] = 0.30 * np.asarray(path[1]) + 0.70 * end + rise
    for left, right in pairwise(NAMES[:4]):
        if left in roots and right in roots:
            a = np.array(rails[left][0])
            b = np.array(rails[left][1])
            c = np.array(rails[right][0])
            d = np.array(rails[right][1])
            yield beam(0.59 * a + 0.41 * b, 0.1 * c + 0.9 * d, 6.0, 4.7)
            # A second row shares bending load between finger roots while
            # leaving the knuckle pins and return clamps accessible.
            yield rod(ties[left], ties[right], 5.6)


def palm(data, modules):
    from palm import heel_stock

    heel, tools = heel_stock()
    bones = list(truss(data))
    tracks = heel_lines(data)
    # The heel terminates the arm sheaths. Keep the open runs clear of
    # ribs up to the guide mouths. Never drill across a pivot or hinge.
    for path in tracks.values():
        _, a, b = path
        vec = (b - a) / np.linalg.norm(b - a)
        tools.append(rod(a - vec * 0.2, b + vec * 0.3, 2.6))
    body = heel.fuse(*bones).clean()
    fixed = [p for p in modules if p.kind == "frame"]
    for p in fixed:
        fit = body.intersect(p.shape).Volume()
        print(p.name, "bond volume mm3", round(fit, 2), flush=True)
        if fit < 1:
            raise ValueError(f"{p.name} has no attachment land")
    # Cut the guide windows in the arms before attaching precision joint faces.
    body = body.cut(*tools).clean()
    from .wear import lips
    fairleads = []
    for key in lips.HEEL_KEYS:
        c, axis, toward, bore, r, angle, depth = lips.heel_lip(data, key)
        fairleads += lips.bent(c, axis, toward, r, angle, depth, bore, lead=lips.LEAD.get(key, 0.3), first=8.0 if key == "thumb_flex" else 5.0)
    body = body.cut(*fairleads).clean()
    result = body.fuse(*(p.shape for p in fixed)).clean()
    if len(result.Solids()) != 1 or not result.isValid():
        raise ValueError(("Detached or invalid palm", len(result.Solids())))
    return Part("palm_10", result.Solids()[0], "frame")
