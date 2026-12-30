"""Side-hinge interface: load, validate, and turn pull tables into MuJoCo tendons.

Format (mm, degrees, personal-hand world frame, all five digits required):
  {"index": {"axis": [x,y,z], "pivot": [x,y,z], "limits": [lo, hi],
             "pull_mm": [[q_deg, side_pull, flex_pull], ...]}, ...}
Pulls are relative to rest (q = 0); positive means the line is reeled in.
Positive q is outwards, so side_pull must rise with q. flex_pull is the flexor
reel-in that keeps the finger joints still while the side hinge turns.
"""

import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
REAL = HERE.parent / "interfaces.json"
PROVISIONAL = HERE / "provisional_interfaces.json"
NAMES = ("index", "middle", "ring", "little", "thumb")
FIT_TOL = 0.05  # mm, worst table row


def resolve(path=None):
    """Explicit path, else ../interfaces.json, else the provisional file."""
    if path:
        return Path(path)
    return REAL if REAL.exists() else PROVISIONAL


def load(path=None):
    path = resolve(path)
    raw = path.read_bytes()
    data = json.loads(raw)
    if set(data) != set(NAMES):
        raise ValueError(f"{path.name}: need exactly {NAMES}, got {sorted(data)}")
    out = {n: _digit(n, data[n]) for n in NAMES}
    source = dict(
        file=path.name,
        sha256=hashlib.sha256(raw).hexdigest()[:16],
        provisional=path.resolve() == PROVISIONAL,
    )
    return out, source


def _digit(n, d):
    def need(ok, text):
        if not ok:
            raise ValueError(f"{n}: {text}")

    axis, pivot, limits, t = (
        np.asarray(d[k], float) for k in ("axis", "pivot", "limits", "pull_mm")
    )
    need(axis.shape == pivot.shape == (3,), "axis and pivot need three numbers")
    need(limits.shape == (2,), "limits need [lo, hi]")
    need(t.ndim == 2 and t.shape[1] == 3 and len(t) >= 3, "pull_mm needs 3+ rows of 3")
    need(all(np.isfinite(a).all() for a in (axis, pivot, limits, t)), "non-finite number")
    size = np.linalg.norm(axis)
    need(abs(size - 1) < 0.01, f"axis length is {size:.4f}, not 1")
    lo, hi = limits
    need(lo <= 0 <= hi and hi - lo > 0.1, f"limits {lo}, {hi} must include 0")
    need((np.diff(t[:, 0]) > 0).all(), "table angles must increase")
    need(t[0, 0] <= lo + 1e-6 and t[-1, 0] >= hi - 1e-6, "table must cover the limits")
    zero = np.array([np.interp(0, t[:, 0], t[:, k]) for k in (1, 2)])
    need(np.abs(zero).max() < 0.02, f"pulls at 0 deg are {zero.round(3)}, not 0")
    need((np.diff(t[:, 1]) > 0).all(), "side pull must rise with outward angle")
    return dict(axis=axis / size, pivot=pivot, limits=limits, table=t)


# ------------------------------------------------- table -> guide-point pairs
# A span between a palm point and a point on the side carrier changes length as
# sqrt(a^2 + b^2 - 2ab cos(q + c)). One to three such spans in series reproduce a
# table, so MuJoCo derives force and moment arm from one length: they cannot
# disagree. The points are equivalents, not places on the CAD.
def _length(p, q):
    a, b = np.exp(p[:2])
    return np.sqrt(np.maximum(a * a + b * b - 2 * a * b * np.cos(q + p[2]), 1e-12))


def pulls(spans, q_deg):
    """Reel-in relative to q = 0, mm."""
    q = np.deg2rad(np.asarray(q_deg, float))
    return sum((_length(p, 0.0) - _length(p, q) for p in spans), 0 * q)


def arms(spans, q_deg, h=1e-3):
    """Moment arm d(pull)/d(angle), mm. Positive drives the digit outwards."""
    q = np.asarray(q_deg, float)
    return (pulls(spans, q + h) - pulls(spans, q - h)) / np.deg2rad(2 * h)


def fit(q_deg, pull):
    """Fewest spans that meet a tenth of FIT_TOL, else the best of three."""
    q_deg, pull = np.asarray(q_deg, float), np.asarray(pull, float)
    if np.abs(pull).max() < 1e-3:
        return [], float(np.abs(pull).max())
    rng = np.random.default_rng(3)
    lo, hi = [np.log(0.5), np.log(0.5), -np.pi], [np.log(80), np.log(80), np.pi]
    best = (np.inf, None)
    for count in (1, 2, 3):
        for _ in range(12):
            x0 = rng.uniform(np.tile(lo, count), np.tile(hi, count))
            r = least_squares(
                lambda x: pulls(x.reshape(-1, 3), q_deg) - pull,
                x0, bounds=(np.tile(lo, count), np.tile(hi, count)), max_nfev=300,
            )
            spans = r.x.reshape(-1, 3)
            # A span that shrinks to nothing has no direction.
            wide = np.deg2rad(np.linspace(q_deg[0] - 3, q_deg[-1] + 3, 60))
            if min(_length(p, wide).min() for p in spans) < 0.3:
                continue
            best = min(best, (float(np.abs(r.fun).max()), spans.tolist()), key=lambda v: v[0])
            if best[0] < FIT_TOL / 10:
                return best[1], best[0]
    return best[1], best[0]


def points(spans, axis):
    """[(palm point, carrier point)] relative to the pivot at q = 0, mm."""
    # Any direction square to the axis works. Towards the wrist looks like a line.
    back = np.array([0, -1.0, 0]) if abs(axis[1]) < 0.9 else np.array([0, 0, -1.0])
    u = back - (back @ axis) * np.asarray(axis)
    u /= np.linalg.norm(u)
    out = []
    for la, lb, c in spans:
        turn = Rotation.from_rotvec(np.asarray(axis) * c).as_matrix()
        out.append((np.exp(la) * u, turn @ (np.exp(lb) * u)))
    return out


# --------------------------------------------------------------- provisional
def provisional():
    """Placeholder hinge on the present tab bolt line, straight-line routing.

    Not a design. Limits are round numbers around the measured spread pose
    (index 12.5, middle 3.9, ring 2.3, little 11.8 deg outwards of rest).
    """
    import sys

    sys.path[:0] = [str(HERE.parents[1]), str(HERE.parents[1] / "digits")]
    from digits.digit import base_interface
    from mechanism import dimensions
    from palm import LANES, PLATE

    limits = dict(index=(-2, 15), middle=(-2, 8), ring=(-2, 8), little=(-2, 15), thumb=(-5, 30))
    out = {}
    for n, d in dimensions().items():
        r, t = d.frame[:3, :3], d.frame[:3, 3]
        # Index and middle open towards the thumb, ring and little away from
        # it. The thumb swings palmar, to pass outside the curled fingers.
        s = -1 if n in ("ring", "little") else 1
        i = base_interface(d.lengths, d.widths)
        world = lambda p: r @ np.asarray(p, float) + t  # noqa: E731
        axis, pivot = s * r[:, 2], world([0, -12, 0])
        side = -s * i["tab_box_x"][1]
        x, z = LANES[n]
        lines = [  # palm guide, carrier guide
            (world([side, -30, 0]), world([side, -10, 0])),
            (np.array([x, PLATE, z]), world(i["flexor_exit"])),
        ]
        lo, hi = limits[n]
        rows = []
        for q in np.unique(np.r_[np.linspace(lo, hi, 9).round(1), 0]):
            turn = Rotation.from_rotvec(axis * np.deg2rad(q)).as_matrix()
            pull = [
                np.linalg.norm(b - a) - np.linalg.norm(pivot + turn @ (b - pivot) - a)
                for a, b in lines
            ]
            rows.append([float(q), *np.round(pull, 4).tolist()])
        out[n] = dict(
            axis=axis.round(6).tolist(), pivot=pivot.round(4).tolist(),
            limits=[lo, hi], pull_mm=rows,
        )
    return out


def write(data, path):
    rows = []
    for n, d in data.items():
        table = ",\n   ".join(json.dumps(v) for v in d["pull_mm"])
        rows.append(
            f' "{n}": {{"axis": {json.dumps(d["axis"])}, "pivot": {json.dumps(d["pivot"])},\n'
            f'  "limits": {json.dumps(d["limits"])}, "pull_mm": [\n   {table}]}}'
        )
    Path(path).write_text("{\n" + ",\n".join(rows) + "\n}\n")


if __name__ == "__main__":
    write(provisional(), PROVISIONAL)
    for n, d in load(PROVISIONAL)[0].items():
        t = d["table"]
        for k, name in ((1, "side"), (2, "flex")):
            s, e = fit(t[:, 0], t[:, k])
            print(n, name, f"{t[-1, k]:+.2f} mm at {t[-1, 0]:g} deg,", len(s), "spans,",
                  f"fit {e:.4f} mm, arm at 0 {arms(s, 0):.2f} mm")
