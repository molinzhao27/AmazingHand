"""Where the gauge card stands and what a camera sees, from the real trial parts. Hand frame, mm.

The card is a plane x = CARD_X on the little-finger side of the index. You look at it from the thumb side,
so page right is +Z (back of the hand, onto the desk) and page up is +Y (finger straight up).
"""

import hashlib
import json
from functools import cached_property
from pathlib import Path

import cadquery as cq
import numpy as np
from shapely import polygons, union_all

from hardware.cords import length
from hardware.parts import load_interfaces
from hardware.wear import paths
from hardware.frames import ASM, JOINT_LIMITS, LINKS, Kinematics
from hardware.trials import trials as T
from rig import apply

HERE = Path(__file__).resolve().parent
HW = HERE.parent
POSES = {"straight": "Straight", "rest": "Rest", "fist": "Full curl"}  # key in postures.json: name on the sheet
CARD_X = -13.0  # printed face of the card; clears the foot's flared root by 0.8
BOARD = 2.0  # thickest backing board that still leaves 14 mm of clamp land
CAMERA = 1000.0  # card to lens
GAP = 2.0  # outline to finger, all round
PIN_END = 6.0  # half of the 12 mm joint pins
DOT = (-5.4, 16.0)  # ink dot on the flat thumb-side face of the last link: x, and distance past the DIP pin
SOURCES = {"travel": HW / "wear/travel.json", "postures": ASM / "postures.json", "hand": ASM / "hand_10.step", "trial_foot": T.DEST / "trials.step",
           "interfaces": HW / "interfaces.json", "links": HW / "dynamics/links.json",
           "loads": HW / "transmission/budget.json"}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()[:16]


def angles_from(points):
    """Joint angles from points MCP, PIP, DIP, dot given as (z, y) on the card. MCP is against the palm."""
    d = np.diff(np.asarray(points, float), axis=0)
    lean = np.degrees(np.arctan2(-d[:, 0], d[:, 1]))  # from straight up towards the palm side
    return (np.r_[lean[0], np.diff(lean)] + 90) % 360 - 90


class Scene:
    def __init__(self):
        self.kin = Kinematics(load_interfaces())
        self.spec = self.kin.specs["index"]
        self.seat = float(self.spec.seat_deg)
        raw = json.loads(SOURCES["postures"].read_text())
        self.poses = {k: np.array(raw[k]["angles_deg"]["index"], float) for k in POSES}
        line = json.loads(SOURCES["travel"].read_text())["lines"]["index_flex"]
        pulls = {k: line["poses"][k]["pull_mm"] for k in POSES}
        self.travel = {k: pulls[k] - pulls["straight"] for k in POSES}
        self.eye = np.r_[CARD_X - CAMERA, self.pin_ends(self.poses["rest"])[0, 1:]]

    def full(self, q):
        return {**self.kin.rest, "index": np.asarray(q, float)}

    def pull(self, q):
        return -length(paths.solve(self.kin, "index_flex", self.full(q))[1])

    def marks(self, q):
        """Thumb-side pin ends and the ink dot, 3D."""
        w = self.kin.world(self.full(q))[LINKS["index"]]
        return np.vstack([[apply(m, [-PIN_END, 0, 0]) for m in w], [apply(w[-1], [DOT[0], DOT[1], 0])]])

    def pin_ends(self, q):
        return self.marks(q)[:3]

    @cached_property
    def solids(self):
        asm = cq.Assembly.importStep(str(SOURCES["hand"]))
        return {c.name: c.obj.moved(c.loc) for c in asm.children if c.name.startswith("index_")}

    @cached_property
    def foot(self):
        return max(cq.importers.importStep(str(SOURCES["trial_foot"])).solids().vals(), key=lambda s: s.Center().y)

    @cached_property
    def meshes(self):
        out = {}
        for n in ("base", "proximal", "middle", "distal"):
            v, f = self.solids["index_" + n].tessellate(0.05, 0.2)
            out[n] = np.array([p.toTuple() for p in v]), np.array(f)
        v, f = self.foot.tessellate(0.05, 0.2)
        out["foot"] = np.array([p.toTuple() for p in v]), np.array(f)
        return out

    def see(self, pts, eye=None):
        """Where points appear on the card, as (z, y). eye=None is a view from infinity."""
        pts = np.asarray(pts, float)
        if eye is None:
            return pts[..., [2, 1]]
        s = (CARD_X - eye[0]) / (pts[..., 0] - eye[0])
        return (eye + (pts - eye) * s[..., None])[..., [2, 1]]

    def moved(self, part, q):
        v, f = self.meshes[part]
        if part in ("proximal", "middle", "distal"):
            i = LINKS["index"][("proximal", "middle", "distal").index(part)]
            v = apply(self.kin.transforms(self.full(q))[i], v)
        elif part == "base":
            v = apply(self.kin.side("index", q[0]), v)
        return v, f

    def shadow(self, part, q=None, eye=None):
        v, f = self.moved(part, q)
        tri = self.see(v, eye)[f]
        u, w = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
        keep = np.abs(u[:, 0] * w[:, 1] - u[:, 1] * w[:, 0]) > 1e-7
        return union_all(polygons(tri[keep]), grid_size=1e-4)

    def finger(self, q, eye=None):
        return union_all([self.shadow(p, q, eye) for p in ("proximal", "middle", "distal")], grid_size=1e-4)

    def outline(self, q):
        """What is printed: the finger as seen from CAMERA on the MCP axis, with GAP all round."""
        return self.finger(q, self.eye).buffer(GAP).simplify(0.02)

    @cached_property
    def hard_stop(self):
        return self.pull(np.r_[0, JOINT_LIMITS["index"]]) - self.pull(self.poses["straight"])

    def slope(self, q):
        """mm of line per degree at MCP, PIP, DIP."""
        out = []
        for j in (1, 2, 3):
            d = np.eye(4)[j] * 0.5
            hi, lo = np.minimum(q + d, np.r_[12.5, JOINT_LIMITS["index"]]), np.maximum(q - d, [0, 9.5, 0, 0])
            out.append((self.pull(hi) - self.pull(lo)) / (hi - lo)[j])
        return np.array(out)

    def weight(self, q, down):
        """Moment of the bare links about the MCP pin, + closes, and the same as newtons of line."""
        links = json.loads(SOURCES["links"].read_text())["index"]["parts"]
        m = self.kin.transforms(self.full(q))
        w0, mcp = self.kin.neutral[LINKS["index"]], self.kin.world(self.full(q))[LINKS["index"][0]]
        start = np.r_[0, np.cumsum(self.spec.lengths)[:2]]
        total = 0.0
        for p in links.values():
            if p["group"]:
                j = p["group"] - 1
                c = apply(m[LINKS["index"][j]] @ w0[j], np.array(p["centre_mm"]) - [0, start[j], 0])
                f = p["volume_mm3"] * 1e-9 * p["density_kg_m3"] * 9.81 * np.asarray(down, float)
                total += np.dot(np.cross(c - mcp[:3, 3], f), -mcp[:3, 0])
        return float(total), float(total / (self.slope(q)[0] * 180 / np.pi))

    def pins_check(self):
        """Pin centres of the STEP against the kinematics, at rest."""
        at = np.array([np.mean([self.solids[f"index_pin{i}"].BoundingBox().__getattribute__(a + b) for b in ("min", "max")])
                       for i in range(3) for a in "xyz"]).reshape(3, 3)
        return float(np.abs(at - self.kin.points(self.kin.rest)["index"][:3]).max())


