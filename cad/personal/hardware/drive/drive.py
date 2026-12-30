"""Parametric remote tendon drive: one SCS0009 per pull line, in removable banks. CadQuery, mm.

Channel frame: servo output axis is x = y = 0, +Z out of the horn, z = 0 on the top face of the servo ears
(the deck underside), +Y towards the hand. The line leaves the spool at x = +R_PITCH and runs along +Y.
Spool frame = frame of the stock custom_servo_horn.stl: axis at the origin, z = 0 under the arm, arm along -X.
phi is the winding angle: 0 released, 240 full pull. Seen from above the spool turns clockwise to pull.
"""

from math import cos, hypot, pi, radians, sin
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
MESHES = REPO / "Demo/AHSimulation/AHSimulation/AH_Right_5F_3S_Wrist/mjcf/assets"

# ---- SCS0009: Feetech specification A/0 (2020-11-23), agrees with scs0009.stl
CASE_W, CASE_FRONT, CASE_BACK = 12.1, 5.95, 17.35  # body width; body ends in front of / behind the output axis
EAR_FRONT, EAR_BACK, EAR_T = 8.55, 19.95, 1.6      # ear hole centres from the axis, ear thickness
CASE_TOP = 6.85                                    # 25.25 - 18.4
CASE_BOTTOM = -18.4
SPLINE_L = 3.2
ELEC_DEG, COUNTS = 300.0, 1024
STALL_NM, RATED_NM = 2.3 * 0.0980665, 0.75 * 0.0980665  # at 6 V

# ---- stock horn after the AmazingHand rework (custom_servo_horn.stl)
HUB_R, HUB_BOTTOM, HUB_TOP = 2.9, -2.5, 2.0
ARM_R, ARM_T, ARM_HOLE = 2.148, 1.5, 5.0           # tip radius, thickness, tapped M2 hole radius
HORN_GAP = 0.2                                     # spline 3.2 long, bore 3.0 deep: hub stands this far off the case

# ---- line and sheath
LINE_D, SHEATH_OD, SHEATH_ID = 0.5, 2.0, 1.0
R_PITCH = 6.0                                      # to the centre of the line
USE_DEG, PRE_DEG, OVER_DEG = 240.0, 28.0, 30.0     # working turn, wrap left at phi = 0, electrical spare at each end

# ---- fits (radial for the horn, total for widths). Tune with the coupon
HORN_CLEAR = 0.15
KEEPER_GAP = 0.35                                  # flange to well wall: must stay below LINE_D
SERVO_CLEAR = 0.15
SHEATH_SLOT = 2.1

# ---- spool
FLOOR_R = R_PITCH - LINE_D / 2
FLANGE_R = 9.0
FLOOR_Z, FLOOR_H = 4.25, 0.9
TOP_Z, SPOOL_H = FLOOR_Z + FLOOR_H, 7.55
CBORE = 1.2                                        # screw head and knot recess
KNOT_R, KNOT_HOLE, KNOT_POCKET = 6.5, 1.2, 3.4
BORE_R = 2.5                                       # way in for the M2x4 centre screw
ARM_DEG, ANCHOR_DEG = 180.0, 223.0                 # in the spool frame

# ---- cassette
PITCH = 22.0
SIDE, BACK, FRONT = 14.0, -26.0, 37.0
ARM_Z = CASE_TOP + HORN_GAP - HUB_BOTTOM           # spool frame z = 0 in the channel frame
LINE_Z = ARM_Z + FLOOR_Z + FLOOR_H / 2
WELL_Z, DECK_TOP, COVER_T = 7.2, 18.0, 2.4          # the nut under the horn arm sweeps down to 7.9
WELL_R = FLANGE_R + KEEPER_GAP
COVER_HOLE_R = 7.8                                 # still laps the flange by 1.2, so the spool cannot lift out
FLANGE_W, FLANGE_T = 9.0, 6.0
PILOT_D, M2_CLEAR, M3_CLEAR = 1.5, 2.2, 3.4
M3_AF, M3_NUT_T = 5.7, 2.7                         # pocket for a 5.5 x 2.4 nut
COVER_NUT_Z = 7.4                                  # roof of the nut pockets, M3x16

# ---- sheath stop
SHOULDER, STOP_L, TAKEUP, NOSE_L = 13.5, 12.0, 8.0, 21.0
JACK_Z = LINE_Z - 7.5
STOP_TOP, STOP_BOTTOM, CHANNEL_Z = DECK_TOP - 0.3, 3.0, 2.7
LEDGE = 3.0
CHANNEL_END = SHOULDER + STOP_L + TAKEUP + 0.4

# ---- rack
DESK_Z, BASE_T, CLAMP_LIP = -40.0, 4.0, 26.0
BANKS = {
    "A": ["index_curl", "middle_curl", "ring_curl", "little_curl", "thumb_curl"],
    "B": ["index_splay", "middle_splay", "ring_splay", "little_splay", "thumb_opposition"],
}


FONT = {  # 5 rows, top first
    "A": "010 101 111 101 101", "B": "110 101 110 101 110", "C": "111 100 100 100 111", "D": "110 101 101 101 110",
    "E": "111 100 110 100 111", "G": "111 100 101 101 111", "H": "101 101 111 101 101", "I": "111 010 010 010 111",
    "L": "100 100 100 100 111", "M": "10001 11011 10101 10001 10001", "N": "1001 1101 1011 1001 1001", "O": "111 101 101 101 111",
    "P": "111 101 111 100 100", "R": "110 101 110 101 101", "S": "111 100 111 001 111", "T": "111 010 010 010 010",
    "U": "101 101 101 101 111", "X": "101 101 010 101 101", "Y": "101 101 010 010 010",
}


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane(cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0)))


def cyl(x, y, z0, z1, r):
    return cq.Workplane(cq.Solid.makeCylinder(r, z1 - z0, cq.Vector(x, y, z0)))


def ycyl(x, z, y0, y1, r):
    return cq.Workplane(cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0)))


def xcyl(y, z, x0, x1, r):
    return cq.Workplane(cq.Solid.makeCylinder(r, x1 - x0, cq.Vector(x0, y, z), cq.Vector(1, 0, 0)))


def hexagon(x, y, z0, z1, af):
    """Hexagonal prism with two flats facing +-X."""
    p = [(x + af / 3**0.5 * cos(radians(30 + 60 * k)), y + af / 3**0.5 * sin(radians(30 + 60 * k))) for k in range(6)]
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(p).close().extrude(z1 - z0)


def union(parts):
    out = parts[0]
    for p in parts[1:]:
        out = out.union(p)
    return out


def horn_pocket(c, z0, z_arm, z_hub):
    """The horn grown by c: hub, tip circle and the two tangents between them."""
    a, b, d = HUB_R + c, ARM_R + c, ARM_HOLE
    nx = (a - b) / d
    ny = (1 - nx * nx) ** 0.5
    pts = [(-a * nx, a * ny), (-d - b * nx, b * ny), (-d - b * nx, -b * ny), (-a * nx, -a * ny)]
    web = cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z_arm - z0)
    return union([cyl(0, 0, z0, z_hub, a), cyl(-d, 0, z0, z_arm, b), web])


def horn():
    """Clean solid of the reworked horn, for STEP only. The checks use the stock mesh."""
    h = horn_pocket(0, 0, ARM_T, ARM_T).union(cyl(0, 0, HUB_BOTTOM, HUB_TOP, HUB_R))
    return h.cut(cyl(0, 0, HUB_BOTTOM, 0.5, 2.0)).cut(cyl(0, 0, 0, 3, 1.1)).cut(cyl(0, 0, 1.3, 3, 2.25)).cut(cyl(-ARM_HOLE, 0, -1, 3, 0.75))


def servo():
    """Datasheet envelope of the SCS0009 in the channel frame, for STEP and extra clearance.

    Includes the gear cover (to 9.4 behind the axis) and its small screw, which scs0009.stl leaves out.
    """
    w = CASE_W / 2
    s = box(-w, w, -CASE_BACK, CASE_FRONT, CASE_BOTTOM, 3.05)
    s = s.union(box(-w, w, -(EAR_BACK + 1.9), EAR_FRONT + 2.1, -EAR_T, 0))
    s = s.union(cyl(0, 0, 3, CASE_TOP, 6.0).intersect(box(-w, w, -7, CASE_FRONT, 0, 9)))
    s = s.union(box(-3.5, 3.5, -9.4, 0, 3, CASE_TOP)).union(cyl(0, -6.3, 6, CASE_TOP + 0.3, 1.1))
    s = s.union(cyl(0, 0, CASE_TOP, CASE_TOP + SPLINE_L, 1.975))
    return s.cut(cyl(0, EAR_FRONT, -3, 1, 1.0)).cut(cyl(0, -EAR_BACK, -3, 1, 1.0)).cut(cyl(0, 0, 4, 12, 0.8))


def on_circle(r, deg):
    return r * cos(radians(deg)), r * sin(radians(deg))


def spool():
    s = cyl(0, 0, 0, FLOOR_Z - (FLANGE_R - FLOOR_R), FLANGE_R)
    cone = cq.Solid.makeCone(FLANGE_R, FLOOR_R, FLANGE_R - FLOOR_R, cq.Vector(0, 0, FLOOR_Z - (FLANGE_R - FLOOR_R)))
    s = union([s, cq.Workplane(cone), cyl(0, 0, FLOOR_Z, TOP_Z, FLOOR_R), cyl(0, 0, TOP_Z, SPOOL_H, FLANGE_R)])
    s = s.cut(horn_pocket(HORN_CLEAR, -1, ARM_T, HUB_TOP + 0.2)).cut(cyl(0, 0, -1, 9, BORE_R))
    s = s.cut(cyl(-ARM_HOLE, 0, 0, 9, M2_CLEAR / 2)).cut(cyl(-ARM_HOLE, 0, SPOOL_H - CBORE, 9, 2.1))
    kx, ky = on_circle(KNOT_R, ANCHOR_DEG)
    lip = cq.Solid.makeCone(KNOT_HOLE / 2 + 0.4, KNOT_HOLE / 2, 0.4, cq.Vector(kx, ky, TOP_Z))  # soft edge for the line
    return s.cut(cyl(kx, ky, TOP_Z - 0.01, 9, KNOT_HOLE / 2)).cut(cq.Workplane(lip)).cut(cyl(kx, ky, SPOOL_H - CBORE, 9, KNOT_POCKET / 2))


def spool_angle(phi):
    """Rotation of the spool frame in the channel frame. The anchor sits PRE_DEG past the tangent point at phi = 0."""
    return -PRE_DEG - phi - ANCHOR_DEG


def ends(n):
    return -SIDE, PITCH * (n - 1) + SIDE


def cover_screws(n):
    last = PITCH * (n - 1)
    rear = [(-9.5, -21.5), (last + 9.5, -21.5)] + [(PITCH * k + 11, -21.5) for k in ((1, 2) if n == 5 else range(1, n - 1))]
    return rear + [(PITCH * k - 4, 26.0) for k in range(0, n, 2)]


def bank_screws(n):
    x0, x1 = ends(n)
    return [(x, y) for x in (x0 - FLANGE_W / 2, x1 + FLANGE_W / 2) for y in (-16.0, 27.0)]


def deck(n):
    x0, x1 = ends(n)
    d = box(x0, x1, BACK, FRONT, 0, DECK_TOP).union(box(x0 - FLANGE_W, x1 + FLANGE_W, BACK, FRONT, 0, FLANGE_T))
    c = SERVO_CLEAR
    for k in range(n):
        x, lx = PITCH * k, PITCH * k + R_PITCH
        for t in (
            box(x - CASE_W / 2 - c, x + CASE_W / 2 + c, -CASE_BACK - c, CASE_FRONT + c, -1, WELL_Z),
            cyl(x, 0, WELL_Z, DECK_TOP + 1, WELL_R),
            cyl(x, EAR_FRONT, -1, 6.0, PILOT_D / 2),
            cyl(x, -EAR_BACK, -1, 6.0, PILOT_D / 2),
            box(lx - 0.6, lx + 0.6, 5, SHOULDER + 1, LINE_Z - 0.6, DECK_TOP + 1),
            box(lx - 4.7, lx + 4.7, SHOULDER, CHANNEL_END, CHANNEL_Z, DECK_TOP + 1),
            box(lx - 3.4, lx + 3.4, CHANNEL_END - 1, FRONT + 1, CHANNEL_Z, DECK_TOP + 1),
        ):
            d = d.cut(t)
    for x, y in cover_screws(n):
        d = d.cut(cyl(x, y, -1, DECK_TOP + 1, M3_CLEAR / 2)).cut(hexagon(x, y, -1, COVER_NUT_Z, M3_AF))
    for x, y in bank_screws(n):
        d = d.cut(cyl(x, y, -1, FLANGE_T + 1, M3_CLEAR / 2))
    return d


def lettering(word, x, y, z, cell=0.75):
    """Boxes that engrave a word centred on x, baseline middle y. Cells overlap a little so no two meet at an edge only."""
    rows = [FONT[c].split() for c in word]
    x -= (sum(len(r[0]) + 1 for r in rows) - 1) * cell / 2
    out = []
    for r in rows:
        for j, bits in enumerate(r):
            for i, bit in enumerate(bits):
                if bit == "1":
                    out.append(box(x + i * cell - 0.03, x + (i + 1) * cell + 0.03, y + (1.5 - j) * cell - 0.03, y + (2.5 - j) * cell + 0.03, z, z + 2).val())
        x += (len(r[0]) + 1) * cell
    return out


def cover(names):
    n = len(names)
    x0, x1 = ends(n)
    z1 = DECK_TOP + COVER_T
    p = box(x0, x1, BACK, FRONT, DECK_TOP, z1)
    words = []
    for x, y in cover_screws(n):
        p = p.cut(cyl(x, y, DECK_TOP - 1, z1 + 1, M3_CLEAR / 2))
    for k, name in enumerate(names):
        x = PITCH * k
        p = p.cut(cyl(x, 0, DECK_TOP - 1, z1 + 1, COVER_HOLE_R))
        for phi in (0, USE_DEG):  # marks for the clamp screw head
            m = box(COVER_HOLE_R - 1, COVER_HOLE_R + 1.2, -0.5, 0.5, DECK_TOP - 1, z1 + 1)
            p = p.cut(m.rotate((0, 0, 0), (0, 0, 1), spool_angle(phi) + ARM_DEG).translate((x, 0, 0)))
        for row, word in enumerate(name.upper().replace("OPPOSITION", "OPPOSE").split("_") if name else ()):
            words += lettering(word, x, -13.0 - 4.9 * row, z1 - 0.6)
    return p.cut(cq.Workplane(words[0].fuse(*words[1:]).clean())) if words else p


def stop():
    """Sliding sheath stop at zero take-up, in the channel frame."""
    x, end = R_PITCH, SHOULDER + STOP_L + NOSE_L
    s = box(x - 4.5, x + 4.5, SHOULDER, SHOULDER + STOP_L, STOP_BOTTOM, STOP_TOP)
    s = s.union(box(x - 3.1, x + 3.1, SHOULDER + STOP_L - 1, end, LINE_Z - 3, STOP_TOP))
    seat, r = SHOULDER + LEDGE, SHEATH_SLOT / 2
    s = s.cut(box(x - 0.45, x + 0.45, SHOULDER - 1, seat + 1, LINE_Z - 0.45, 30))
    s = s.cut(box(x - r, x + r, seat, end + 1, LINE_Z, 30)).cut(ycyl(x, LINE_Z, seat, end + 1, r))
    s = s.cut(ycyl(x, JACK_Z, SHOULDER - 1, SHOULDER + STOP_L + 1, M3_CLEAR / 2))
    s = s.cut(box(x - M3_AF / 2, x + M3_AF / 2, 18.0, 18.0 + M3_NUT_T, 0, JACK_Z + 3.25))
    band = box(x - 9, x + 9, end - 5, end - 2, 0, 30).cut(box(x - 2.3, x + 2.3, end - 6, end, LINE_Z - 2.2, 30))
    return s.cut(band)


def rack(n):
    x0, x1 = ends(n)
    a, b, z0 = x0 - FLANGE_W, x1 + FLANGE_W, DESK_Z
    r = box(a, b, BACK - CLAMP_LIP, FRONT, z0, z0 + BASE_T)
    for u, v in ((a, x0), (x1, b)):
        r = r.union(box(u, v, BACK, FRONT, z0, 0)).cut(box(u - 1, v + 1, -8, 12, z0 + 6, z0 + 14))
        for y in (-14.0, 22.0):
            r = r.cut(xcyl(y, z0 + 18, u - 1, v + 1, M3_CLEAR / 2))
    for x, y in bank_screws(n):
        inner = (x, x0 + 1) if x < 0 else (x1 - 1, x)
        r = r.cut(cyl(x, y, -10, 1, M3_CLEAR / 2)).cut(hexagon(x, y, -3 - M3_NUT_T, -3, M3_AF))
        r = r.cut(box(*inner, y - 3.3, y + 3.3, -3 - M3_NUT_T, -3))
    for k in range(n):
        x = PITCH * k
        for s in (-3.5, 3.5):  # cable tie slots
            r = r.cut(box(x + s - 0.9, x + s + 0.9, BACK - 6, BACK - 2, z0 - 1, z0 + 9))
        r = r.cut(box(x - 7, x + 7, -14, 20, z0 - 1, z0 + 9))
    for x in {0.0, PITCH * (n - 1)}:
        for y in (BACK - 16, 30.0):
            r = r.cut(cyl(x, y, z0 - 1, z0 + 9, 2.25))
    return r


def coupon():
    """Horn pockets at 0.10 / 0.15 / 0.25 radial, sheath slots 2.0-2.3, M3 and M2 trials. Notches count up from 1."""
    c = box(-10, 62, -8, 14, 0, 6)
    for k, g in enumerate((0.10, 0.15, 0.25)):
        c = c.cut(horn_pocket(g, 4.5, 7, 7).translate((20 * k, 0, 0))).cut(cyl(20 * k, 0, 3.8, 7, HUB_R + g))
        c = c.cut(cyl(20 * k, 0, -1, 7, BORE_R)).cut(cyl(20 * k - ARM_HOLE, 0, -1, 7, M2_CLEAR / 2))
        for i in range(k + 1):
            c = c.cut(box(20 * k - 3 + 2.4 * i, 20 * k - 2 + 2.4 * i, -9, -7, -1, 7))
    for k, w in enumerate((2.0, 2.1, 2.2, 2.3)):
        x = -5 + 6 * k
        c = c.cut(box(x - w / 2, x + w / 2, 6, 15, 3, 7)).cut(ycyl(x, 3, 6, 15, w / 2))
    c = c.cut(hexagon(28, 9.3, 3.3, 7, M3_AF)).cut(cyl(28, 9.3, -1, 7, M3_CLEAR / 2))
    for x, d in ((38, 1.5), (44, 1.6), (50, 1.7)):  # 2x7 ear screw pilots
        c = c.cut(cyl(x, 9.3, 0.8, 7, d / 2))
    return c


# ---- bought parts, nominal envelopes
def pan(x, y, z_seat, d, length, head_d, head_h):
    return cyl(x, y, z_seat - length, z_seat, d / 2).union(cyl(x, y, z_seat, z_seat + head_h, head_d / 2))


def clamp_hardware():
    """M2x8 and nut that hold the spool to the horn arm, spool frame."""
    return pan(-ARM_HOLE, 0, SPOOL_H - CBORE, 2.0, 8.0, 3.8, 1.6).union(hexagon(-ARM_HOLE, 0, -1.6, 0, 4.0))


def jack_hardware():
    """M3x20 socket head with its tip on the shoulder. The nut rides in the stop and is left out."""
    s, h = SHOULDER, SHOULDER + 20.0
    return ycyl(R_PITCH, JACK_Z, s, h, 1.5).union(ycyl(R_PITCH, JACK_Z, h, h + 3, 2.75))


def line_path(phi, take=0.0, wrap_step=3.0):
    """Centreline from the knot to the sheath seat, channel frame."""
    a = -PRE_DEG - phi
    kx, ky = on_circle(KNOT_R, a)
    pts = [(kx, ky, ARM_Z + SPOOL_H - CBORE), (kx, ky, ARM_Z + TOP_Z)]
    m = max(2, int(-a / wrap_step) + 1)
    pts += [(*on_circle(R_PITCH, a * (1 - i / m)), LINE_Z) for i in range(m + 1)]
    return pts + [(R_PITCH, SHOULDER + LEDGE + take, LINE_Z)]


def wound_length(phi):
    p = line_path(phi)[2:-1]
    return sum(hypot(q[0] - r[0], q[1] - r[1]) for q, r in zip(p, p[1:]))


def throw(deg=USE_DEG):
    return 2 * pi * R_PITCH * deg / 360


def counts(phi):
    """Servo position for phi with the working turn centred in the 300 deg range."""
    return round((phi + OVER_DEG) / ELEC_DEG * COUNTS)
