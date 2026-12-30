"""Open PETG metacarpal frame. One wrist print, keyed sockets, five exposed line spans.

Coordinate convention and angles are from rig.py. There is no back shell.
The 2 mm pins and the M2 socket bolts are different parts.
"""

import cadquery as cq
import numpy as np
from OCP.gp import gp_Trsf
from rig import apply, HERE
from mechanism import dimensions
from digits.digit import base_interface, base_pocket

# The inner lane goes to middle/ring. The other end of the elastic is
# locally stopped at the knuckle, so five of the ten heel lanes are unused.
# Only (24, -7.2) is a usable spare. The four dorsal ports (z = 3.6, 7.2)
# run into the back struts just after the heel; don't route a line there.
LANES = {
    "index": (-24, -3.6),
    "middle": (-24, 0),
    "ring": (24, 0),
    "little": (24, -3.6),
    "thumb": (-24, -7.2),
}
PLATE = 11.4
CLEAR = 0.20
TAB_REAR = -16
SOCKET_REAR = -21
SOCKET_LIP = -8.65
# Outer lip chamfer: along the socket, and into its wall. The shallow side
# leaves at least 0.85 mm of rim, and the long one stops short of the nuts.
LIP_CHAMFER = (0.8, 0.5)
CORD_RELIEF_D = 2.6


def loc(matrix):
    tr = gp_Trsf()
    tr.SetValues(*np.asarray(matrix[:3, :], float).ravel())
    return cq.Location(tr)


def box(x, y, z, w, d, h):
    return cq.Solid.makeBox(w, d, h, (x - w / 2, y - d / 2, z - h / 2))


def rod(a, b, diameter):
    d = np.subtract(b, a)
    return cq.Solid.makeCylinder(
        diameter / 2, float(np.linalg.norm(d)), tuple(a), tuple(d)
    )


def beam(a, b, width, height):
    # A ruled octagonal beam with level webs, printable from the wrist up.
    def profile(center):
        x, y, z = center
        w = width / 2
        h = height / 2
        c = min(w, h) * 0.50
        return cq.Wire.makePolygon(
            [
                (x + u, y, z + v)
                for u, v in [
                    (-w + c, -h),
                    (w - c, -h),
                    (w, -h + c),
                    (w, h - c),
                    (w - c, h),
                    (-w + c, h),
                    (-w, h - c),
                    (-w, -h + c),
                ]
            ],
            close=True,
        )

    return cq.Solid.makeLoft([profile(a), profile(b)], ruled=True)


def socket_dims(d):
    i = base_interface(d.lengths, d.widths)
    w = 2 * i["tab_box_x"][1]
    screw = 16 if d.name in ("little", "index", "thumb") else 18
    return i, w + 3.4, screw - 1.8, screw


def socket(d):
    i, w, h, _ = socket_dims(d)
    rear, lip = SOCKET_REAR, SOCKET_LIP
    raw = box(0, (rear + lip) / 2, 0.15, w, lip - rear, h)
    raw = cq.Workplane(obj=raw).edges("|Y").chamfer(1.45).val()
    # Bevel the four outer flats at the entrance, where a glove catches.
    along, into = LIP_CHAMFER
    outline = [
        cq.Wire.makePolygon(
            [
                (sx * (w / 2 - c), y, 0.15 + sz * (h / 2 - c))
                for sx, sz in [(-1, -1), (1, -1), (1, 1), (-1, 1)]
            ],
            close=True,
        )
        for y, c in [(lip - along, 0), (lip, into)]
    ]
    front = cq.Solid.makeLoft(outline, ruled=True)
    body = box(0, (rear + lip - along) / 2, 0.15, w, lip - along - rear, h)
    raw = raw.intersect(body.fuse(front)).clean()
    pocket = base_pocket(d.lengths, d.widths, CLEAR)
    # Open the pocket to the front. Both M2 bolts retain the tab.
    # A short slot exposes the elastic stop on the back.
    relief = box(0, -15.25, 7, 4.0, 4.6, 8)
    return [s.moved(loc(d.frame)) for s in (raw, pocket, relief)]


def bolt_set(d):
    """Nominal envelopes for inserted hardware. No helical thread geometry."""
    i, _, h, L = socket_dims(d)
    z = 0.15 - h / 2
    result = {}
    for j, (x, y) in enumerate(i["bolt_xy"]):
        # This nut's dorsal corner came within 0.45 mm of the glove, so
        # that one screw goes in from the back. All others: head palmar.
        reverse = d.name == "thumb" and j == 0
        head = cq.Solid.makeCylinder(1.9, 1.1, (x, y, z - 1.1))
        head = cq.Workplane(obj=head).edges("<Z").fillet(0.46).val()
        shaft = cq.Solid.makeCylinder(1.0, L, (x, y, z))
        screw = head.fuse(shaft)
        key = (
            cq.Workplane("XY", origin=(x, y, z - 1.2))
            .polygon(6, 1.5 / np.cos(np.pi / 6))
            .extrude(0.85)
            .val()
        )
        nut = (
            cq.Workplane("XY", origin=(x, y, z + h))
            .polygon(6, 4 / np.cos(np.pi / 6))
            .circle(1.01)
            .extrude(1.6)
            .val()
        )
        screw = screw.cut(key)
        if reverse:
            axis = (x, y, 0.15), (x, y + 1, 0.15)
            screw, nut = (s.rotate(*axis, 180) for s in (screw, nut))
        result[f"bolt{j}"] = screw.moved(loc(d.frame))
        result[f"nut{j}"] = nut.moved(loc(d.frame))
    return result


def span(d):
    x, z = LANES[d.name]
    exitpoint = base_interface(d.lengths, d.widths)["flexor_exit"]
    # A straight run in open air between the two guides. Each end has
    # an allowance for a protective eyelet. No claimed friction figure.
    return np.array(
        [
            [x, 0, z],
            [x, PLATE, z],
            apply(d.frame, [0, SOCKET_REAR, exitpoint[2]]),
            apply(d.frame, exitpoint),
        ]
    )


def cord_relief(d):
    """Open groove where the thumb line passes its brace. The line itself stays put."""
    _, start, end, _ = span(d)
    # Start clear of the heel, so the mouth of the lane keeps its edge.
    start = start + 2 * (end - start) / np.linalg.norm(end - start)
    return rod(start, end, CORD_RELIEF_D)


def heel_stock():
    # A rounded heel with a central bus window. The diagonal struts are
    # on the back, leaving the palmar side clear for the flexor fan.
    heel = (
        cq.Workplane(obj=box(0, PLATE / 2, 0, 57, PLATE, 25.8))
        .edges("|Y")
        .fillet(7.2)
        .val()
    )
    tools = [box(0, 5, 0, 16.4, 16, 12.4)]
    for x in (-18, 18):
        for z in (-8, 8):
            tools.append(rod((x, -1, z), (x, 8.6, z), 2.62))
    for x in (-24, 24):
        for z in (-7.2, -3.6, 0, 3.6, 7.2):
            tools.append(rod((x, -1, z), (x, PLATE + 1, z), 2.6))
    return heel, tools


def skeleton(specs):
    heel, tools = heel_stock()
    solids = []
    # Each row runs from the heel towards its own knuckle. A high
    # diagonal on either side resists splay while leaving an open back.
    for start, end, w, h in [
        ((-21.5, 9, 6.6), (-26.5, 75, 2.2), 10, 6.6),
        ((-13.0, 9, 6.4), (-4.7, 77, 2.3), 9, 6.3),
        ((12, 9, 6.4), (16.1, 73, 2.1), 9, 6.3),
        ((21.5, 9, 6.4), (34.4, 62, -1.2), 9, 6.0),
        ((-21, 20, 6.3), (-8, 45, 5.0), 6.5, 4.7),
        ((16.0, 20, 6.2), (-8, 50, 4.7), 6.5, 4.7),
        ((-7, 46, 4.7), (14.6, 64, 3.0), 6.5, 4.7),
        ((14, 32, 5.0), (31.8, 54, 1.5), 6.5, 4.7),
        ((-9, 43, 4.8), (-26, 63, 3.6), 6.5, 4.7),
        ((-26, 13, 5.4), (-38.5, 51, -14.4), 7.5, 7),
        ((-35, 43, -10), (-26, 57, 3.2), 6.5, 5.5),
    ]:
        solids.append(beam(start, end, w, h))
    for d in specs.values():
        frame, pocket, relief = socket(d)
        solids.append(frame)
        tools.extend([pocket, relief])
    tools.append(cord_relief(specs["thumb"]))
    palm = heel.fuse(*solids).clean()
    if len(palm.Solids()) != 1:
        raise ValueError(f"{len(palm.Solids())} separate pieces before cutting sockets")
    palm = palm.cut(*tools).clean()
    if not palm.isValid() or len(palm.Solids()) != 1:
        raise ValueError("Frame must be a single valid solid")
    return palm.Solids()[0]


if __name__ == "__main__":
    specs = dimensions()
    palm = skeleton(specs)
    print("Palm", len(palm.Faces()), "faces,", round(palm.Volume() / 1000, 1), "cm3")
    for n, d in specs.items():
        s = span(d)
        for j, (a, b) in enumerate(zip(s, s[1:])):
            hit = palm.intersect(rod(a, b, 1.2))
            if hit.Volume() > 1e-6:
                print(n, "segment", j, "clips", hit.Volume(), "at", hit.Center())
    cq.exporters.export(palm, str(HERE / "out/palm.step"))
