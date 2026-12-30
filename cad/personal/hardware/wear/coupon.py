"""Two small wear pieces: the drawn mouth beside the rounded one. Run from cad/personal.

python -m hardware.wear.coupon       # a few seconds, writes wear/stl and coupon.step

finger_lips  index middle joint, tongue side: same bore, wall and slanted face as the link.
             One notch = drawn sphere, two notches = arc of 0.8 mm. Prints palmar side down.
port_lips    heel port, 2.6 mm bore: one notch = drawn square rim, two = arc of 4 mm.
             Prints with the bores upright, like the palm.
"""

import cadquery as cq
import numpy as np

from build_hand import Part
from digits import digit
from hardware.frames import ROOT
from hardware.wear import lips
from mechanism import dimensions

LANE = 6.0  # lanes at x = -6 and +6
PORT_ANGLE = 45.0


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def notches(y, z0, z1):
    out = [box(-13, -11.4, y, y + 1, z0, z1)]
    return out + [box(11.4, 13, a, a + 1, z0, z1) for a in (y, y + 2.5)]


def finger():
    s = dimensions()["index"]
    d, j = digit.Dims(s.lengths, s.widths), 1
    wall = digit.LINE_INSET - digit.PALMAR_FLAT  # bore centre to palmar face
    lean = np.tan(np.radians(d.beta[j] + digit.STOP_GAP))
    body = box(-12, 12, 0, 22, -wall, 6)
    wedge = cq.Wire.makePolygon(
        [cq.Vector(-20, y, z) for y, z in ((0, 0), (-5, 0), (-5, -9), (9 * lean, -9))],
        close=True,
    )
    cuts = [cq.Solid.extrudeLinear(wedge, [], cq.Vector(40, 0, 0))]
    for x in (-LANE, LANE):
        cuts.append(
            cq.Solid.makeCylinder(
                lips.BORE, 30, cq.Vector(x, -3, 0), cq.Vector(0, 1, 0)
            )
        )
    cuts.append(
        cq.Solid.makeSphere(
            1.25, cq.Vector(-LANE, 0, 0), cq.Vector(1, 0, 0), -90, 90, 360
        )
    )
    rho, angle = lips.TONGUE
    cuts += lips.bent(
        [LANE, 0, 0],
        [0, 1, 0],
        [0, 0, -1],
        rho,
        angle,
        lips.lip_depth(d, j, False),
        lead=2.0,
    )
    cuts.append(cq.Solid.makeCylinder(1.7, 20, cq.Vector(0, 15, -5)))
    return digit._solid("finger_lips", body.cut(*cuts, *notches(15, -5, 7)))


def port():
    body = box(-12, 12, -14, 0, -5, 5)
    cuts = [
        cq.Solid.makeCylinder(1.3, 20, cq.Vector(x, -16, 0), cq.Vector(0, 1, 0))
        for x in (-LANE, LANE)
    ]
    a = np.radians(PORT_ANGLE)
    cuts += lips.bent(
        [LANE, 0, 0],
        [0, -1, 0],
        [0, 0, -1],
        lips.HEEL,
        PORT_ANGLE,
        lips.HEEL * np.sin(a),
        1.3,
        lead=1.0,
    )
    cuts.append(cq.Solid.makeCylinder(1.7, 20, cq.Vector(0, -7, -10)))
    return digit._solid("port_lips", body.cut(*cuts, *notches(-6, -6, 6)))


def main():
    folder = ROOT / "wear/stl"
    folder.mkdir(parents=True, exist_ok=True)
    both = cq.Assembly(name="wear_pieces")
    for name, shape, turn in (("finger_lips", finger(), 0), ("port_lips", port(), 90)):
        both.add(shape, name=name, loc=cq.Location(cq.Vector(0, 0, 0 if turn else 20)))
        m = Part(name, "", shape.rotate(cq.Vector(), cq.Vector(1, 0, 0), turn)).mesh()
        m.apply_translation([0, 0, -m.bounds[0, 2]])
        if m.body_count != 1:
            raise ValueError(name)
        m.export(folder / f"{name}.stl")
        print(name, m.extents.round(2), f"{m.volume / 1000:.2f} cm3")
    both.export(str(ROOT / "wear/coupon.step"))
    again = cq.importers.importStep(str(ROOT / "wear/coupon.step")).solids().vals()
    if len(again) != 2 or not all(x.isValid() for x in again):
        raise ValueError("STEP round trip")


if __name__ == "__main__":
    main()
