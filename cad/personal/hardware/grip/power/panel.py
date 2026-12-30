"""Printed control panel and board spacers. Writes stl/ and step/. Needs cadquery."""

import cadquery as cq

import layout as L

P, B = L.P, L.B


def panel():
    """Top plate on the print bed, legs up. No supports. Modelled as installed, z = 0 on the base."""
    (x0, x1), (y0, y1), h, t, c = P["x"], P["y"], P["h"], P["t"], P["column"]

    def box(a, b, d, e, f, g):
        return cq.Workplane(cq.Solid.makeBox(b - a, e - d, g - f, cq.Vector(a, d, f)))

    def hole(x, y, z0, z1, d):
        return cq.Workplane(cq.Solid.makeCylinder(d / 2, z1 - z0, cq.Vector(x, y, z0)))

    s = box(x0, x1, y0, y1, h - t, h).union(box(x0, x1, y0, y0 + t, 0, h)).union(box(x0, x1, y1 - t, y1, 0, h))
    for x, y in L.panel_screws():
        s = s.union(box(x - c / 2, x + c / 2, y - c / 2, y + c / 2, 0, h - 1))
    for x, y in L.panel_screws():
        s = s.cut(hole(x, y, -1, 22, P["screw_pilot_d"]))
    s = s.cut(hole(*P["S1"]["xy"], h - t - 1, h + 1, P["S1"]["hole"]))
    s = s.cut(hole(*P["S2"]["xy"], h - t - 1, h + 1, P["S2"]["hole"])).cut(hole(*P["S2"]["xy"], h - t - 1, h - P["S2"]["local_t"], 2 * P["S2"]["body_r"]))
    j = P["J0"]
    return s.cut(cq.Workplane(cq.Solid.makeCylinder(j["hole"] / 2, t + 2, cq.Vector(j["x"], y0 - 1, j["z"]), cq.Vector(0, 1, 0))))


def spacer():
    return cq.Workplane("XY").circle(4).circle(1.7).extrude(B["spacer_mm"])


def main():
    for d in ("stl", "step"):
        (L.HERE / d).mkdir(exist_ok=True)
    made = {"control_panel": panel().rotate((0, 0, 0), (1, 0, 0), 180), "board_spacer": spacer()}
    for n, s in made.items():
        v = s.val()
        assert v.isValid() and len(s.solids().vals()) == 1, n
        b = v.BoundingBox()
        s = s.translate((-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))
        cq.exporters.export(s, str(L.HERE / f"stl/{n}.stl"), tolerance=0.05)
        cq.exporters.export(s, str(L.HERE / f"step/{n}.step"))
        print(n, [round(q, 1) for q in (b.xlen, b.ylen, b.zlen)], round(v.Volume() / 1000, 1), "cm3")


if __name__ == "__main__":
    main()
