"""fingers.png for the README: the middle and ring cartridges at rest, whole and cut at the cord. CPU only."""

import cad
import fingers as F
from digits import render as R


def views():
    for i, name in enumerate(F.FITS):
        c = F.Cartridge(name)
        q, x0 = c.rest, (1 - i) * 0.5
        bodies = c.bodies(q, 0.7)
        extra = {"flexor0": bodies["cord_a"], "flexor1": bodies["cord_b"], "flexor9": bodies["knot"],
                 "elastic": bodies["spring"], "pin9": bodies["clamp_screw"]}
        solid = {k: c.pose(s, q, cad.bone_of(k)) for k, s in c.parts[1].items()}
        keep = F.box(*sorted((-30 * c.s, c.f.cord_x * c.s)), -60, 140, -120, 60)
        cut = {k: s.intersect(keep) for k, s in solid.items() if not k.startswith("pin")}
        look, mid = (c.s, 0, 0), (0, 42, -27)
        yield (0, x0, 0.5, 0.5), {**solid, **extra}, look, (0, 0, 1), mid, 41
        yield (0.5, x0, 0.5, 0.5), {**cut, **extra}, look, (0, 0, 1), mid, 41


if __name__ == "__main__":
    R.render([((x, y, x + w, y + h), *rest) for (x, y, w, h), *rest in views()], F.HERE / "fingers.png", (1800, 1300))
