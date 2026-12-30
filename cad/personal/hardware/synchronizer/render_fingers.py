"""fingers.png for the README: the middle, ring and little cartridges at rest, whole and cut at the cord. CPU only."""

import cad
import fingers as F
from digits import render as R


def views():
    for i, name in enumerate(F.FITS):  # one row per finger
        c = F.Cartridge(name)
        q, h = c.rest, 1 / len(F.FITS)
        y0 = 1 - (i + 1) * h
        bodies = c.bodies(q, 0.7)
        extra = {"flexor0": bodies["cord_a"], "flexor1": bodies["cord_b"], "flexor9": bodies["knot"],
                 "elastic": bodies["spring"], "pin9": bodies["clamp_screw"]}
        solid = {k: c.pose(s, q, cad.bone_of(k)) for k, s in c.parts[1].items()}
        keep = F.box(*sorted((-30 * c.s, c.f.cord_x * c.s)), -60, 140, -120, 60)
        cut = {k: s.intersect(keep) for k, s in solid.items() if not k.startswith("pin")}
        look, mid = (c.s, 0, 0), (0, 42, -27)
        yield (0, y0, 0.5, h), {**solid, **extra}, look, (0, 0, 1), mid, 41
        yield (0.5, y0, 0.5, h), {**cut, **extra}, look, (0, 0, 1), mid, 41


if __name__ == "__main__":
    R.render([((x, y, x + w, y + h), *rest) for (x, y, w, h), *rest in views()], F.HERE / "fingers.png", (1800, 1900))
