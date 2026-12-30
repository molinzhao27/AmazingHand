"""One-line test board: two end blocks, two gates and a 1:1 drilling template. mm.

    python fixture.py          # stl/, fixture.json, template.pdf
    python fixture.py --slice  # also slices with the hand's PETG settings (needs Anycubic Slicer Next)

The index curl sheath lies in one tilted plane, so a flat board carries its exact curve, stop face to stop face.
Board frame: x sideways, y up, origin at the drive-end stop face. The drive end points down so weights hang straight.
"""

import json
import sys
import tempfile
from pathlib import Path

import cadquery as cq
import matplotlib
import numpy as np

import rod

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE, P = rod.HERE, rod.P
AXIS = 8.0  # line above the board
WIDE, HIGH, WALL = 30.0, 14.0, 6.0
SEAT_D, STOP_D = P.wrist["ports"]["seat_d"], P.wrist["ports"]["line_hole_d"]  # same bores as the wrist fitting
SCREW_X, SCREW_D = 10.0, 4.0
FOOT, FOOT_L = 4.0, 11.0  # gate foot behind the plate
GATE_T, GATE_D = P.guide_t, P.guide_d  # same as the bench combs
WASHER = 0.3
PAGE, MARGIN = (215.9, 279.4), 10.0


def curve():
    """Centreline in the board plane, and the largest distance from that plane."""
    x, seat = rod.centreline("index_flex", 0.5)
    d = x - x[0]
    side = np.array([d[-1, 0], 0.0, d[-1, 2]])
    side /= np.linalg.norm(side)
    flat = np.column_stack([d @ side, d[:, 1]])
    return flat, float(abs(d @ np.cross(side, [0, 1, 0])).max()), seat


def places():
    """Where each part sits: reference point on the axis and direction of the line, degrees from +y towards +x."""
    c, off, _ = curve()
    out = {"end_drive": (0.0, 0.0, 0.0), "end_hand": (float(c[-1, 0]), float(c[-1, 1]), 0.0)}
    y0 = P.y1 - rod.SEATS[0]
    for title, y, *_ in P.slides:
        i = int(abs(c[:, 1] - (y - y0)).argmin())
        t = c[i + 1] - c[i - 1]
        out[f"gate_{title}"] = (float(c[i, 0]), float(c[i, 1]), float(np.degrees(np.arctan2(t[0], t[1]))))
    # Same length of line without a sheath: the hand block moved straight above the drive block.
    out["end_hand_bare"] = (0.0, rod.length(c), 0.0)
    return out


def cyl(d, z0, z1, x=0.0, y=0.0):
    return cq.Solid.makeCylinder(d / 2, z1 - z0, cq.Vector(x, y, z0))


def across(d, x, z, y0, y1):
    return cq.Solid.makeCylinder(d / 2, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0))


def end(seat):
    """Print pose: line along z, outer face on the bed, board face at y = -AXIS."""
    h = WALL + seat
    s = cq.Workplane("XY").box(WIDE, HIGH, h, centered=(True, False, False)).translate((0, -AXIS, 0)).edges("|Z").chamfer(1).val()
    cuts = [cyl(STOP_D, -1, h + 1), cyl(SEAT_D, WALL, h + 1), cq.Solid.makeCone(STOP_D / 2 + 0.4, STOP_D / 2, 0.4)]
    cuts += [across(SCREW_D, x, h / 2, -AXIS - 1, HIGH) for x in (-SCREW_X, SCREW_X)]
    return s.cut(*cuts).clean()


def gate():
    """Print pose: plate on the bed. The foot points away from the bed and screws down to the board."""
    s = cq.Workplane("XY").box(WIDE, HIGH, GATE_T, centered=(True, False, False))
    s = s.union(cq.Workplane("XY").box(WIDE, FOOT, GATE_T + FOOT_L, centered=(True, False, False))).translate((0, -AXIS, 0)).val()
    cuts = [cyl(GATE_D, -1, GATE_T + 1)]
    cuts += [across(SCREW_D, x, GATE_T + FOOT_L / 2 + 0.7, -AXIS - 1, 0) for x in (-SCREW_X, SCREW_X)]
    return s.cut(*cuts).clean()


def parts():
    return {"end_drive": end(rod.SEATS[0]), "end_hand": end(rod.SEATS[1]), "gate": gate()}


def outline(name):
    """Footprint corners and screw centres in the part's own frame: along the line from its reference point."""
    if name.startswith("gate"):
        lo, hi, hole = -GATE_T / 2, GATE_T / 2 + FOOT_L, FOOT_L / 2 + 0.7 + GATE_T / 2
    else:
        seat = rod.SEATS[0 if name == "end_drive" else 1]
        lo, hi, hole = -WALL, seat, (WALL + seat) / 2 - WALL
        if name != "end_drive":
            lo, hi, hole = -hi, -lo, -hole
    w = WIDE / 2
    return np.array([[-w, lo], [w, lo], [w, hi], [-w, hi]]), np.array([[-SCREW_X, hole], [SCREW_X, hole]])


def placed(points, place):
    x, y, a = place
    a = np.radians(a)
    return points @ np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]) + [x, y]


def draw(c, where):
    x0, y0, overlap = -24.0, -46.0, 12.0
    w, h = PAGE[0] - 2 * MARGIN, PAGE[1] - 2 * MARGIN
    from matplotlib.backends.backend_pdf import PdfPages

    with PdfPages(HERE / "template.pdf", metadata={"CreationDate": None}) as pdf:
        for page in range(2):
            low = y0 + page * (h - overlap)
            fig = plt.figure(figsize=[v / 25.4 for v in PAGE])
            ax = fig.add_axes((MARGIN / PAGE[0], MARGIN / PAGE[1], w / PAGE[0], h / PAGE[1]), xlim=(x0, x0 + w), ylim=(low, low + h))
            ax.set_xticks([]), ax.set_yticks([])
            ax.plot(c[:, 0], c[:, 1], "k", lw=0.5)
            ax.plot([0, 0], [-46, where["end_hand_bare"][1] + 15], "0.5", lw=0.4, ls="--")
            for name, place in where.items():
                o, s = outline(name)
                o, s = placed(np.vstack([o, o[:1]]), place), placed(s, place)
                bare = name == "end_hand_bare"
                ax.plot(o[:, 0], o[:, 1], "0.5" if bare else "k", lw=0.8, ls="--" if bare else "-")
                ax.plot(s[:, 0], s[:, 1], "+", color="k", ms=11, mew=0.6)
                if name.startswith("gate"):  # which side the plate stands on
                    edge = placed(np.array([[-WIDE / 2, GATE_T / 2], [WIDE / 2, GATE_T / 2]]), place)
                    ax.plot(edge[:, 0], edge[:, 1], "k", lw=0.4)
                ax.text(o[:, 0].mean() + (20 if name == "end_drive" else 0), o[:, 1].max() + 3,
                        name.replace("_", " ") + (" (line only)" if bare else ""), fontsize=8, ha="center", clip_on=True)
            for i in range(31):  # reading scale beside the hanging line
                y = -8.0 - i
                ax.plot([1.5, 7 if i % 5 == 0 else 4.5], [y, y], "k", lw=0.35)
                if i % 10 == 0:
                    ax.text(8, y, f"{i}", fontsize=7, va="center", clip_on=True)
            seam = y0 + h - overlap / 2
            for x in (x0 + 8, x0 + w - 8):
                ax.plot([x - 5, x + 5], [seam, seam], "k", lw=0.5), ax.plot([x, x], [seam - 5, seam + 5], "k", lw=0.5)
            ax.text(x0 + w / 2, seam, "lay the two seam crosses on each other", fontsize=7, ha="center", va="center", color="0.3")
            bar = low + (6 if page == 0 else h - 12)
            ax.plot([60, 160], [bar, bar], "k", lw=1)
            for x in (60, 160):
                ax.plot([x, x], [bar - 2, bar + 2], "k", lw=0.8)
            ax.text(110, bar + 2, "must measure 100 mm. Print at 100 %, not fit to page", fontsize=8, ha="center")
            pdf.savefig(fig)
            plt.close(fig)


def main():
    (HERE / "stl").mkdir(exist_ok=True)
    c, off, _ = curve()
    where, made = places(), {}
    for name, s in parts().items():
        assert s.isValid() and len(s.Solids()) == 1, name
        s.exportStl(str(HERE / f"stl/{name}.stl"), 0.02, 0.15)
        b = s.BoundingBox()
        made[name] = dict(quantity=2 if name == "gate" else 1, size_mm=[round(v, 1) for v in (b.xlen, b.ylen, b.zlen)])
    draw(c, where)
    coil = rod.length(c) - sum(rod.SEATS) - 2 * WASHER
    data = dict(
        status="CAD only, nothing printed", line="index_flex", out_of_plane_mm=round(off, 3), sheath_mm=round(rod.length(c), 1),
        coil_first_cut_mm=round(coil), parts=made,
        places={n: dict(x=round(p[0], 1), y=round(p[1], 1), turn_deg=round(p[2], 1), screws=placed(outline(n)[1], p).round(1).tolist())
                for n, p in where.items()})
    if "--slice" in sys.argv:
        from printing import check_slicing as slicer

        with tempfile.TemporaryDirectory() as tmp:
            files = [HERE / f"stl/{n}.stl" for n in made]
            copy = Path(tmp) / "gate_b.stl"
            copy.write_bytes(files[-1].read_bytes())
            row = slicer.job("sheath_board", [*files, copy], False, Path(tmp), False)
        data["slicing"] = {k: row[k] for k in ("time", "grams_total", "slicer_warnings", "checks")}
        assert all(row["checks"].values()), row["checks"]
    (HERE / "fixture.json").write_text(json.dumps(data, indent=1) + "\n")
    print(json.dumps(data, indent=1))


if __name__ == "__main__":
    main()
