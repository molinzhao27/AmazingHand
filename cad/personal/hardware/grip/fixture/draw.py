"""preview.png from the real solids. No window is opened."""

import sys

import fixture as x
import numpy as np

sys.path.insert(1, str(x.HERE.parent / "bench_fit"))
import importlib.util  # noqa: E402

spec = importlib.util.spec_from_file_location("bench_draw", x.HERE.parent / "bench_fit/draw.py")
d = importlib.util.module_from_spec(spec)
spec.loader.exec_module(d)
plt, f = d.plt, x.f


def main():
    color = lambda n: "#8cc8ea" if n == "bottle" else "#2b7a4b" if n.startswith(("marble", "peg")) else d.PRINT if n.startswith(("saddle", "post", "cap", "pull_post", "fork", "wheel", "breakout")) else d.DECK  # noqa: E731
    mine = x.printed() | x.sled_wood() | x.slide_wood() | x.seats() | {"bottle": x.bottle()}
    items = [(d.fine(d.tris(s)), color(n)) for n, s in mine.items()]
    items += [(d.fine(d.tris(s)), d.WOOD if n in f.BOARDS else d.BLOCK) for n, s in f.wood().items()]
    items += [(d.tris(s), "#c9ccd1") for n, s in d.c.printed().items()]
    items += [(d.tris(s), "#c0392b" if n == "pull_pin" else d.RACK) for n, s in x.rack_parts().items()]
    hand = [(t, d.HAND) for t in d.hand("bottle")]
    X, Y, Z = np.eye(3)
    fig, (a, e) = plt.subplots(2, 1, figsize=(13, 10.5), height_ratios=[1.25, 1], dpi=120)
    d.paint(a, items + hand, Y, -X, Z)
    for n in x.LINES:
        p, q = x.line_points(n)
        a.plot([p[1], q[1] - 12], [-p[0], -q[0]], color="#1c7fb5", lw=1.0)
    p, q = x.xy(x.POSTS["pull_post"]), x.xy(x.PULL_S + 12)
    a.plot([p[1], q[1]], [-p[0], -q[0]], color="#b3261e", lw=1.6)
    d.note(a, "pull weight\nover the desk edge", (-120, -330), (q[1], -q[0]))
    d.note(a, "sled on three marbles", (150, 235), (x.xy(-130)[1], -x.xy(-130)[0]))
    d.note(a, "ten weights hang\nbehind the desk end", (-800, 235), (x.IDLER_Y - 10, -60))
    d.note(a, "slide, 40 mm to slack all lines.\nRed pin holds it", (-590, 235), (x.PIN_XY[1], -x.PIN_XY[0]))
    d.note(a, "existing tube seats\non a riser", (-370, 240), (-361, 100))
    a.set_xlim(-890, 215), a.set_ylim(-350, 260)
    a.set_title("From above, thumb side at the top", fontsize=10, loc="left")
    h = np.radians(x.HEADING)
    s, v = np.array([np.cos(h), np.sin(h), 0]), np.array([-np.sin(h), np.cos(h), 0])
    near = {n: q for n, q in mine.items() if n.startswith(("saddle", "plank", "cap", "pull", "track", "marble", "peg", "fork_pull", "wheel_pull", "bottle"))}
    d.paint(e, [(d.fine(d.tris(q)), color(n)) for n, q in near.items()] + hand, s, Z, -v)
    o = float(np.array([*x.xy(0), 0]) @ s)
    z = f.DESK
    e.plot([o - 190, o + x.PULL_S - 35], [z, z], color=d.INK, lw=1.4)
    top = x.CENTRE[2]
    e.plot([o + x.POSTS["pull_post"], o + x.PULL_S], [top, top], color="#b3261e", lw=1.4)
    e.plot([o + x.PULL_S + 12] * 2, [top - 12, z - 40], color="#b3261e", lw=1.4)
    d.dim(e, (o - 180, z), (o - 180, top), f"{top - z:.1f}")
    d.dim(e, (o + x.SADDLES[0], z - 16), (o + x.SADDLES[1], z - 16), "saddles 107")
    d.dim(e, (o + x.PLANK[0], z - 34), (o + x.PLANK[1], z - 34), "plank 300")
    d.note(e, "M3 screw pushes\non the cap", (o - 150, top + 45), (o - 112, top))
    d.note(e, "about 565 g of water\ngives 5.20 N", (o + 230, z - 32), (o + x.PULL_S + 12, z - 30))
    e.set_xlim(o - 205, o + 350), e.set_ylim(z - 48, 30)
    e.set_title("Across the bottle, seen from the wrist. The marbles carry the bottle, the hand feels only the sideways pull", fontsize=10, loc="left")
    fig.tight_layout()
    fig.savefig(x.HERE / "preview.png")


if __name__ == "__main__":
    main()
