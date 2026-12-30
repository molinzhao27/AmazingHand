"""Where the lines push on a proximal link, from the hand's own routes. M takes the hand frame to the bed, see build.stand."""

import numpy as np

from digits import digit
from hardware.assist.geometry import LINKS, LIP_RHO
from hardware.grip.kit import assembly as kit
from hardware.passage.check import finger_arc
from hardware.wear import lips

KNOT = (0.8, 1.1, 1.4)  # rings on which a 3.2 mm stopper knot bears


def put(M, p):
    return np.asarray(p, float) @ M[:3, :3].T + M[:3, 3]


def corners(points, tension):
    """A taut line pushes on every corner with the sum of its two pulls."""
    d = np.diff(points, axis=0)
    d /= np.linalg.norm(d, axis=1)[:, None]
    return tension * (d[1:] - d[:-1])


def assist(a, n, bend, tension, M):
    """(points, forces) of the assist line on the lip and at the knot, first knuckle bent by `bend` degrees, no friction."""
    k, pose = a.at[n], kit.POSES["bottle"] | {n: np.array([0, bend, 0, 0.0])}
    link = a.h.world(pose)[LINKS[n][0]]
    run = (a._line(n, pose)[0] - link[:3, 3]) @ link[:3, :3]
    run = run[-27:]  # last free point, 25 points round the lip, knot
    f = corners(run, tension)
    p, centre = run[1:-1].copy(), np.array(k.lip_centre)
    out = p[:, 1:] - centre
    p[:, 1:] = centre + out * (LIP_RHO / np.linalg.norm(out, axis=1))[:, None]
    way = run[-2] - run[-1]
    way /= np.linalg.norm(way)
    turn = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    ring = np.vstack([[[k.side * k.knot[0] + r * np.cos(t), k.knot[1], -k.lip_z + r * np.sin(t)] for t in turn] for r in KNOT])
    ring = ring[(k.side * ring[:, 0] > 1.8) & (np.abs(ring[:, 2] + k.lip_z) < digit.POCKET_W / 2)]
    W = M @ a.h.neutral[LINKS[n][0]]
    return put(W, np.vstack([p, ring])), np.vstack([f, np.repeat([way * tension / len(ring)], len(ring), 0)]) @ W[:3, :3].T, len(p)


def main_line(a, n, bend, tension, M):
    """The main bend line on its own rounded mouth. Each half of the joint is taken to turn it by half the bend."""
    spec = a.h.specs[n]
    d = digit.Dims(spec.lengths, spec.widths)
    p = finger_arc(d, 0, False)
    rho, angle = lips.TONGUE
    turn = np.linspace(0, angle, len(p) - 1)
    p = p[:-1][turn <= bend / 2]
    way = np.diff(p, axis=0)[0] * [0, 1, 1]
    inward = -way / np.linalg.norm(way)
    down = np.array([0, 0, -1]) - inward * (np.array([0, 0, -1]) @ inward)
    down /= np.linalg.norm(down)
    centre = p[0] + (rho + lips.BORE) * down
    f = corners(np.vstack([p[0] + inward, p, p[-1] + (p[-1] - p[-2])]), tension)
    W = M @ a.h.neutral[LINKS[n][0]]
    return put(W, centre + (p - centre) * rho / (rho + lips.BORE)), f @ W[:3, :3].T
