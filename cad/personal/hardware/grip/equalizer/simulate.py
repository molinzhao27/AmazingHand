"""Independent check: lines as tension-only springs, two fingers' worth of return springs and contact, no friction.

The closed-form solve() in balance.py assumes taut lines. Here every line may go slack, stop or part, and the
pulley angles are found by minimising the stored energy (convex, tension-only springs).
Writes simulation.csv and motion.png.

    python simulate.py
"""

import csv

import numpy as np
from scipy.optimize import minimize

import balance as m

K_LINE = 6.0            # N/mm, tendon with sheath squash, from about 11.7 N over 2 mm
BAND = 0.4              # N, rubber strand pulling the carriage away from the hand
STOP_K = 200.0
PINS = m.PIN_TARGET
ROOM = 33.5             # mm from the straight-finger position to the rear lane end


def energy(q, u, hand, broken, seized):
    """q = carriage x, output pulley, input pulley (rad), assist and main travel at the finger."""
    x, o, i, a, b = q
    ends = [ROOM if broken[0] else a, ROOM if broken[1] else b]    # a broken link's drive half can still meet its lane end
    ext = np.array([u - x - m.R_IN * i, m.R_GROUND * i - x, x + m.R_ASSIST * o - ends[0], x - m.R_MAIN * o - ends[1]])
    jac = np.array([[-1, 0, -m.R_IN, 0, 0], [-1, 0, m.R_GROUND, 0, 0], [1, m.R_ASSIST, 0, -1, 0], [1, -m.R_MAIN, 0, 0, -1]])
    jac[2, 3] *= not broken[0]
    jac[3, 4] *= not broken[1]
    t = K_LINE * np.maximum(ext, 0)
    e = (t**2).sum() / (2 * K_LINE) - BAND * x
    g = jac.T @ t
    g[0] -= BAND
    for lo, hi, j in ((m.X_HOME, m.X_END, 0),):
        d = min(q[j] - lo, 0) + max(q[j] - hi, 0)
        e, g[j] = e + STOP_K * d * d / 2, g[j] + STOP_K * d
    for j, (pre, rate, touch, k) in ((3, hand[0]), (4, hand[1])):
        d, z = max(q[j] - touch, 0), min(q[j], 0)              # finger return spring, contact, straight stop
        e += pre * q[j] + rate * q[j]**2 / 2 + k * d * d / 2 + STOP_K * z * z / 2
        g[j] += pre + rate * q[j] + k * d + STOP_K * z
    e += 1e-7 * (o * o + i * i) / 2                            # a free pulley needs some reference
    g[1] += 1e-7 * o
    g[2] += 1e-7 * i
    if seized is not None:
        e, g[1] = e + 5e4 * (o - seized)**2 / 2, g[1] + 5e4 * (o - seized)
    return e, g, t


def sweep(hand, u_end, seize_at=None, pins=(PINS["assist"], PINS["main"]), n=121):
    """Drum travel in small steps. A pin breaks when its tendon passes the set pull. The hand side then drops to zero."""
    q, rows, broken, seized = np.zeros(5), [], [False, False], None
    scale = np.array([1, 0.1, 0.1, 1, 1.0])
    for u in np.linspace(0, u_end, n):
        if seize_at is not None and seized is None and u >= seize_at:
            seized = q[1]
        while True:
            def f(p):
                e, g, _ = energy(p * scale, u, hand, broken, seized)
                return e, g * scale
            q = minimize(f, q / scale, jac=True, method="BFGS", options=dict(gtol=1e-6, maxiter=3000)).x * scale
            t = energy(q, u, hand, broken, seized)[2]
            over = [j for j in (0, 1) if not broken[j] and t[2 + j] > pins[j]]
            if not over:
                break
            broken[max(over, key=lambda j: t[2 + j] / pins[j])] = True
        finger = [0.0 if broken[j] else t[2 + j] for j in (0, 1)]
        rows.append((u, *q, t[0], t[1], *finger, broken[0], broken[1]))
    return np.array(rows, float)


# return spring preload N, rate N/mm, travel at contact mm, contact stiffness N/mm : assist, then main
BOTTLE = ((0.6, 0.15, 4.2, 4.0), (0.8, 0.08, 11.0, 4.0))
CASES = {
    "Bottle, pulled on until a pin breaks": dict(hand=BOTTLE, u_end=26.0),
    "Knuckle stopped early": dict(hand=((0.6, 0.15, 1.5, 40.0), BOTTLE[1]), u_end=26.0),
    "Outer joints stopped early": dict(hand=(BOTTLE[0], (0.8, 0.08, 4.0, 40.0)), u_end=26.0),
    "Output pulley seized at 6 mm": dict(hand=BOTTLE, u_end=26.0, seize_at=6.0),
}


def main():
    out, rows = {}, []
    for name, case in CASES.items():
        r = sweep(**case)
        out[name] = r
        rows += [dict(case=name, **dict(zip(("drum_mm", "carriage_mm", "output_rad", "input_rad", "assist_mm", "main_mm",
                 "drum_N", "ground_N", "assist_at_hand_N", "main_at_hand_N", "assist_pin_broken", "main_pin_broken"), np.round(v, 4) + 0.0))) for v in r]
    with (m.HERE / "simulation.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    return out


def plot(out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 4, figsize=(14, 3.7), sharey=True)
    for ax, (name, r) in zip(axs, out.items()):
        for col, lab, c in ((6, "drum line", "#9ca3af"), (8, "assist at the finger", "#c2410c"), (9, "main at the finger", "#1d4ed8")):
            ax.plot(r[:, 0], r[:, col], color=c, lw=2, label=lab)
        ax.set_title(name, fontsize=11, loc="left")
        ax.set_xlabel("drum line travel, mm")
        ax.set_ylim(0, 16)
        ax.axhline(12, color="#6b7280", lw=0.8, ls=":")
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(alpha=0.25, lw=0.6)
    axs[0].set_ylabel("line pull, N")
    axs[0].text(0.3, 12.25, "12 N ceiling", fontsize=8, color="#6b7280")
    axs[0].legend(frameon=False, fontsize=9, loc="upper left", bbox_to_anchor=(0, 0.74))
    fig.tight_layout()
    fig.savefig(m.HERE / "motion.png", dpi=130)


if __name__ == "__main__":
    o = main()
    plot(o)
    for n, r in o.items():
        lit = (r[:, 8] > 0.7) & (r[:, 10:].sum(1) == 0)
        share = r[lit, 8] / r[lit, 8:10].sum(1)
        first = np.argmax(r[:, 10:].any(1)) if r[:, 10:].any() else None
        print(n, "| share while whole", share.min().round(3), share.max().round(3), "| most pull", r[:, 8].max().round(2), r[:, 9].max().round(2),
              "| drum", r[:, 6].max().round(2), "| first break at drum mm", None if first is None else r[first, 0].round(1), "| end", r[-1].round(2))
