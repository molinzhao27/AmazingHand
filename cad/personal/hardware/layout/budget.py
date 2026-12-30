"""End-to-end desk sizing for the as-routed ten lines. No device access.

Internal tendon equilibrium and bench friction are separate estimates. For the
mechanical screen, conservatively combine the largest values on the path.
All lengths mm and forces N. Do not copy these values into a controller.
"""

from math import pi, radians, exp, expm1
import csv
from . import paths as P
from ..frames import write
from ..transmission import budget as transmission
from ..release import release as release_cad
from ..splay import module as spring_cad

LAYOUT = P.read("layout/layout.json")
MOTION = P.read("assembly/interference.json")
DYN = P.read("dynamics/trajectory.json")
TAUT = P.read("wear/travel.json")["lines"]
POSTURES = P.read("assembly/postures.json")
RETURNS = P.read("splay/geometry.json")
# Spread force also depends on gravity and return bias, measured values absent.
# Flexor forces use the forward simulation transient peak or static fist
# requirement, whichever is greater. No object load or glove drag.
ASSUME = {
    "nominal": dict(
        mu=0.12,
        EA_N=8000.0,
        PTFE_MPa=600.0,
        digit_turn_fraction=0.5,
        added_N=0.0,
        edge=False,
    ),
    "full_wrap": dict(
        mu=0.12, EA_N=8000.0, PTFE_MPa=600.0, digit_turn_fraction=1.0,
        added_N=0.0, edge=False,
    ),
    "adverse": dict(
        mu=0.21,
        EA_N=3000.0,
        PTFE_MPa=400.0,
        digit_turn_fraction=1.0,
        added_N=1.0,
        edge=True,
    ),
}
OVER_WORK = 1.25
# A rejection threshold for component trials. This is not a force rating.
MAX_RELEASE = 12.0
PLAY = 0.30
MARGIN = 1.0
SLACK = 1.5
SPRING_GAP = 1.5
AREA = pi * (2.0**2 - 1.0**2) / 4
WINDOWS = P.read("layout/windows.json")


def mean_factor(w):
    return -expm1(-w) / w if abs(w) > 1e-9 else 1.0


def finger_force(name, edge):
    # Same return assumptions as splay/settings.py, with the maximum side
    # torque from a 10 N bend also acting against us in the adverse case.
    g = RETURNS[name]
    strain = 0.50
    tension = 2.75 * (
        1 + (1 + strain) * g["cord_stretch_mm"] / (strain * g["cord_free_mm"])
    )
    side = (g["gravity_Nmm"] + g["curl_Nmm"]) if edge else 0.0
    return (tension * g["cord_arm_mm"][1] + side) / g["side_arm_mm"][1]


def analyze(c, mu, EA_N, PTFE_MPa, digit_turn_fraction, added_N, edge):
    n, k = c.split("_")
    port = P.rack["ports"][c]
    tube = LAYOUT["lines"][c]
    r = port["radius"]
    start, end = MOTION["range_relative_rest_mm"][c]
    line = TAUT[c]
    # The pull through the first joint already sees all previous turns.
    # The distal tension sees the full set. Use half the extra wrap for
    # distributed joint work and separately screen full wrap at the same mu.
    first = line["max_upstream_deg"][0]
    hand_turn = first + digit_turn_fraction * (line["max_turn_deg"] - first)
    sleeve = tube["sheath_mm"]
    inside = max(o["free_path_mm"][c] for o in POSTURES.values())
    delta = mu * radians(tube["turn_deg"])
    turn = delta + mu * radians(hand_turn)
    geometric = line["stroke_mm"]
    spring = 0.0
    if c in P.splay:
        geometric = max(geometric, RETURNS[n]["stroke_mm"])
        force = finger_force(n, edge)
    else:
        force = max(DYN["peak_line_N"][c], transmission.LOADS.get(c, [0, 0])[1])
    required = (force + added_N) * exp(turn)
    desk = required
    if c in P.splay:
        preload = P.tensioner["limits"]["preload_wheel_home"]["nominal_N"]
        rate = P.tensioner["spring"]["rate"]
        desk = max(required, preload + SPRING_GAP * rate)
        spring = (desk - preload) / rate
    # Use the whole free run for a conservative line extension allowance,
    # including the replaced portions inside the shuttles and spring.
    bare = P.y1
    stretch = desk * (bare + inside + sleeve * mean_factor(delta)) / EA_N
    shortening = desk * mean_factor(delta) * sleeve / (AREA * PTFE_MPa)
    # Also check a conservative bound without assuming uniform curvature.
    rigid_bound = desk * sleeve / (AREA * PTFE_MPa)
    full_line = desk * (bare + inside + sleeve) / EA_N
    slack = SLACK if c in P.splay else MARGIN
    total = geometric + stretch + shortening + spring + PLAY + slack
    bound = geometric + full_line + rigid_bound + spring + PLAY + slack
    half_window = WINDOWS["half_turn_counts"][k]
    sweep = 2 * half_window * 2 * pi / transmission.COUNTS
    motor = r * min(sweep, radians(transmission.MAX_TURN))
    needed = desk * OVER_WORK
    travel = motor - bound
    release_slack = P.release["travel"]["useful"] - (bound - spring)
    spring_left = spring_cad.STROKE - 2 - bound if c in P.splay else None
    rejected = []
    if travel < 0:
        rejected.append("drum travel")
    if release_slack < 0:
        rejected.append("coupler travel")
    if spring_left is not None and spring_left < 2:
        rejected.append("drawbar travel")
    if needed > MAX_RELEASE:
        rejected.append("release window")
    return dict(
        geometric_mm=geometric,
        center_guide_mm=end-start,
        taut_mm=line["stroke_mm"],
        hand_turn_deg=hand_turn,
        sleeve_turn_deg=tube["turn_deg"],
        hand_N=force + added_N,
        required_N=required,
        desk_N=desk,
        line_mm=stretch,
        sheath_compression_mm=shortening,
        series_mm=spring,
        slack_mm=slack,
        play_mm=PLAY,
        total_mm=total,
        upper_mm=bound,
        half_window_counts=half_window,
        drum_capacity_mm=motor,
        drum_left_mm=travel,
        coupler_left_mm=release_slack,
        drawbar_left_mm=spring_left,
        minimum_test_trip_N=needed,
        maximum_work_N=MAX_RELEASE / OVER_WORK,
        issues=rejected,
    )


def cuts(c):
    n, k = c.split("_")
    release_y = P.y_release + release_cad.Y_REST
    # The hand is placed in the longest routed pose of this channel at setup.
    # The 0 mark leaves 5 mm of additional release travel in the enclosure.
    hf = release_y + release_cad.HAND_PIN0 + release_cad.PIN_SLOT / 2
    front = P.y_release + P.release["sheath_seat"]["stop_y"]["hand"]
    wire = LAYOUT["lines"][c]["sheath_mm"]
    palm = max(o["free_path_mm"][c] for o in POSTURES.values())
    reach = front - hf + wire + abs(P.wrist["ports"]["sheath_stop_y"]) + palm
    rear = release_y - release_cad.DRIVE_PIN0 - release_cad.PIN_SLOT / 2
    # Gross lengths for first cuts only. Add working tails on BOTH ends.
    # Actual stopper shape, wraps, stretch and friction must be measured.
    tails = 160.0
    if c in P.splay:
        second = rear - (P.y_spring - 2 - spring_cad.PINCH[1])
        first = (
            P.y_spring
            - 2
            - spring_cad.CAGE
            - spring_cad.SHOULDER
            - spring_cad.TAIL
            + spring_cad.PINCH[1]
        )
    else:
        second = None
        first = rear

    def rough(mm):
        return 10 * int((mm + tails + 9.99) // 10)

    return dict(
        sheath_mm=round(wire, 1),
        hand_braid_mm=rough(reach),
        drive_braid_mm=rough(first),
        series_braid_mm=rough(second) if second is not None else 0,
    )


def main():
    assert P.report()["lines"] == LAYOUT["lines"]
    out = {
        "scope": "Dimensioning scenarios, no contact or glove, no measured material or limits.",
        "assumptions": ASSUME,
        "channels": {},
    }
    for name, params in ASSUME.items():
        print(name)
        rows = out["channels"][name] = {}
        for c in P.keys:
            r = analyze(c, **params)
            rows[c] = {
                k: round(v, 4) if isinstance(v, float) else v for k, v in r.items()
            }
            print(
                f"{c:13} {r['desk_N']:5.2f} N {r['upper_mm']:5.2f} mm, left {r['drum_left_mm']:5.2f}, {r['issues']}"
            )
    out["first_cuts"] = {c: cuts(c) for c in P.keys}
    with (P.HERE / "lines.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            [
                "id",
                "channel",
                "wrist_x",
                "wrist_z",
                "sheath_mm",
                "hand_braid_rough_mm",
                "drive_braid_rough_mm",
                "spring_braid_rough_mm",
                "mu_012_drive_N",
                "estimated_mm",
                "upper_mm",
                "remaining_mm",
                "nominal_issues",
                "full_wrap_issues",
                "adverse_issues",
            ]
        )
        for i, c in enumerate(P.keys):
            cuts_mm = out["first_cuts"][c]
            r = out["channels"]["nominal"][c]
            w.writerow(
                [
                    i + 1,
                    c,
                    *P.hand["wrist_ports_xz_mm"][c],
                    *cuts_mm.values(),
                    r["desk_N"],
                    r["total_mm"],
                    r["upper_mm"],
                    r["drum_left_mm"],
                    " & ".join(r["issues"]),
                    " & ".join(out["channels"]["full_wrap"][c]["issues"]),
                    " & ".join(out["channels"]["adverse"][c]["issues"]),
                ]
            )
    write(P.HERE / "budget.json", out)


if __name__ == "__main__":
    main()
