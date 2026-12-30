# Earlier Talon study with five pairs of palm servos

For the 199 mm version with an open palm, see the [personal hand](../cad/personal/README.md) and [removable adapter](../cad/personal/wrist/README.md). The dimensions, loads, pads and firmware settings below apply only to the earlier servo hand.

Feasibility study for the five-digit right hand. No adapter CAD or hardware qualification yet.

Keep Talon's pitch and roll, remove the J6 hook drive and claw, and replace the standalone hand's powered wrist and forearm with a short removable palm mount. This loses independent sideways wrist bend. Keep a desktop stand with the same mount for testing. The current hand scene weighs 979 g including its forearm. The r_wrist_interface subtree alone weighs 467 g. Weigh the wired assembly before finalizing the arm.

## What the arm needs to hold

Run `python Demo/AHSimulation/talon_load.py /path/to/deskarm/talon/sim/deskarm.xml` with MuJoCo and NumPy. The script loads both production scenes. It subtracts the original 188.63 g hand and hook from Talon's gravity torques, budgets 80 g at 60 mm for the retained J5 motor and support, then adds a 500 g hand including adapter at 190 mm from pitch and a possible 100 g object another 100 mm out. All three distances and masses are design assumptions. The load sits on the roll axis. The heavier elbow column adds 98.5 g at J3 for a 143.5 g motor replacing 45 g. No allowance for new brackets.

| Pose and load | Shoulder N·m | With heavier elbow | Elbow N·m | Pitch N·m |
|---|---:|---:|---:|---:|
| Current model limits | 2.10 | — | 1.65 | 0.92 |
| Horizontal, wrist at 463 mm, empty hand | 4.74 | 4.94 | 2.89 | 0.99 |
| Horizontal, plus 100 g | 5.48 | 5.68 | 3.43 | 1.27 |
| Same, hand and object 40 mm closer | 5.25 | 5.44 | 3.19 | 1.03 |
| Wrist down at 258 mm, plus 100 g | 2.16 | 2.16 | 2.12 | ~0 |

These are static poses without contact. The last row assumes perfect alignment. Check actual desk clearance, off-axis roll, cable drag, acceleration, thermal limits, desk clamp and link deflection separately. No grasp capacity is implied. The [HX-65HM](https://www.hiwonder.com/products/hx-65hm) rating of 50 kgf·cm at 12.6 V converts to 4.90 N·m. Two of them still leave essentially no shoulder margin on an empty horizontal reach. For that reach, investigate counterbalance or reduction at the shoulder, plus pitch capacity. Start testing vertically near the base with a supported dummy load. Keep a restricted workspace until the real assembly is characterized.

## Mechanical changes

- Reuse the four palm leg locations on a new adapter. The current 61 × 18 mm pattern takes 2.5 × 6 thermoplastic screws. Preserve these initially. Redesign the arm side around a keyed seat, four M3 × 10 button heads and captive nuts. With 2.4 mm nuts and 0.5 mm washers, target about 6 mm of clamped plastic for one millimetre of protrusion. Verify tool access and clearance through roll. Never enlarge the motor horn threads.
- Talon's specified kit leaves 12 M3 × 10 and 8 M3 × 25 after the optional pod. Check actual contents. Reserve M2 × 6 low heads for compatible discs or shallow covers. Existing finger ball studs use M2 × 10. Keep the 2.5 × 16 shell fasteners until the narrow ribs are redesigned.
- For four long fingers including pinky, reserve hardened smooth Ø2 mm dowels in lengths 8/10/12/16 mm, counts 8/4/12/4 respectively, plus thumb hardware separately. Threads wear the bores and screw heads consume the 0.25 mm running gaps. Retain ball joints, M2 rods and bushings. See the [finger BOM](../cad/five_finger/ultimate_finger/README.md).
- Preserve thumb travel when shortening the heel. The slim mount already restricts thumb flexion. Test opposition against index and middle before styling the palm. Keep the current command envelope until collision checks are regenerated.

## First functional print

1. Print one PLA index mechanism on its side, pin axes vertical, 0.12–0.16 mm layers, solid thin links. Gauge the 1.95 mm press and 2.15 mm running bores in the same orientation. Check free movement before powering. Strengthen the Link and P1 fork if the load test requires it.
2. Use PETG for the mount and cable restraints, PLA for the rigid plate and back. Test nut retention and creep under sustained load. Use [single-material TPU 95A](https://help.anycubic.com/zh/fdm-3d-printer/anycubic-kobra-x/tpu-printing-guide) on the external holder for separate thin ribbed pads. Try hollow relief behind the pad to recover compliance lost from 82A. Skip the old PLA/95A switch plate.
3. The [setup script](../PythonExample/AmazingHand_Demo_5F.py) defaults to PA-CF. Select `--cores pla` (580) or `--cores petg` (460) for the four long fingers. These estimates only cover loaded flexion through +45° in the linkage model. Restrict loaded travel before testing. Verify limits by readback. Use a separate regulated 6 V hand supply and Feetech controller, independent of Hiwonder's arm bus. See the [SCS0009 specification](https://www.feetechrc.com/Data/feetechrc/upload/file/20201231/6374501159851026569964966.pdf).
4. Measure fingertip force and inspect pin bores after repeated closures. Then test a thumb/index pinch, weigh the full assembly and locate its balance point. Update the load cases before selecting arm motors.
