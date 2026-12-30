# What changed in the cost estimate

[New budget and decision](README.md) · [Audit of every existing purchase row](audit.csv) · [Proposed line geometry](motion.csv)

## Where the original money went

The earlier figure priced one version of a laboratory test rig with a custom power-distribution design. The fabrication and remaining-component figures were allowances. No quote or successful powered build exists. The table reproduces the earlier calculation so the savings are traceable.

| Original scope | Included | USD |
|---|---|---:|
| Covered hand and wrist | [Amazon list](../README.md), groups A, H and G, including the index parts once | 112.88 |
| Ten [STS3215-C001](https://www.amazon.com/dp/B0HN3T7SSZ) | Five $47.99 pairs. [Seeed](https://www.seeedstudio.com/STS3215-19kg-cm-7-4V-Serial-Servo-p-6338.html) at $20 each would save $39.95 | 239.95 |
| Power and data | Two [Pololu regulators](https://www.pololu.com/product/5673) at $69.95, [12 V supply](https://meanwellpowerstore.com/product/gst220a12-r7b/) $98.90, [cord](https://www.jameco.com/z/GST220A12-R7B-MEAN-WELL-180W-12V-15A-3-Wire-AC-DC-High-Reliability-Industrial-Desktop-Power-Adapter-DIN4-Plug-Level-VI_2226476.html) $6.95, [USB isolator](https://www.adafruit.com/product/2107) $34.95 and [adapter](https://www.amazon.com/dp/B0CJ6TP3TP) $12.99 | 293.69 |
| Protection board | Approx. $73.64 for the key parts below, $70–140 for the remainder, $50–150 for fabrication, wiring and enclosure. Regulators counted above | 193.64–363.64 |
| Desk fixture and transmission | Groups B and R minus the $6.79 drill, or $171.46 in priced packs. Allowances for shelf and spacers $45–115, magnets $20–45, springs $15–40 and feet $5–15 | 256.46–386.46 |
| **Earlier estimate** | No tools, paid assembly, shipping, tax, V2 arm or optional experiments | **1,096.62–1,396.62** |
| **Same reference excluding filament** | Remove two $12.33 spools | **1,071.96–1,371.96** |

The old list is a catalog of separate experiments. The single-servo sample, one/two-channel panel, alternate supply, optional relief bar, check cords and stiff sleeves do not all belong on one order. The [decision table](audit.csv) covers all 92 shopping entries including references to the 86 [mechanical rows](../../hardware/bom.csv), plus all 45 grouped circuit entries. The pack prices on those rows are historical and should never be summed as a single order.

### Why 321 parts?

The [netlist](../../hardware/distribution/netlist.csv) and [grouped BOM](../../hardware/distribution/bom.csv) count individual component placements. Of the 321 placements, 149 are resistors and 80 are capacitors. The [circuit generator](../../hardware/distribution/circuit.py) repeats this layout for ten powerful smart drives.

| Function | Placements |
|---|---:|
| Input, stop, restart relay and shared logic | 21 |
| Two regulator banks with voltage monitoring and enable control | 2 × 15 |
| Individual electronic switch, filtering and current-setting parts | 10 × 11 |
| Individual voltage checks | 10 × 6 |
| Braking-energy clamps | 10 × 7 |
| Branch fuse, signal resistor and servo socket | 10 × 3 |
| **Total** | **321** |

The earlier $73.64 baseline covered 22 [monitors](https://www.digikey.com/en/products/detail/texas-instruments/TPS3700DDCR/3137548), 10 [electronic fuses](https://www.ti.com/product/TPS25947), the [switch](https://www.digikey.com/en/products/detail/nkk-switches/S1A/1049381), [relay](https://www.digikey.com/en/products/detail/omron-electronics-inc-emc-div/G2R-1A-E-DC12/368726) and [jack](https://www.digikey.com/en/products/detail/kycon-inc/KPJX-4S/9990087). The custom design attempted to monitor each output and absorb braking energy when reverse current was blocked. It remains [on hold](../../hardware/distribution/README.md). No such board is in the budget proposal.

The simpler design loses individual electronic trip circuits, voltage monitors, braking clamps, USB isolation and a hardwired restart latch. It relies on a lower-energy drive system, supervised operation, guarded mechanisms, measured limits, accessible removal of power and deliberate re-enable. Fuses protect leads from certain faults. They do not establish safe pulling force. If bench tests require a latch, additional regulator, braking protection or a different supply, reprice before expanding to ten motors.

## Removing the custom metalwork

The original [fixture](../../hardware/layout/README.md) sets its drive exits 57 mm above a 400 × 820 mm board. A 372 × 282 × 4 mm metal shelf stands on nine matched 42.3 mm spacers to lift the spring and magnetic release mechanisms into that line. It solves alignment on this particular test bench. The hand does not depend on the shelf.

The alternative uses one plane, an offcut clamped to the desk, printed motor cradles, protected straight pulls and a matching wrist height. The long motor axes run along the lines with the output shafts facing up. The 36 mm pitch refers to **tendon tangents**. Shaft positions must be offset for the drum radii. Reuse the supplied servo arms only after measuring the actual spline, center screw engagement, horn runout and wall thickness. This requires a new mount, shims or a lowered wrist support, and new spool CAD. None of the original STS drive STLs fits by implication.

**The biggest remaining cost risk is the release mechanism.** The original [126 mm magnetic release](../../hardware/release/README.md) and [117 mm spread unit](../../hardware/splay/README.md) cannot fit end-to-end in the proposed 180 mm straight run. The $8–20 allowance is for trying shorter, replaceable break links inside a guard and compact preloaded elastic inserts on the four spread lines. Both need a working sample. The proposed test must also demonstrate deliberate slackening of all ten lines without reaching into the mechanism. Do not count the glove, line knots or assumed material strength as overload protection.

For each channel, test several links with a calibrated gauge on an isolated fixture, including slack, full stroke, cycling and changing pull rate. The provisional lower threshold is 1.25 times the expected working pull. The ceiling is the lower of 12 N and half the weakest measured load. This is a rejection rule for component tests. It never overrides the lower [unpowered hand limits](../../hardware/START.md). For the worst middle pull the nominal full-wrap window is only **10.97–12 N** even before applying the weakest-part limit. Inconsistent links, too much compliance, a snagging glove or a jam that leaves the finger loaded reject the design. Retain the existing unpowered rig or redesign before buying ten sets.

## Mechanical screen

[Calculation](motion.py) · [Thirty channel results](motion.csv) · [Reference assumptions](../../hardware/layout/budget.json)

Keep the original hand-side force, turns, geometry, slack, play, free path and material assumptions. Reorder the ten desk exits by wrist side. Put the index and middle curls closest to their respective wrist columns to reduce friction. Shift each 2 mm OD tube smoothly over 300 mm using the cubic fraction 3t² − 2t³. Keep 18 and 25 mm straight tails and 8 and 17.5 mm seated ends. The combined calculated length is 3.816 m. The tightest nominal bend radius is 108.5 mm. Sampled three-dimensional distances, with a conservative step deduction, leave at least 1.27 mm between tube surfaces on this path. This checks centerlines only. Fastener and guide clearance and tube buckling are still open. It applies to the short fixed desk setup only.

Line demand uses the same exponential friction model as the [original study](../../hardware/layout/budget.py). Charge full desk tension to all braid stretch and sleeve compression. Retain the reference 7.1 N preload, 0.3678 N/mm rate and at least 1.5 mm spring take-up on the four spread channels. A plain relaxed elastic loop will not reproduce this behavior. Add 0.5 mm for movement of the new link. Check the mechanism again with measured values.

For both PWM sizes assume 150° of actual positional sweep, discard 4° at each end, subtract 0.15 mm from pitch radius for take-up and allow 0.5 mm for seating. Require **at least 1 mm left**. Use radius plus 0.15 mm to screen torque. The two-radius plan gives the long curls leverage for travel while retaining finer control on the small strokes.

| Case | Middle curl at desk | Travel needed | Travel left with 14 mm drum | Lines outside travel or release limits |
|---|---:|---:|---:|---:|
| Nominal | 7.04 N | 30.91 mm | 2.91 mm | 0 of 10 |
| Full wrap, same friction | 8.78 N | 31.52 mm | 2.30 mm | 0 of 10 |
| Higher friction, added load, softer transmission | 15.78 N | 38.47 mm | −4.64 mm | 8 of 10 |

- The former 7.9 mm drum only takes up 24.82 mm at 180°. A 12.5 mm trial radius at 160° leaves 0.74 mm in the middle full-wrap case. The proposed **14 mm** gives 33.83 mm usable. Minimum measured sweep is about **145°** on the long motor and **140°** on the small **5 mm** drum. A 120° sample fails. Test actual units well clear of their hard stops. [TowerPro](https://towerpro.com.tw/product/mg996r/) distinguishes travel variants.
- A high calculated demand of 1.27 kgf·cm for the long servo and 0.40 kgf·cm for a short servo is about 14% and 20% of their respective 4.8 V headline figures. These figures are not continuous ratings, validated grip limits or expected motor current. Theoretical torque also implies far more pull than the proposed release ceiling.
- For a feedback alternative, 7.2 mm radius and 280° sweep would give 32.97 mm after allowances. The full-wrap middle curl needs 0.658 kgf·cm including radius tolerance, about 101% of the [SCS0009 rating at 4.8 V](https://files.seeedstudio.com/products/Feetech/SCS0009-Specifications.pdf) and 88% at 6 V. The [SC09 rating at 6 V](https://www.waveshare.com/product/robotics/sc09-servo.htm) leaves about 6% margin. Those are different products. Cost and thermal margin both favor testing the mixed PWM set first.
- The original full-wrap middle calculation is 10.28 N, requiring a release above 12.85 N. Its hold remains in effect. The proposed route reduces the modeled pull by shortening and straightening the external path. No measurements, glove loads, contact, arm motion, cable wear, synchronized power test or motor heating are represented here.

## Reproduce

From the repository root, with the personal CAD Python environment installed, run the checks below. The budget builder reads local snapshots only. Run it without `--check` after updating [price inputs](parts.csv). Catalog references in that file are line numbers in [shopping.csv](../shopping.csv), counting the header. The generated [estimate](estimate.csv) resolves them to full URLs and extended prices.

```sh
.venv/bin/python cad/personal/shopping/build.py --check
.venv/bin/python cad/personal/shopping/budget/build.py --check
(cd cad/personal && ../../.venv/bin/python -m hardware.verify --tests)
```

A pass confirms the files and calculations agree. It does not qualify the motors, wiring or hardware.
