# Revised right hand · 199 mm

Start with the [index test](../first_print/README.md). Leave all drives disconnected. The assisted bend has a **5 N provisional hand-end cap** and the desk drive can exceed it. Read the [load limits](../release_check/README.md) before pulling a cord. There is no approved load or powered build.

## What's in the hand

[Open the assembly](right_hand_14.step) at its relaxed curl. Coordinates are in mm. The STEP contains 74 rigid solids with the four spread screws backed out. The [parts list](parts.json) identifies all 93 installed pieces. It also gives the return transform from each STL's print bed to its installed position. The legacy frame ID `palm_10` is retained to track replacements. Its final shape and printable file are **palm_14**.

| Qty | Install | Files |
|---:|---|---|
| 14 | Three links per long finger, two on the thumb | [Links](plates/links.3mf) |
| 7 | Four bases, thumb base and carrier, clamp for four extra tubes | [Carriers](plates/carriers.3mf) |
| 1 | Open frame with thumb stop, eyelets and lock plates | [Corrected palm](plates/palm_14.3mf) |
| 1 | Small shaped support for the contact face | [Saddle](../pad/palm_core.3mf) |
| 51 | Fourteen hinge pins plus 37 other metal pieces or hardware envelopes | [Parts and transformations](parts.json) |
| 19 | Fourteen contact pads, four small fillers and the palm face | [Finger patterns](../contact_pads/README.md) and [palm pattern](../pad/README.md) |

If the three index links passed the separate trial without damage, use the [eleven remaining links](../delivery/plates/links.3mf) in place of the full link plate. Use the six-wall index base on the carrier plate either way. The [staged plate audit](../delivery/finish.json) includes the reused links.

The frame stays open under the removable glove. There is no external hard palm shell. The foam, cords, elastics and glove are separate operations. The STEP omits them. Pins, screws and nuts represent occupied space, without threads. Re-import returned all 74 solids. Maximum volume change was 0.0022 mm³, maximum centre change 0.00004 mm. [Round-trip report](step.json)

Using the slicer's PETG estimates less support and brim, the rigid printed parts weigh about **122 g**, including the 12 g palm support. The steel envelopes add about **9 g**. Allow for foam, film, tendons, elastics, the wrist fitting and any carried tube bundle separately. The ten motors stay on the desk.

## Assembly order for a prototype

1. Check [the wall and pin coupon](../first_print/README.md), then the complete index with both bend lines. Use 0.5 mm braid and **1.0 mm** elastic. Record the knot diameter and pull direction. Inspect after each step. The full hand is downstream of those checks.
2. Open the 0.4 mm Kobra X projects above in the slicer. Inspect support where it approaches every hole. [Channel audit](../channel_check/README.md) covers the three hand plates including the twenty extra support exclusions in the palm. Duplicating a support blocker by eye can change the result. Dry-thread each piece before pressing pins.
3. Prepare the [knuckle stops](../knuckles/README.md), [thumb seat](../thumb/README.md) and [distal guides](../distal/README.md). Seat the side pins and adjust play before fitting the long links. Leave each spread stop clear while checking empty-hand motion.
4. Fit the [returns](../returns/README.md). Route the main bend lines to their tip knots and the [four extra lines](../../assist/README.md) to the proximal pockets. Route the spread lines and thumb swing separately. The four split bend pulls give **ten commands, fourteen cords and nineteen hinges**. The tips follow their main lines passively.
5. Fit the saddle only after confirming the lines move freely. Tie it down, fit the windowed thumb and finger pads, and test bare before adding the [single white glove](../glove/README.md). Remove the glove if it pulls a finger off rest, enters a joint or changes the line-release test.
6. The load pose uses four **manual** spread locks and the opposed thumb seat. Never pull a spread line against a lock. The CAD free mode backs the screws out 2½ turns. For independent spread tests remove them and check clearance, per [the controller checklist](../control/README.md). The base can still swing under load if a screw slips. A simulated stand does not verify that fit.

[Port sample](bench/port_coupon.3mf), [adapter and caps](bench/heel_adapter.3mf) and [stand base](bench/stand_base.3mf) are separate. For the horizontal drive layout use the [slotted upright and combs](../wrist/README.md) and [final desk coordinates](../bench_fit/README.md). The earlier closed upright obstructs the assist tubes.

## What was checked

- [Kinematics](geometry.json) sampled 65 poses free and 17 with the locks seated. No rigid interference was found. At the seated nominal pose the little proximal link is 1.56 mm from the 65 mm cylinder.
- [Free](free_lines.json), [seated](seated_lines.json) and [loaded](loaded_lines.json) routes check 99 configurations × 14 lines. A winding-number test guards against a path that starts **inside** a solid. The subsequent surface test includes the cord radius and half the sampling pitch. A local correction of at most 0.161 mm lets the line follow a rounded mouth. This establishes an available path at the samples. Some lines just touch a guide. This gives no allowance for printing variation, drag, knot bulk, abrasion or tube bending.
- The nearest sampled cord pair has 0.776 mm between surfaces. The nearest loaded cord has 1.62 mm to the moving cylinder. These minima apply at sampled points. They do not cover deflection between poses.
- [Loaded replay](loaded.json) sampled 17 states of the [free hold](../study/README.md). The closest rigid piece came within 0.69 mm of the bottle. Modeled compliance let five pairs at the stops overlap, up to 0.197 mm³. Replaying the bends with rigid stops cleared them. The smallest predicted residual pad room is about 0.14 mm. The angles drifted as much as 11.35°. Verify the thin pads and stops physically.

## Regeneration

From `cad/personal`, run the modules with the project Python. The first two checks of the installed hardware use the current geometry in this folder and the revision files in its neighbours.

```sh
python -m hardware.grip.kit.assembly
python -m hardware.grip.kit.exact
python -m hardware.grip.kit.plates --prepare-only
python -m hardware.grip.kit.loaded
python -m hardware.grip.kit.routing
python -m pytest -q hardware/grip/kit
```

The assembly, loaded and routing checks write candidate reports under `out/grip/kit`. Compare against the checked-in reports before updating them. The plate module writes the installed manifest and individual STLs. To recreate slicer projects use `hardware.grip.kit.plates --reuse` and `hardware.grip.kit.extras` with the local slicer configuration, then repeat [the passage checks](../channel_check/README.md). Do not substitute parts from the older ten-line pack.
