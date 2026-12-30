# Can the hand hold a full water bottle?

**The current powered design has no demonstrated 500 mL grip.** All 44 desk trials failed with the proposed drive limits. A separate upright rig with ten independently weighted lines did better. It has no servo control or spread during the grip. The bottle starts inside the curled hand in all hold studies. No trial shows the hand acquiring, lifting, carrying and releasing a real bottle.

The [target](../target.json) is a 530 g filled bottle, 65 mm diameter, held by the body for 30 seconds. Its weight is 5.20 N. A separate double-load check asks for a factor of two. None of the proposed drive or passive configurations earns that margin. Do not substitute a nameplate stall torque for a grip rating.

## What differs between tests

| Model | How force reaches the hand | Result |
|---|---|---|
| [Joint studio](../sim/README.md) | Nineteen independent pose controls and a visual prop | Check shape and joint motion only |
| [Reference hold](hold.zip) | Five bend inputs at the old study forces, fixed side posture with compliance | 1.67 mm travel at friction 0.8. Exceeds the present line limits |
| [Limited desk drive](drives.json) | Five shared drives under the individual drum limits and a separate thumb torque estimate | 0 of 44 passed, even with ideal force limiting |
| [One weight for each paired drive](../paired_check/README.md) | 40:60 main and assist split, bounded drum pull and 4 N opposition | 2.95 mm travel at friction 1.2. Drops under linked limits. An optimistic 1.94 mm at friction 1.4 fails with more guide drag or a stronger glove web. |
| [Alternative pulleys](split.json) | Nine candidate splits between the main and knuckle lines | 3 of 27 ideal trials passed. 0 of 54 passed once pulley variations or release reserves were included |
| [Station with moving masses](hangers.json) | Ten passive masses, ten elastic lines, four spread locks and the thicker insert | The nominal case passed the local hold screen. It missed under lower friction, double mass and selected line errors |

Each row is a different physical question. The [desktop](../bench_fit/README.md) and [upright](../station/README.md) routes have different lengths, losses and fixtures. Never transfer a result or a set of pulls between them.

## Why the desk drive misses

The [reference](trials.json) used 8.75 N at each long-finger drum and 5.75 N on thumb bend. The nominal 1.5× input stage at 95.83% efficiency sends 60% of its output to the knuckle. That means **7.55 N to an assist with a provisional 5 N limit**, before allowing for a sticky pulley. The [line analysis](../release_check/README.md) puts a worst case near 9.4 N. More motor torque cannot solve that mismatch. The nominal run moved 1.56 mm along the bottle and 1.67 mm in total. Halving the time step changed total travel by less than 0.01 mm. At twice the mass it moved 7.98 mm. The zero-tension and smooth-contact controls both fell.

The limited runs impose **4.3, 4.2, 3.9, 3.6 and 3.6 N** ceilings for manual stopping in finger order from index to thumb. With the reserve for links, these become **2.6, 2.6, 2.4, 2.2 and 3.6 N**. Both cases include the revised thumb return, the separate 4 N opposition estimate, and the losses for one desk route. These are mathematical ceilings. The PWM motors have no built-in measurement of line tension. The ratio sweep found a best travel of 2.98 mm under the manual ceilings and 9.04 mm with link allowance. The current dry controller also counts time spent closing against the 30-second limit away from rest.

## What the thicker palm support changes

The [optional PETG insert](saddle/palm_core_plus.3mf) moves the same 2 mm foam face 1.6 mm toward the object. It fits in place of the [original](../pad/palm_core.3mf). Keep the same tie points, wrist ports, finger shapes and [cut pattern](../pad/pattern/palm_face_letter.pdf). The foam STL describes the installed envelope. Cut the foam from sheet. The STEP and 3MF contain the core. The [slice](saddle/slice.json) is 22.72 g including support. [Geometry checks](saddle/geometry.json) sampled 65 unlocked and 17 locked poses.

1. [Vertical study](vertical.json) uses separately set weights, subtracts the horizontal tube turn and applies the upright tube and wheel losses once. The first fixture schedule left substantial weight on the shelf. The model approximated constant wrist pulls.
2. [Insert sweep](saddle/trials.json) tests a fitted pull distribution across friction, foam, timing and bottle variation. The 625 g thumb value belongs to an earlier return law and is excluded from the current station procedure.
3. [Revised thumb](retuned.json) tests 1.2 N per elastic strand and the lower opposition mass with a range of web resistance. At friction 1.2 and assumed 5 N mm web resistance the thicker insert reduced travel from 2.27 to 1.10 mm. At friction 0.8 it moved 3.70 mm. Starting pre-seated bypasses the effort of reaching the thumb stop.
4. [Moving weights](hangers.py) removes all actuators. Each real-valued mass moves on its own vertical slide. A tension-only spring combines the estimated stretch of the PE braid and the compression of the PTFE tube. A friction force on each slide approximates guide and wheel losses. The weights have 15 mm clearance over their boards at the reference pose. Temporary supports withdraw under the preloaded weights, then the shelf descends in ten increments. Positions and velocities carry into a model with **no supporting plane, position servo or weld**.
5. [Solid replay](hanger_replay.json) checks 17 moments in each of four holds. At nominal friction, the nearest rigid part stayed about 0.86 mm from the bottle and the least modeled foam reserve was 0.26 mm. Small overlaps at the loaded locks are retained. Under adverse drag the middle finger tip crossed its extension stop by about 0.0033°. The [independent joint scan](limits.json) puts the overlap below 0.001 mm³ at the actual −1° stop. The [older near-stop cases](saddle/replay.json) show the same sensitivity. Printed clearances and wear are unresolved.

### Moving-mass results

The [review](HANGER_AUDIT.md) identified slow changes caused by the contact solver and loss of guide friction. The revised [70 runs](hangers.json) compare firmer slider friction with a second, lower-pull model that reduces each weight by its route loss and removes the corresponding friction term. Every pair must pass both screens. Both models include thumb pin drag. The test also varies initial placement. The palm stays fixed and the lever arms are still linearized at the starting pose. The nominal joint changes reach about 12°, so this remains an approximation.

| Independent weights | Firmer friction | Reduced pull | What changed |
|---|---:|---:|---|
| Nominal dry assumption, friction 1.2 | 1.09 mm | 1.10 mm | Shelf withdrawal accounts for 0.81–0.83 mm |
| Friction 1.0 | 1.33 mm | 1.44 mm | Less margin |
| Friction 0.8 | 2.72 mm | 3.71 mm | Fails |
| Middle assist 1 mm short | 1.05 mm | 1.08 mm | Fails the line limit at about 5.64 N |

The original insert, double mass, starting 1 mm away from the palm and a stiffer glove at friction 1.0 each fail the paired screen. Of 35 paired scenarios, 24 passed this **upright-only** calculation. At the higher solver ratio the nominal reduced-pull result falls to 0.84 mm. The exact 30 s drift is solver sensitive and cannot predict real material creep. `seating_mm` measures motion before the shelf starts moving. `transfer_peak_mm` measures through shelf withdrawal. `free_drift_mm` is displacement from the end of transfer. The last two values are distances with different origins and cannot be added directly.

The hanging masses in the data files are model inputs. **Only the [empty-bottle checks](../station/README.md) have instructions for the combined station.** Passing those checks cannot authorise a full bottle. Tension transients, grip friction and thumb return must be measured independently. Friction 1.2 is a sensitivity assumption for dry rubber on the actual label. No particular glove has been measured. Condensation, bottle wall collapse, moving water, swinging weights, line wear and any arm motion remain unverified. A hand that holds a pre-positioned rigid cylinder may still fail on a real bottle.

## How to interpret the files

The [static balance](balance.json) uses 32 contact directions per patch, six object equilibrium equations, 14 bend equations and five bounded side reactions. Feasibility at a fixed pose alone cannot predict sliding. The dynamic model has 19 hinges, 15 compliant pad coordinates with sampled surface patches and a free cylinder. The four long fingers stay locked against spread. Forces, elasticity and contact points are local approximations. Friction slip depends on the solver as well as on materials. See the MuJoCo documentation on [slip](https://mujoco.readthedocs.io/en/stable/modeling.html#preventing-slip) and [tendon springs](https://mujoco.readthedocs.io/en/latest/XMLreference.html#tendon-fixed).

The screen requires 30 s unsupported, at most 2 mm centre travel, at most 5° tilt, negligible support at transfer, no more than 5 N on a fingertip, no pad past its fitted compression range, and seat moments within the provisional bounds. Upright cases add a positive conservative clearance from the 3 mm catch. The moving-mass check also reports slack, bottoming and excessive line tension separately. The contact model samples the transient and the slower hold at different intervals. A real load cell may find higher peaks.

## Reproduce headlessly

From `cad/personal`, using the project environment. No graphical viewer or hardware connection is needed. Use the checked-in geometries unless doing a full rebuild. The optional insert CAD and slice require the parts cache and Anycubic Slicer Next.

```sh
python -m hardware.grip.verify study
python -m hardware.grip.study.statics
python -m hardware.grip.study.run
python -m hardware.grip.study.vertical
python -m hardware.grip.study.saddle --cad --slice --sweep --replay
python -m hardware.grip.study.drives
python -m hardware.grip.study.split
python -m hardware.grip.study.retuned
python -m hardware.grip.study.hangers
python -m hardware.grip.study.hangers --replay
python -m hardware.grip.study.limits
```

For the portable free-body model, load `hold.xml` and the assets from [hold.zip](hold.zip) together, then reset to keyframe 0. This is the high-force reference at the instant of shelf removal. Its controls are unsuitable for hardware.
