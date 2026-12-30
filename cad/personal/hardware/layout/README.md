# Ten lines on the test bench

The [assembled 3D view](ten_line_bench.glb) shows a **stationary, unpowered test stand**. All ten motors stay at the motor end of the board. Five lines bend the digits. Four more spread individual fingers. The last swings the thumb. The hand has the same ports if the lines ultimately take a different route. Recalculate the losses for that route.

![Board with motor racks, releases, high guides and right hand](../renders/rig.png)

## Start with one lane

1. Check the [index trial](../trials/README.md) by hand. Test the cord returns, the bare hand and then the glove. Log the pull at the finger.
2. Test [one sheath](../sheaths/README.md) and [one pair of rounded guides](../wear/README.md). Measure friction and shortening in the actual path. A bowed line can take more travel on the return stroke.
3. Try one [empty housing on the removable riser](../lane/README.md) before buying motors. It uses two existing holes and lets you compare index and middle through the real hand. Remove the riser before fitting the shelf.
4. Use the [dummy shaft](../drum_test/README.md) to check a spool through its full sweep by hand. Fit the [release](../release/README.md) and verify separation, travel and reset in an enclosed fixture, including with the drive line slack. Test one [spread module](../splay/README.md) with an actual spring before repeating it four times.
5. Check [assembly clearance and access](../desk_fit/README.md). Keep the drives unplugged for mechanical fitting. The [optional bar](../relief/README.md) moves the couplers together. Neither it nor the magnets substitute for an emergency stop. Keep the board clamped. Keep people clear of the line of pull and of the moving links.

## Shop dimensions

All dimensions below are in mm. [Board DXF](board.dxf) · [shelf DXF](shelf.dxf) · [62 drill locations](holes.csv) · [supports STEP](bench_supports.step) · [parts list](../bom.csv)

Read `from_left_mm` and `from_motor_end_mm` from the **individual blank** looking down, motors nearest you. The other two columns use the global rack origin. Board top is Z0. X runs to the right, Y toward the fingers. Check blank dimensions and pillar spacing on both drawings before drilling.

| Item | Position and fasteners |
|---|---|
| 400 × 820 × 12 board | X ±200, Y −55 to 765. The wrist is at Y675. Allow room beyond the end for the open hand and for travel. |
| Six adhesive feet | Ø26 × 15 at X ±150, Y −30, 355 and 740. Confirm screw clearance under the board. |
| Rack, two guides and stand | 8 + 4 + 4 M4 × 25 through the board. Install inside rack feet before the tray. |
| 372 × 282 × 4 aluminium shelf | X ±186, Y52 to 334, on nine Ø10 spacers, bore 4.5, length **42.3**. Use nine M4 × 65 with washer and nut below. The optional bar replaces four of those screws with M4 × 70. No full-size washer in the rail head pockets. |
| Ten release modules | Y194 to 320, line at Z57. Use two open-bore printed seats per unit to trap both lid nuts. Secure the lower nuts while the shelf is still off. |
| Four spread modules | Front datum Y170. Put a 0.10 shim under each. Leave the 10 mm between the spring plug and release bare. Use a short 2.5 mm L key at the jacks. |
| Two tube guides | Rear Y450 and front Y544. The [route table](layout.json) gives every bore centre and the correct wrist port. |

**Print order** follows the bench tests. The [plates](plates/) include the dummy servo, wear pair, sheath test, two guides, a spring module and a complete release. The `first_shuttles` plate is a fit trial, already included in `one_release`. The four `*_check_cord` projects are optional replacement finger parts. Print a stand and wrist fitting from the [hand plates](../printing/plates/). Use [rack plates 1 through 4](../desk/plates/) only after fitting the first cell. The optional bar requires ten [substitute lids](../relief/plates/) in place of ordinary ones.

## Threading

Label both ends using [lines.csv](lines.csv). Lines 1–5 are bend, 6–9 are long-finger spread, 10 is thumb opposition. Use the matched port even when a nearer one looks easier. The crossed pairs separate in height. The model leaves at least 1.50 mm between the 2 mm tubes and has a minimum centreline bend radius of 70.5 mm. Movement, tube stiffness and print tolerance can change both.

- Cut 10 PTFE tubes, 2 OD × 1 ID, to a **combined 3935.7 mm** for the fixed stand. The table includes both seated ends. A separate 12.5 mm liner fits each rack slider between its internal ledge and collar. Leave the rest of the run from the slider to the release open. Buy spare length and check the fit before cutting multiples.
- The hand-side, drive-side and spread-spring segments total **24 pieces of 0.5 mm braid, 11.55 m**. Each first cut includes 160 mm for both working ends, rounded up to 10 mm. Extra material is needed for test knots and optional check cords. Set the hand at the longest line path before final trimming. Leave adjustment at both ends.
- Seat every housing and cap. Mark the sheath, line and fitting so creep is visible. Check the full sweep slowly. Stop on a catch, line climbing a groove, cap migration, worn fibres or a missed release. The [coil alternative](../coil/README.md) has different end stops and cuts. Qualify one line first.

## What limits the design

For the middle bend the rounded guides call for 26.63 mm before transmission losses. The [budget](budget.json) estimates 31.26 mm after accounting for stretch, tube compression, slack and play. A 7.9 mm pitch radius offers 34.66 mm in the unpowered test window. The [drum test](../drum_test/README.md) leaves **1.21 mm** after further radius and seating allowances. `remaining_mm` in the cut table is before those further allowances. The side drums have a 3.25 mm pitch radius and 12.96 mm available.

The nominal middle drive pull is 8.25 N with assumed sliding friction 0.12 and distributed loading. Put the full bend under load and it rises to **10.28 N**, over the provisional 9.6 N working ceiling. In a deliberately adverse case with higher friction and softer lines, the estimate reaches 20.83 N and 43.34 mm, beyond both limits. **Do not compensate by raising the release force.** Measure a complete middle line, including its end stops, and reduce losses or revise the mechanism before adding power. The magnetic trip range is an experiment. The optional bar may require as much as 192 N of manual force.

No arm route, plug clearance, wire harness, load rating or validated motor settings are included. [Electrical reference](../electrical/README.md) · [bench clearance report](../desk_fit/report.json) · [how to reproduce](../REBUILD.md)
