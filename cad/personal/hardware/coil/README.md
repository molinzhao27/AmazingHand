# Steel coil over the ten sheaths (optional)

**The flat keeper works in CAD.** Two flat stainless strips at the wrist and ten M2 washers at the release boxes carry the
coils' push into the housings. No bend, screw, glue or new hole. Ports, board and all existing parts stay as they are.

**CAD and calculation only. Nothing has been bought, cut, fitted or pulled.** Do the [one-line test](../sheaths/README.md) before
buying ten coils.

![Wrist keeper, and washer at a release box](preview.png)

## Joints

| | Wrist | Release box |
|---|---|---|
| Stop | [keeper](dxf/keeper.dxf), 0.8 mm, five 2.2 holes at 3.6 | M2 washer, 5.0 x 2.2 x 0.3 |
| Pushes on | rear face of the adapter (y = 655) | hand face of the box (y = 320) |
| Contact | 22 mm² per keeper | 12.4 mm² per washer |
| Held by | the five tubes and the coil's push | the tube and the coil's push |
| Adjusted by | nothing | [C-shims](dxf/c_shim.dxf), 0.1 and 0.2 mm, opening down |

- **Clamps:** only the PTFE goes into them, as before. The coil stops outside at both ends.
- **Glue:** none. Nothing sticks to PTFE, and the parts cannot leave while the coil fills the gap. Thin tape may hold a keeper during assembly.
- **Palm and cap screws:** the keeper stays out of both driver paths.

**The weak spot is the split wrist.** The ports lie exactly on the joint between adapter and cap, and the cap sits 0.2 mm further
forward. So the keeper rests on the adapter and hangs over the cap. If a coil pushes off-centre, the keeper tips up to 1.9° and
touches the cap:

| Case | On the cap | Port moves | Bending in the strip |
|---|---|---|---|
| Working pull, centred | 3 N | 0.04 mm | 19 MPa |
| Working pull, worst off-centre | 11 N | 0.03 mm | 76 MPa |
| All five at 12 N, worst off-centre | 19 N | 0.04 mm | 128 MPa of about 205 |

The cap's two screws must hold that. If they slip, the cap moves 0.2 mm and then stops against the adapter, taking the clamped
tubes with it. Peak pressure on the PETG edge is about 16 MPa, so expect a slight dent.

## Fit

| Place | Room, nominal coil | Room, largest coil (3.31) |
|---|---|---|
| Closest two lines, thumb curl and middle spread | 0.33 mm | 0.20 mm |
| Between coils at the wrist | 0.42 mm | 0.29 mm |
| Comb hole 3.4, each side | 0.11 mm | 0.04 mm |
| **Comb hole 3.5, each side** | **0.16 mm** | **0.09 mm** |
| Comb hole 3.6, each side | 0.21 mm | 0.14 mm |

- **Combs: run a 3.5 mm drill through the printed holes,** along each hole's own slant. The thinnest wall stays 1.24 mm (1.14 at 3.6).
  Printed 3.4 holes often come out small.
- **Keeper holes: 2.2 mm.** At 2.3 the last turn can slip over the hole's edge. At 2.1 a clamped, slightly oval tube may bind.
- The ±0.13 mm on the coil is Lee's figure for stock extension springs of this size. I found none for this coil. Measure it.
- The gaps are for lines on their drawn path. Sag and play in the combs can use them up, so neighbours may touch.
- The coils weigh about 88 g together, mostly on the combs.
- Driver room behind the palm screws before a line crosses: 39 mm, against 42 mm with bare tubes. Use a short driver or push the line aside.

## Cut list

The turns touch on the inside of each bend, so a coil must be cut 1.3 to 2.1 mm **shorter** than the path. That is included.

| # | Line | PTFE, unchanged | Coil first cut | Coil expected | Turns |
|---|---|---|---|---|---|
| 1 | index_flex | 398.6 | 373.3 | 370.2 | 810 |
| 2 | middle_flex | 409.6 | 384.1 | 380.7 | 833 |
| 3 | ring_flex | 396.3 | 371.0 | 367.9 | 805 |
| 4 | little_flex | 385.6 | 360.5 | 357.4 | 782 |
| 5 | thumb_flex | 375.3 | 350.5 | 347.3 | 760 |
| 6 | index_side | 379.2 | 354.4 | 351.0 | 768 |
| 7 | middle_side | 391.4 | 366.0 | 362.9 | 794 |
| 8 | ring_side | 382.4 | 357.3 | 354.2 | 775 |
| 9 | little_side | 391.4 | 366.0 | 362.9 | 794 |
| 10 | thumb_side | 425.9 | 400.2 | 397.1 | 869 |

[cut_list.csv](cut_list.csv) has the ports, bend allowance and expected shim. Printed parts can shift these by 1 mm or more, so trim each coil in place.

**This replaces "up to one turn too long" from the sheath test.** Half a millimetre too much can push a line sideways into its
neighbour. Cut to the last turn that fits and fill the rest, at most 0.5 mm, with C-shims.

## Assemble

Lines out, no tension. Wear eye protection when cutting coil.

1. Check one coil: outside 3.31 mm or less, and it slides over the PTFE by hand. Deburr the keeper holes on both sides.
2. Drill the combs to 3.5 mm. Cut the PTFE as before.
3. Cut each coil to its first length. File one end flat, clean out burrs and put that end at the wrist.
4. Slide each coil over its tube and pass both through the two combs.
5. Push the five tubes of a side through a keeper and into the adapter up to their stops. Hold the keeper flat on the adapter and fit the cap.
6. Push the coil against the keeper. Seat the tube in the release box and mark the coil 0.3 mm short of the box face.
7. Lift the tube out, slide the coil off that end, trim and file it. Never cut it on the tube.
8. Put coil and washer back on and seat the tube on its stop. Fill the gap with C-shims between box and washer until 0.1 mm no longer goes in. Fit the lid.
9. Thread the line and set the coupler again.

**Stop if** a cap moves, a keeper lifts by more than the 0.2 mm step, a turn climbs over its neighbour, or two coils cross.
Check again after 10 minutes at working pull. If a cap moves, go back to bare tube on that side.

## What it should gain

From the existing `sheaths/loss.py`, not measured:

| Line | Lost, bare | Lost, coil | Drum travel left, bare | Drum travel left, coil |
|---|---|---|---|---|
| Middle curl | 2.2 mm | 0.6 mm | 3.6 mm | 5.2 mm |
| Thumb spread | 2.0 mm | 0.6 mm | 3.9 mm | 5.3 mm |

This uses the working pulls in `layout/budget.json`. The coil figure is a lower limit and allows 0.1 mm for both ends. Uneven winding adds to it.

## Not covered

Snaking and rubbing of the coils, cap screw grip, PETG creep, wear, friction in the line. The keeper is treated as rigid on
2000 MPa PETG, 5 mm deep. The coils in the STEP are smooth tubes; real wire is drawn only at the joints.

## Files

- [keeper.step](step/keeper.step), [c_shim_0.1.step](step/c_shim_0.1.step), [c_shim_0.2.step](step/c_shim_0.2.step), [bom.csv](bom.csv)
- [joint_wrist.step](step/joint_wrist.step) and [joint_release.step](step/joint_release.step): joints with the existing parts and real wire
- [coil_option.step](step/coil_option.step): all new parts in the board's frame, same as `layout/bench_supports.step`
- [report.json](report.json): all numbers

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY coil.py                        # 30 s
$PY -m pytest -q test_coil.py      # 15 checks, 40 s
$PY draw.py                        # preview.png
```

Coil size: [Lee Spring continuous lengths](https://www.leespring.com/sites/default/files/2021-02/continuous-length-lee-spring-us.pdf).
Extension spring tolerance: [Lee Spring](https://www.leespring.com/tolerance1.asp), seen only as a search extract.
