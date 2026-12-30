# Does the print and order list build one hand and its desk?

**Yes for installed parts and screw counts, with ten things to sort out below.** Audited at 8482969: all 40 rows of [projects.csv](../delivery/projects.csv), opened and compared with the STLs. File check only. Nothing was sliced, printed or measured here, and this is not a release for load or power.

## Act on these

| # | Finding | Do |
|---|---|---|
| 1 | **M3×20 is 2 short.** The build needs 32 and the M3 kit (D1) has 30. D4 covers it, but its low price is $0 | Buy D4, or use M3×25 for the two upper stand screws. The [bench guide](../../bench/README.md) allows that and it makes six M3×25 |
| 2 | **M3×16 has no spare**: 30 needed, 30 in the kit. The rack's advice to use M3×16 in the beams therefore does not work | Do not substitute with M3×16 |
| 3 | **The kit's M3×12, ×25 and ×30 counts are unknown.** Needed: 18, 4 and 20 | Read the listing before ordering |
| 4 | **Do not buy the 20 M3×25 in [equalizer/bom.csv](../equalizer/bom.csv).** On this rack the stack is 29.2 mm, so they are too short. They are the same joints as the order's 20 M3×30 | Use the order's list only |
| 5 | **Splitter break tongues: 6 short.** One links plate makes one of each width. Four fingers need 4 equal assist and 4 equal main tongues. Its 8 drive halves are enough, with no spare | After the lot test, print 3 more of each chosen width. Three full repeats also work |
| 6 | **Elastic lanes: one 3.10 mm tongue short** if the lead tests near 220 MPa, because ring and little both want it. The four lane plates carry only 2.40, 3.45 and 4.50 | Pick the width first, then print what is missing |
| 7 | **Two index bases, and the notes disagree.** The [index trial](../first_print/README.md) says its base goes into the hand. It has 4 walls. The carriers plate always prints the 6-wall one, and [finish.json](../delivery/finish.json) asks for that | Reuse the three links and the metal. Leave the trial base out |
| 8 | **Stage 07 is not part of this build.** Its 11 forks and wheels (78 g, 4.5 h) belong to the dead-weight stand, yet are marked `always`. Their screws are not on the order | Skip stage 07 for the desk |
| 9 | **The stage 03 port sample has no cap**, so its clamp test cannot be done. Both caps are on the stage 05 adapter plate | Print the adapter plate before that test, or test the clamp then |
| 10 | **A regular splitter also bolts into the index lane.** Nothing blocks it, and both sets of files use the same part names | Bag and mark the index set as it comes off. Seen from the motors, its main tube leaves on the **left**. On the other three it leaves on the right |

**Only if it applies:** a small servo that needs more than 1 mm of shim takes two M2×10 instead of M2×8. The kit has two spare M2×10, so a second such servo runs out. M2×4 set screws have one spare.

## Choose one of each

| Choice | Print | Do not also print |
|---|---|---|
| Finger links | `reuse`, 11 links, if the index trial passes | `replace`, all 14 |
| Palm insert | `stock` | `thick` |
| Spread lanes | `elastic` or `spring`, four plates | the other one. With elastic, skip D6 and eight M2×6 |
| Hoods | four lane plates + `thumb_hoods` = 6 | `hoods_rest`, still named in the [rack print](../rack_print/README.md) and [short lanes](../short_lanes/README.md) notes. It adds 3 unused hoods |
| Small drives | the rack plates | `drive_first` |

## What agrees

- **Prints:** all eight combinations give every installed part, with no installed part printed twice. File hashes match. Each body matches its STL within 0.01 mm, except the drive guards, which have their intended drill-out skin.
- **Index links:** the trial's three links are the same shape and wall count as the hand's. 11 + 3 = 14.
- **Mirror:** the index splitter's base, lid, tray and both pulleys are true reflections, not turned copies. The cap is the same on both sides. One mirrored and three regular units are right for this right hand, and the spacers fit either way.
- **Screws:** every line of [fasteners.csv](../order/fasteners.csv) matches a separate count from the joints and drill lists. The splitter lid screws are counted once, in the rack.
- **Hand metal, measured in the STEP:** 2 mm pins are 3 × 10, 13 × 12 and 2 × 14 mm, plus one 3 × 10 mm. Set screws are 19 M2×4, 4 M2×5 and 4 M3×4.
- **One-sided extras are listed:** two M3×25 for the lower stand screws through the wrist comb, and one mirrored splitter.

## Run the check

From `cad/personal`:

```sh
python -m hardware.grip.reconcile.check          # about 15 s, exit 1 if files disagree
python -m pytest -q hardware/grip/reconcile      # about 25 s, with planted faults
```

It fails if a plate, count, hand or part shape changes. It prints items 1–3, 5, 6 and 8 as open without failing. The kit contents are the numbers quoted in [economy/bom.csv](../economy/bom.csv), not a checked listing. Joint counts per part are written in [check.py](check.py), so a new joint needs a line there.
