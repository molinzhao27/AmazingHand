# Does the print and order list build one hand and its desk?

**The 42 project files cover eight alternative desk builds.** The check reads the objects inside [each 3MF](../delivery/projects.csv), compares them with source geometry and counts the [fasteners by assembly](../order/fasteners.csv). These are digital checks. No part has been printed.

## Before buying or printing

1. The listed assortment provides 30 M3×20 screws. The complete plan uses 32. Budget for two more under D4 unless you have spares.
2. Reserve all 30 M3×16 screws. They have no surplus for beam substitutions.
3. Verify at least 18 M3×12, four M3×25 and 20 M3×30 in the packs. The catalogue did not confirm these counts.
4. Use 20 M3×30 for the four splitter bases and lids through the 29.2 mm stacks. They are in the rack count.
5. The splitter sample plate supplies one tongue of each width. Use [four matched pairs](../refill/README.md) after measuring the lead lot.
6. The optional elastic lane has its [own refill plate](../refill/plates/spread_tongues.3mf). Both saved plates use trial widths. Regenerate them if measurements select different widths.
7. Reuse only the three undamaged index links and sound hardware. Keep the four-wall trial base with the test foot. Use the six-wall base in the hand.
8. Stage 07 makes eleven forks and wheels for the optional upright station. Skip it for the desk.
9. Stage 03 includes the heel adapter plate for both caps. Save these after the clamp test.
10. Label the mirrored index splitter as soon as it leaves the printer. Seen from the motors its main tube exits left. The other three exit right.

A small servo that needs more than 1 mm of shim takes two M2×10 in place of M2×8. Check for extras if more than one needs this adjustment.

## Choose one of each

| Choice | Print | Do not also print |
|---|---|---|
| Finger links | `reuse`, 11 links, if the index trial passes | `replace`, all 14 |
| Palm insert | `stock` | `thick` |
| Spread lanes | `elastic` or `spring`, four plates | the other one. With elastic, skip D6 and eight M2×6 |
| Hoods | four lane plates + `thumb_hoods` = 6 | `hoods_rest`, which adds three unused hoods |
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

It fails if a plate, count, hand or part shape changes. It separately reports available stock and the shortfalls for other assumed lead lots. The kit contents are the numbers quoted in [economy/bom.csv](../economy/bom.csv), not a checked listing. Joint counts per part are written in [check.py](check.py), so a new joint needs a line there.
