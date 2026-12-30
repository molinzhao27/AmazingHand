# Slot wall of the index link: leave it alone, and break samples instead

**Recommendation: no change to the hand, the first-print plates or the slicer settings.** The thin wall beside the assist slot is not what carries the line, and every version I sliced was equal or worse. What is unknown is the strength of the printed lip itself. The second half is a hand test for that, on throwaway parts.

**CAD, slicer and calculation only. Nothing has been printed or pulled. Nothing here is a load rating, and the 5 N assist limit stays.**

![The wall as sliced, and the hand test](preview.png)

## Where the pull goes

At the bottle pose the line bends about 30° over the lip.

- **The lip takes about half the pull, downwards** into the plastic under the tunnel: 4.2 N of 7.9 N. The knot pocket takes the full pull.
- **Sideways on the lip, towards or away from the thin wall, it is at most 5 % of the pull** from straight to fist. At the bottle pose it points away from the wall.
- **Control: I removed the wall completely.** It had carried 0.3 to 0.6 N. The highest stress, layers sliding on each other at the lip, stayed the same. The pull that opens layers rose by 8 %. The much lower stress along the beads rose by up to 29 %.

The wall keeps two lines apart. If it splits, that is still a stop sign in the first-print test, because it shows bad layer bonding.

## The wall as the slicer lays it

**The first-print note is wrong on one point.** It calls the wall "mostly one 0.42 mm bead". It is two outer-wall passes, 0.19 mm apart, about 0.6 mm wide together, with up to a third more plastic than a normal wall.

| Version | Holes in the wall | Layers where its beads part | Room for the braid | Verdict |
|---|---:|---:|---:|---|
| **As it is** | 0 | 0 | 0.14 mm | keep |
| Arachne walls | 0 | 0 | 0.14 | one pass instead of two, no gain |
| Local 0.32 mm walls | 0 | 0 | 0.14 | same width, less plastic |
| Thin-wall detection | **5 layers** | 0 | 0.14 | worse |
| 0.08 mm layers | 0 | 1 | 0.14 | twice the time, see below |
| Wall + 0.10 mm | 0 | 1 | 0.04 | braid nearly rubs |
| Wall + 0.20 mm | 0 | 3 | **-0.06** | braid rubs |
| Wall + 0.25 mm | 0 | 5 | **-0.11** | braid rubs |
| Printed on its side | | | | 97 mm² of overhang reaching 10.7 mm |

The room is for the drawn wall. The extra plastic may use up to about 0.1 mm of it.

- **Do not use the 1.0 mm slot** that the first-print note suggests as a fallback. It gives the same wall as the "+ 0.10" row.
- **The lip is a stair, not a curve.** At a 30° bend, 26° of the turn sits on one layer edge. That edge can cut into the braid or creep. Layers of 0.08 mm only bring it to 20°. This is why the test below has a one-day hold.

Details: [walls.json](walls.json), [pull.json](pull.json). The stresses are linear, assume perfect bonding and move by up to 20 % with the mesh. Use them to compare places, not as strength.

## Test: break throwaway knuckle ends by hand

Do the [first-print coupon](../first_print/README.md) first. If it fails, skip this.

**Why 24 N:** the assist line is asked for 7.9 N. The desk break link may let through up to 12 N, and [its own rule](../equalizer/README.md) allows that only if the weakest part holds twice as much.

### Print

[samples.3mf](plate/samples.3mf), **three separate times**, with the spool and settings meant for the hand. 1 h 24 min and 21 g each. Mark every part when it comes off. **None of these may go into the hand.**

| Sample | What it is for |
|---|---|
| index, middle, ring, little | The real knuckle ends, cut from the installed links |
| **index_weak** | Lip cut down to a 0.5 mm strap. Must break clearly earlier, or the test cannot see a bad lip |
| **index_no_wall** | Slot wall missing. Checks my claim that the wall does not matter |
| line only, three times | Same braid and knot through a 1.2 mm hole in a steel plate or washer. Must outlast the plastic |

### Set up

1. Thread and knot each sample as in the first print. Same braid, same knot.
2. Clamp only the last 10 mm, behind the knot pocket. Tail up, tilted 30°, **bed face looking down**, so the line hangs straight.
3. Hang a bottle of water or sand, weighed with its hook. Keep it **10 mm above a padded tray**.
4. Wear eye protection. Put a clear box round the sample. Keep feet, children and pets away. Lower weights by hand, never drop them.

### Pull

1. Hang 200 g, then 510 g, one minute each. Photograph the knot and lip with a ruler, twice.
2. Hang **810 g for 24 hours**. Photograph again. Six at a time takes three days. Skip this hold for the weak samples.
3. Look for white lines, cracks, a groove in the lip or fuzz on the braid.
4. Go on: 1225, 1500, 1750, 2000, 2250, **2450 g**, one minute each, until it breaks. **Stop there even if nothing broke.** Throw every sample away.
5. Fill in a copy of [readings.csv](readings.csv) and run `python screen.py my_readings.csv`.

`what_broke` is one of: lip, slot_wall, knot_pocket, layers, line, knot, clamp, nothing.

### Rules

| Result | When |
|---|---|
| **NO RESULT** | A weak control holds more than 75 % of the worst real index. A line, knot or clamp gives way early. A row or the hold is missing. Two photos of the same state differ by more than 0.15 mm |
| **REJECT** | Any one of the 12 real samples breaks before 2450 g, moves over 0.3 mm more than the bare line in the hold, or shows a mark |
| **SCREEN PASSED** | None of the above |

**A pass only means no reason to stop was found.** With 12 good samples, up to 22 % of parts could still be bad (95 % confidence). It says nothing about jerks, thousands of cycles, heat, wear, the eyelet, the palm or another spool. Raising the 5 N limit is a separate decision.

The 0.3 mm, 75 % and 0.15 mm limits are my choices, set before any data. Do not move them afterwards.

## Rebuild

From `cad/personal`. `HAND_OUT` is an existing build cache and is only read.

```sh
export HAND_OUT=/path/to/cad/personal/out
python -m hardware.grip.lip_trial.build              # stl/, manifest.json, 10 s
python -m hardware.grip.lip_trial.study walls &      # walls.json, 25 s, macOS with Anycubic Slicer Next
python -m hardware.grip.lip_trial.study pull; wait   # pull.json, plate/, 80 s
python -m hardware.grip.lip_trial.draw               # preview.png, 15 s
python hardware/grip/lip_trial/screen.py             # blank readings.csv
python -m pytest -q hardware/grip/lip_trial          # 15 s
```
