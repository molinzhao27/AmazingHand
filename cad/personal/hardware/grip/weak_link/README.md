# Copper strand break links for the low windows

A single bare 0.08 mm copper strand, wound back and forth between the two halves of a link. It reaches the 3–6 N that the 0.7 mm pencil lead and the 2 lb line cannot.

**Calculated and checked in CAD only. Nothing has been wound, pulled or printed. This is not a safety device, earns no protection credit and gives no permission to connect power.**

![Winding](winding.png)

## Answer

- **Use 3 crossings ("legs") on each assist and 4 on every other line.** One strand should break near 1.2 N, but the lot may be 1.0–1.4 N. Ten breaks decide the count.
- **It cannot cover the higher hand limits of 3.6–4.3 N.** An assist link there must hold 5.2–6.1 N, and its cap at the desk is 4.2–4.9 N. No link of any kind can do both.
- **With these links, stop at about 2.1 N per long drum** (1.6–2.6 N, depending on the lot).
- **An empty finger will not close to a full fist on that pull.** That needs 2.9–3.6 N. Even a link with no scatter would only allow 2.8–3.3 N, enough for the index alone. The bottle load stays unsolved.

| Line | Legs | Likely breaks, N | Cap at the desk, N | Stop on the drum, N | Hand limit without a link, N |
|---|---:|---:|---:|---:|---:|
| Index, middle assist | 3 | 3.3–3.8 | 4.9, 4.8 | 2.1 | 4.3, 4.2 |
| Ring, little assist | 3 | 3.3–3.8 | 4.5, 4.2 | 2.1 | 3.9, 3.6 |
| Four mains | 4 | 4.4–5.0 | 6.8–7.8 | set by the assist | |
| Thumb bend | 4 | 4.4–5.0 | 7.5 | 3.5 | 3.6 |
| Thumb side | 4 | 4.4–5.0 | 6.2 | 3.5 | 4.0 |
| Four spreads | 4 | 4.4–5.0 | 6.2–7.0 | **0, never pull** | 0 |

A weak lot may allow 4 legs on the index, middle and ring assists. A strong lot needs 2 on ring and little. Both cases are in [report.json](report.json).

## Why copper

| Option | Break, N | Verdict |
|---|---:|---|
| **0.08 mm copper strand** | about 1.2 per leg | Adjusts in steps, no knot, no shards, soft enough for the legs to share load |
| 0.5 mm HB lead in the existing lead link | 2.7–8.7 by tongue width | **Backup** for the equalizer. No stretch, but it is brittle and leaves shards. $3.99–5.89. Does not fit the trays |
| [Tex 27 polyester thread](https://cdn.shopify.com/s/files/1/0222/3324/files/Astra_Product_Information.pdf) | 9.9 single, about 20 as a loop | Too strong |
| 2 lb mono loop | about 18 by the label | Too strong |
| 0.7 mm lead | 6.3 or more | Too strong for the assist |

## Cost

- **Sample: $0.** Strip 200 mm of any soft stranded wire with 0.08 mm strands. The planned [22 AWG silicone wire](https://bntechgo.com/bntechgo-22-gauge-silicone-wire-kit-ultra-flexible-7-colors-each-10-ft-high-temp-200-c-600v-22-awg-silicone-wire-60-strands-of-tinned-copper-wire-stranded-wire-for-model-battery/) ($12.48, already on the list as E-W) is sold as 60 such strands. An equalizer link takes about 100 mm of one strand and a tray link 180 mm, so that piece makes about 60 links.
- **Plastic: about 8 g of PETG**, roughly $0.20.
- **Possible saving: $8.18–8.88**, by leaving out the mono (D3) and the 0.7 mm lead (D2) if the copper passes. The shopping list is unchanged.

## Make one

Print 8 × `loop_drive` and 8 × `loop_hand` from [equalizer/stl/links](../equalizer/stl/links), 12 × [sleeve](stl/sleeve.stl) and one [winding_jig](stl/winding_jig.stl). Neither new part has been sliced. For the first test print one loop pair, two sleeves and the jig.

1. Pull the insulation off. Do not nick the copper with a blade. Tease out one strand and discard any with a kink.
2. **Equalizer lane:** set both halves in the jig trough, pegs up. Take 3 snug turns round the first peg, cross to the other and back until you have the legs you want, then 3 turns round the last peg.
3. Tape each tail to its own half. **Tape must never bridge the gap**, or it carries load.
4. **Tray lane:** put a sleeve on each of two M2 screws in the jig, 10 mm apart, and wind the same way. Slide both sleeves into the shuttles and fit the posts. The sleeve matters: bare screw threads would cut the strand.
5. **Keep tendon knots to 2.6 mm** in the loop halves. The old 3 mm limit would press the knot against the coil.

In the trays the drive half now sits 10 mm closer to the hand than the rack draws it, so tie the drive line 10 mm longer.

## Test

J0 and all servo plugs disconnected, eye protection on, soft pad below, electronics away.

1. **Lot:** break ten links with 3 legs and ten with 4, off the unit. Hang the drive half from a hook, hold 1.25 × the planned pull for 10 s, then add water slowly until it parts. Weigh the bottle and lower half together: 100 g is 0.98 N.
2. Wind three more, load them 50 times to the working pull, then break them. If they are weaker than the ten, use the lower number.
3. Fill in the [equalizer card](../equalizer/setup_template.csv) and the [outputs sheet](../release_check/outputs_blank.csv). Write `loop` as the link type and the legs under `lot`.
4. Run the cap check, plan a stop at or below its number, then run the usual sheet check. Both must pass.

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY links.py check my_card.csv my_outputs.csv
$PY ../release_check/sheets.py check my_drives.csv my_outputs.csv --card my_card.csv
```

The first check estimates feasible stops from the link sample. The installed sheet also enforces the 5 N assist and 8 N main caps after tube drag, proof and the measured pulley split. A 6 N assist link fails both. Neither result permits powered motion.

Fit a fresh pre-loaded link for every session and after any overload.

## Fit in the real parts

| | Equalizer, 8 links | Thumb trays, 2 | Spread trays, 4 |
|---|---:|---:|---:|
| Overlaps through the stroke | none | none | none |
| Strand to fixed plastic | 2.1 mm or more | 0.2 mm | 0.2 mm |
| One-time stretch at working pull | up to 0.6 mm | up to 1.1 mm | slack |
| Spring back when it parts | 0.02 mm | 0.03 mm | |
| Room to open after a break | 17–35 mm assist, **1–36 mm main** | up to 60 mm | not checked |

- **Travel:** stretch the link before tying the lines. Otherwise long drums lose up to 0.9 of at least 2.0 mm spare. The thumb bend with a 120° servo would drop from 1.6 to 0.5 mm in the worst case.
- **Main link at full stroke** has only 1 mm behind it, less than copper may stretch before it parts (up to 2.8 mm). The drive half can then rest on the lane end with the strand intact. The body takes further drum pull, but the link has not released.

## Gaps and new risks

1. **Copper strength and scatter are assumed:** 200–280 MPa and 3 %. I found no published break load for this strand.
2. Friction of the halves in their lanes adds to the real release force. Three legs pull slightly off centre. Repeat some breaks inside a closed lane.
3. Copper creeps and tires near its limit. 80 % of break is a hard duty, hence one session per link.
4. **Loose copper hairs conduct.** Keep the lids on and collect every piece before any electronics come near.
5. After one tendon link parts, the loose half can meet its lane end and the other tendon can load again.
6. A strand this fine is fiddly. A missed or extra leg changes the force by about 1.2 N, so count legs under a magnifier.
7. The weakest part of each line must still test at twice the link's highest break.

## Rebuild

```sh
$PY links.py                              # stl/, report.json, winding.png
$PY -m pytest -q test_weak_link.py        # 11 checks, about 15 s
```
