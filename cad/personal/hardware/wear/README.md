# Tendon wear and path check

**Calculated on the committed `hand_10.step`. Nothing here is printed, loaded or cycled.** The main hand is unchanged.

`hardware.check` follows lines drawn through the guide centres. A line under tension lies on the inside rim of each bend. `sweep.py` finds that path for every joint combination on a grid out to the limits, then measures it against the STEP solids.

## Findings

1. **The mouths are not rounded.** A 1.25 mm sphere on a 1.7 mm bore leaves two sharp rims. At the finger joints the palmar rim is a wedge of 38 to 51°, and the line pulls straight onto it.
2. **The spools have less margin than the budget says.** The taut line needs about 3.4 mm more stroke per long finger, because it cuts the corners.
3. **Nothing binds.** Bend-line leverage stays between 3.3 and 7.5 mm over the full range and never reverses.
4. **A slack line can be pinched.** Near full bend the palmar faces close to less than one line width.
5. **`ring_base` in the STEP does not mesh** at the bend line's entry sphere. Print it from the STL. Splitting it at its centre plane, as `step_palm` does, fixes the export.

## Where it will saw first

Rub = assumed load x wrap x slide for one there-and-back cycle, before friction. Wrap is the most over the eight poses / the full range.

| Priority | Place | Rub, N·mm | Wrap, deg | Push on lip, N |
|---|---|---|---|---|
| 1 | middle knuckle entry | 77 | 27 / 27 | 2.2 |
| 1 | index MCP tongue | 71 | 68 / 79 | 6.1 |
| 1 | middle PIP fork | 64 | 46 / 46 | 3.7 |
| 1 | middle heel port (24, 7.2) | 64 | 20 / 20 | 1.7 |
| 1 | middle MCP fork | 63 | 29 / 29 | 2.4 |
| 2 | MCP tongue: middle, ring, little | 55, 52, 37 | 45 to 49 / 71 to 80 | 5.2 to 5.6 |
| 2 | index and ring PIP fork, MCP fork | 51 to 53 | 17 to 33 / 22 to 34 | 1.8 to 2.7 |
| 3 | thumb side heel port | 33 | 36 / 36 | 2.8 |
| 3 | PIP tongues | 20 to 27 | 48 to 66 / 59 to 93 | 4.7 to 6.4 |

- PIP tongues slide little but take the hardest push. They are the likeliest to **pull through** the palmar wall, which is 0.85 mm under the bore.
- DIP tongues barely slide. Splay lines rub under 3 N·mm, except the thumb's.

## Stroke, mm

| | Drawn | Taut, sharp rims | Taut, rounded trial | Left of 26.9 with 1.5 stretch and slack: drawn / sharp / rounded |
|---|---|---|---|---|
| index | 18.9 | 22.4 | 24.3 | 6.5 / 3.0 / 1.1 |
| middle | 21.5 | 24.8 | 26.6 | 3.9 / **0.5** / **-1.3** |
| ring | 19.6 | 22.9 | 24.6 | 5.8 / 2.5 / 0.8 |
| little | 16.1 | 19.3 | 20.9 | 9.3 / 6.1 / 4.5 |

Straight to all joint limits, the middle takes 28.2 mm. That is past the 26.9 mm window even with today's rims.

## Trial lips

`lips.py` replaces the sphere with a bore that bends away toward the loaded side.

| Place | Lip radius | Arc |
|---|---|---|
| tongue, all joints | 0.8 mm (the most the palmar wall allows) | 88° |
| fork, MCP / PIP / DIP | 1.6 mm | 55 / 62 / 55° |
| knuckle entry | 4 mm | turn + 8° |
| heel ports middle_flex, thumb_side, little_side | 4 mm | turn, + 8° except the middle |
| heel port thumb_flex | 1.5 mm, it pulls on the 1 mm web to the next port | turn + 8° |

- Built for the four long fingers and the heel. All are single closed solids, neighbouring links do not overlap from straight to the limit, and volumes change by under 10 mm³.
- Mean pressure for the index at 4.8 N: 12 MPa on a 0.8 mm lip, 6 on 1.6. On a sharp rim it would be 96 MPa **if** the printed edge is 0.1 mm, which is a guess.
- Rounding does not lower friction. That depends on wrap, not radius.
- Do not carry the MCP fork arc past 55°. The base has only 2.6 to 3.1 mm of bore, and the arc then runs into the entry mouth.
- The arc is cut in 0.16 mm steps when printed palmar side down. Smooth it before use.

## Guardrails

- Keep every loaded lip at 0.8 mm radius or more, and 4 mm where the palm has room.
- Keep commands at or below MCP 85, PIP 95, DIP 69, thumb 70 / 80. Above that a loose 0.5 mm line can be caught. The index fist is already at 86.
- Never let a bend line go slack while a finger closes by hand or by gravity.
- Size spools from the taut stroke here, not from `Kinematics.pulls()`.

## Wear pieces

`stl/finger_lips.stl` (as laid, palmar face down) and `stl/port_lips.stl` (bores upright). One notch is the drawn mouth, two notches the rounded one. Use the hand's own filament and settings.

1. Clamp level through the 3.4 mm hole, bore horizontal, slanted face over the bench edge. Wear eye protection.
2. Pass the real 0.5 mm line through the bore and hang 0.5 kg. It wraps about 90°, the worst case at a PIP.
3. Pull and release 12 mm by hand. Check at 50, 200 and 500 cycles. Repeat on the other lane with new line.
4. **Suggested limit:** stop at a groove deeper than 0.15 mm or any broken strand. If the rounded lane fails too, use a metal eyelet. A steel cross pin over 0.8 mm does not fit in the wall.

## Run

```sh
cd cad/personal                       # repo Python environment
python -m hardware.parts              # once, fills out/
python -m hardware.wear.sweep         # 15 s, report.json
python -m hardware.wear.lips          # 25 s, trial solids in out/
python -m hardware.wear.trial         # 10 s, trial.json
python -m hardware.wear.coupon        # wear pieces
```

`WEAR_SMALL_LIPS=1` tries 0.5 / 0.8 mm lips: the middle then needs 25.7 mm, still over the window with stretch and slack.

## Limits

- Loads come from `transmission/budget.py` and are assumed. Friction, line stiffness, knots, creep and heat are left out.
- Corners are drawn as points, so the computed line passes up to 0.1 mm too close to a sharp rim. Rounded lips agree within 0.04 mm.
- The thumb's own joints, eyelets and carrier were swept but not given trial lips. Wrap at its joints is 18° or less in the poses, but 65° at the limits.
- The palm was not rebuilt or re-analysed for stiffness.
