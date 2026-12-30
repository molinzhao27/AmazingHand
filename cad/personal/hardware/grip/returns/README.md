# Finger returns for the split drive

New return springs for the four long fingers, matched to the shared main and assist lines. They restore the **natural rest curl exactly** and open every finger by themselves in any orientation. The **empty fist stays 4 to 8 mm short at the fingertips**. The thumb is unchanged.

**Calculated only. Nothing has been printed, hung or measured, and nothing here talks to a motor.**

## Results

Hinges upright, friction coefficient 0.12 assumed, one drum pull per finger:

| | Index | Middle | Ring | Little |
|---|---:|---:|---:|---:|
| Drum pull at rest / fist, N | 1.4 / 2.9 | 1.9 / 3.6 | 1.8 / 3.3 | 1.7 / 3.1 |
| Drum travel from rest to fist, mm | 17.6 | 18.4 | 16.9 | 14.2 |
| Rest error, fingertip | 0 | 0 | 0 | 0 |
| Fist: MCP and PIP error | 0° | 0° | 0° | 0° |
| Fist: DIP reached / wanted | 47 / 66° | 51 / 66° | 46 / 66° | 52 / 63° |
| Fist: fingertip off by, mm | 7.8 | 6.6 | 8.1 | 4.1 |
| Straight, any way up, mm | 2.1 | 3.1 | 2.9 | 2.3 |
| Rest with the hand turned over, worst, mm | 5.4 | 6.2 | 4.6 | 2.6 |

- The fist needs well under the 8 N trial cutoff.
- Straight ends on the 1° extension stops, which is the 2 to 3 mm shown.
- The returns in `elastic/balanced` do not work on this drive. No pull brings the fingers closer than 4 to 7 mm to rest, because the fingertip joint stays straight.

**Return torque at the bottle pose**, to subtract from the line torque (MCP / PIP / DIP, N mm):

| | Index | Middle | Ring | Little |
|---|---:|---:|---:|---:|
| Return torque | 11.8 / 5.0 / 3.0 | 20.0 / 8.2 / 2.9 | 18.1 / 6.5 / 3.5 | 11.6 / 3.5 / 3.1 |
| Left at 9.6 N drum, before weight and contact | 66 / 25 / 13 | 66 / 25 / 11 | 64 / 23 / 12 | 53 / 19 / 13 |

The returns use 15 to 25 % of the working torque there.

## Files

- [law.json](law.json): the law for other checks. Springs, a torque table every 5° per joint, bottle torques, and stiffness and spring length for the tendons in `dynamics/trimmed.xml`.
- [targets.csv](targets.csv): the same on one line per joint, for making strips.
- [inputs.json](inputs.json): every assumption. [report.json](report.json) and [motion.csv](motion.csv): robustness study and full stroke.

Law per joint: `force = rate * max(span(angle) - free_length, 0)`, `torque = force * arm(angle)`. It depends on that joint's angle only and always opens the joint.

## Update after a CAD change

```sh
python design.py --distal ../distal/travel.json --sheaths ../wrist/lines.csv --assist    # import, then solve: 16 s
python design.py                                                                         # after editing inputs.json by hand
python study.py                                                                          # 20 s
```

Any arm, turn or ratio in `inputs.json` may be one number or a table over the joint angle. The rest of the main line comes from `grip/distal/route.py`.

## Fist shortfall and how to fix it

The new fingertip link has 0.56 to 0.68 of the old DIP leverage at the fist, against 0.70 to 0.80 near rest. Rest needs a firm DIP return, or that joint sticks at its open stop and then jumps. The fist needs a soft one. I kept rest exact and the opening reliable.

- To close the fist further, raise the DIP leverage near 66° in the fingertip link. Springs alone cannot fix it without giving up rest.
- **The DIP needs its own thinner or softer strip piece**, 5.7 to 7.1 N of stiffness (EA). One printed strip at its thinnest section leaves the DIP at 25 to 29°, and the fist 12 to 17 mm off. A joint in the strip under the middle clamp is untested.
- The little finger's MCP and PIP sections miss the printable window by 3 %, marked `false` in its checks. That is less than the uncertainty of the assumed 62 MPa.

## Use

- **Reach rest by closing from straight.** Coming back from a fist, friction leaves the finger 3 to 7 mm off at the same drum position, or 2 to 5 mm at the best one.
- **Leave the check cords out for the bottle grip.** At that pose they pull 1.8 to 2.4 N on the index, middle and ring, and take 5 to 7 N mm from the PIP. They do reduce sag at rest when the hand is turned over.
- Pay out fully: at most 0.27 N may stay on the lines (carriage pull) for every finger to open any way up.

## Trim a real finger

Unpowered or at the pulls above. Hinges upright, so weight does not act.

1. Test a strip coupon for its stiffness first. The trim assumes the strips are as marked.
2. Close from straight to the rest pull. Read the three angles. Repeat at the fist pull.
3. If a joint sits on a stop, change the pull slightly and pass it with `--rest-drum-N` or `--fist-drum-N`.
4. `python design.py trim --finger index --rest 25 34 14 --fist 86 95 50` prints the new marks and strip stiffness.

On a simulated finger with friction 0.21 and 10 % more assist leverage, one trim cut the rest error from 9 to 18 mm down to 0.7 to 1.6 mm. The fist went from 28 to 37 mm down to 8 to 12 mm.

## What it is sensitive to

Same drum travel, fingertip error in mm at rest / fist, worst finger:

| Change | Rest | Fist |
|---|---:|---:|
| None | 0.0 | 8.1 |
| Friction 0.04 | 2.4 | 4.1 |
| Friction 0.21 | 4.1 | 19.2 |
| Hinge pin friction 0.2 | 2.8 | 8.1 |
| Assist arm ±10 % | 1.4 | 11.2 |
| DIP arm ±10 % | 2.5 | 8.6 |
| Assist share ±0.05 | 6.3 | 13.1 |
| Strip stiffness ±10 % | 0.9 | 6.6 |
| One strip mark 0.2 mm loose | 1.9 | 8.5 |

## Tests

```sh
# from cad/personal, about 25 s if the five parts run at the same time
for k in index middle ring little whole; do timeout 110 python -m pytest -q hardware/grip/returns/test_returns.py -k $k & done; wait
```

They compare the line with `grip/distal` and `hardware/assist`, the torques and settled poses with MuJoCo, and rebuild `law.json` in a fresh process.

## Limits

- Friction, line stiffness, strip modulus, hinge friction and the 0.958 equalizer efficiency are assumed.
- The glove is not included. Its stiffness adds to these returns.
- Creep and strain set of the strips are not included. Strain at the stop reaches 36 % at the little DIP.
- Spread is held at zero. The new closing path was not checked for collisions between fingers.
- The check cords were designed for the old proximal links. Whether they still fit the new ones is unchecked.
- Near straight, line leverage is good to 0.08 mm. Elsewhere it is good to 0.02 mm, or 0.05 mm at the DIP.
