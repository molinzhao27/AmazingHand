# Servo selection for the ten-motion hand

The calculations below compare drives with **the same idealized 6 mm drum**. This study predates the moving knuckles. Use the [assembled hand](../assembly/hand_10.json) and the [desk rack](../desk/) for the actual routes, travel and drum radii. Prices are snapshots from 29 December 2026. The hardware is untested.

## Buy in stages

First build and pull one index finger by hand. Measure its force and travel with the intended tube, return elastic and skin. Then trial **one Feetech STS3215-C001** (1:345, 7.4 V version) at 6 V on a guarded bench. If successful, add a second identical unit to test splay and coupling on that same finger. Only scale up after checking the electrical design and every mechanical limit. Ten nominal 55 g units put about 550 g of motors on the desk.

There is no need to buy SCS0009s for this design. They are useful if already available for a small unloaded test. The bigger drive has a magnetic encoder, more angular resolution and more torque margin at the same supply voltage. Using a single family keeps the bus and spare parts simple.

The lateral joints move only a short distance. Housing motion, lost motion at the drum and line stretch all matter. Measure these at the finger. Extra encoder resolution alone cannot correct slack.

## Servos

Torque in kg·cm. "Pull" is newtons at a 6 mm radius, rated / stall. Plan sustained holds on **rated**, never stall.

| | SCS0009 | STS3032-C001 | STS3215-C001 | Hiwonder HX-30HM |
|---|---|---|---|---|
| Rated / stall torque | 0.75 / 2.3 at 6 V | 1.5 / 4.5 at 6 V | 4 / 16.5 at 6 V; 5 / 19.5 at 7.4 V | not published / 30 at 11.1 V |
| Pull | 12 / 38 | 25 / 74 | 65 / 270 at 6 V | - / 490 |
| Rated / stall current | 0.4 / 1.0 A | 0.4 (seller) / 1.2 A | 0.5 / 2.0 A at 6 V | - / 3 A |
| Supply | 4-7.4 V | 4.8-6 V | 4-7.4 V | 9-12.6 V |
| Body, mm | 23.2 x 12.1 x 25.25 | 23.2 x 12.1 x 28.5 | 45.2 x 24.7 x 35 | not checked |
| Output spline | 20T, 3.95 mm | 25T, 4.95 mm | 25T, 5.9 mm | not checked |
| Sensor, step | potentiometer, 0.293° | magnetic, 0.088° | magnetic, 0.088° | magnetic, 0.088° |
| Command range | 300° | 360°, ±7 turns | 360°, ±7 turns | 360°, ±7 turns |
| Gear backlash | ≤0.5° | ≤0.5° | ≤0.5° | not published |
| Connector | 5264-3P, TTL, 1 Mbps | same | same | 5264-3P, 1 Mbps |
| US price seen | $9.00 Seeed, $15.99 OpenELAB | $36.99 Babsco | $20.00 Seeed, $26.99 Babsco | $19.99 Hiwonder |

- A turn at 6 mm takes up 37.7 mm. Stay in single-turn mode and check the zero after every power cycle.
- STS3032-C001 is the drop-in-sized upgrade for the SCS0009, but it is 3.25 mm taller, has another spline and costs more than an STS3215.
- **Hiwonder is not verified as Feetech-compatible.** Connector, default baud rate and centering command look alike, but Hiwonder's page does not claim compatibility. Older models such as HTS-20H use 115200 baud and 0-1000 steps over 240°, a different protocol. No rated torque, so it is not a candidate.

## What the study says

`study.py` takes flexor travel and arms from `digit.py` and `hardware.json`. Nominal: friction 0.12, 180° of total sheath bend, return elastic at 1.5x its stability minimum, 6 mm radius.

| | index | middle | ring | little | thumb |
|---|---|---|---|---|---|
| Straight to full, mm | 21.0 | 24.3 | 22.2 | 18.8 | 12.2 |
| With stretch, sheath shift and 1 mm reserve | 23.2 | 26.5 | 24.4 | 21.0 | 14.8 |
| Spool turn at 6 mm | 222° | **253°** | 233° | 201° | 141° |
| Torque to close empty | 0.31 | 0.30 | 0.30 | 0.32 | 0.45 |
| Torque holding 1 N on the pad, curled | 0.89 | 0.79 | 0.78 | 0.71 | 1.01 |

- **240° at 6 mm gives 25.1 mm. That is too short for the middle finger.** Use 6.5 mm (27.2 mm), or allow 255-270°.
- **Pad force at rated torque:** SCS0009 0.7-1.1 N, STS3032 1.6-2.6 N, STS3215 at 6 V 4.9-7.5 N.
- **Friction and bend matter most.** Friction 0.04 to 0.21 moves the 1 N hold from 0.79 to 1.34 kg·cm. Bend 90° to 360° moves it from 0.84 to 1.48.
- **Bad case** (friction 0.21, 360° of bend, 3x elastic): 1.9 to close and 2.9 to hold 1 N. That is past SCS0009 stall and STS3032 rated torque, and inside STS3215 rated torque at 6 V.
- Sheath length of 1 to 1.5 m adds stretch, not friction, in this model. A longer run that coils adds bend.

**Splay**, one pull line, 20° total, 0.5 N sideways at the tip, SCS0009 on a 3 mm spool:

| Line travel | Share of rated torque | One step | Backlash | Friction lag | Arm moves the sheath by 90° |
|---|---|---|---|---|---|
| 1 mm | 123% | 0.31° | 0.5° | 4.8° | 7.9° |
| 2 mm | 74% | 0.15° | 0.3° | 2.4° | 3.9° |
| 3 mm | 57% | 0.10° | 0.2° | 1.6° | 2.6° |
| 5 mm | 44% | 0.06° | 0.1° | 1.0° | 1.6° |

An STS3215 cuts the step to 0.02-0.09° and the load to 8-23%. The last two columns do not change. They need more splay travel, a closer-fitting sheath, a fixed sheath path or a joint sensor.

## Assumptions to replace on the bench

- **Friction.** MM-Hand measured 0.21 for plain PTFE tube, 0.12 for a spring tube and 0.09 for Shimano housing, all with 1 mm Dyneema. A catheter study found 0.04 for UHMWPE in medical PTFE. None used a 0.5 mm line in 2 x 1 mm sheath.
- **Line stiffness** (8000 N) is a guess. The line material is not chosen.
- **Splay and opposition geometry** in this sizing study uses a 20° sweep, 96 mm reach and a spring force that doubles. These assumptions are for sensitivity analysis only.
- **Pad force** uses the worst joint, so it reads low where a joint rests on its stop. No glove stiffness, gravity or speed.

## First measurements and limits

Pull the finger through the intended sheath with a force gauge, starting without the glove. Record cable travel, tension in both directions and return error. Repeat with the white cover and with different cable bends. The curves in this study assume a 1.25 m route with no load-dependent bending or housing compression.

- Never use a calculated torque percentage as a guaranteed force or current limit. The strength of the line anchors, printed pivots and sheath seats remains unknown. Start with the [passive test](../return_tuning/).
- Ten STS units draw a nominal 5 A at rated load or 20 A at stall at 6 V. See [power design and limitations](../electrical/README.md). Protect against restarting under load. Cutting power alone may leave the hand closed.
- Use separate adapters for SCS and STS. Their register maps and byte order differ. Verify each servo model, voltage, ID and direction on its own.
- The 12 V STS3215 variant uses the same plug. Neither a 12 V source nor a fully charged 2S battery at 8.4 V belongs on a C001 bus.

## Where published data disagree

| Item | Conflict | Used here |
|---|---|---|
| SCS0009 feedback | Seeed lists current; Feetech's sheet lists load, position, speed, voltage and temperature | no current |
| SCS0009 rated torque | 0.7 at one reseller, 0.75 in Feetech's sheet | 0.75 |
| SCS0009 sensor | Seeed says both "encoder" and "potentiometer"; Feetech says carbon-film, 100,000 cycles | potentiometer |
| STS3032 length | 23.2 mm on Feetech's C001 page, 32 mm in the sheet it links; Babsco lists a 23 mm body, 32 mm long | measure before CAD |
| STS3032 supply | 4.8-6 V in the 2020 sheet, 4-7.4 V at Babsco | 6 V |
| STS3215-C044 (1:191) | OpenELAB 27.4 stall / 9 rated; Feetech 16 / 5.2 | not selected |

## Sources

Feetech: [SCS0009 sheet](https://files.seeedstudio.com/products/Feetech/SCS0009-Specifications.pdf) ·
[STS3032-C001 page](https://www.feetechrc.com/6v-45kg-magnetic-code-360-degree-serial-bus-steering-gear.html) ·
[STS3032 sheet](https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391772539739757769932408.pdf) ·
[STS3032-C001 2020 sheet](https://www.feetech.cn/Data/feetechrc/upload/file/20200611/6372749220559698399729459.pdf) ·
[STS3215-C001 sheet](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf) ·
[ST-3215-C044 sheet](https://akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf)

Hiwonder: [HX-30HM](https://www.hiwonder.com/products/hx-30hm) · [HTS-20H](https://www.hiwonder.com/products/hts-20h)

Prices: [Seeed SCS0009](https://www.seeedstudio.com/Feetech-SCS0009-Servo-p-6535.html) ·
[Seeed STS3215-C001](https://www.seeedstudio.com/STS3215-19kg-cm-7-4V-Serial-Servo-p-6338.html) ·
[OpenELAB SCS0009](https://openelab.com/products/feetech-scs0009-ultra-compact-servo) ·
[OpenELAB STS3215-C044](https://openelab.io/products/feetech-sts3215-c044-servo-7) ·
[Babsco STS3032-C001](https://shop.babsco.com/feetech-sts3032-4-5kg-compact-smart-servo-c001) ·
[Babsco STS3215-C001](https://shop.babsco.com/products/feetech-sts3215-c001-19-5kg-standard-smart-servo-7-4v).
Seeed prices come from its own product PDFs and search listings; its live pages blocked the check, so confirm stock. Shipping and duty are extra.

Friction: [MM-Hand, Fig. 9](https://arxiv.org/pdf/2604.17245) · [catheter robot](https://pmc.ncbi.nlm.nih.gov/articles/PMC12308731/)

Rerun: `python study.py` (about 2 s, rewrites `results.json`).
