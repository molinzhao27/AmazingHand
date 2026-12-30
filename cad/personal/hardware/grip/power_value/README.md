# Cheaper electrical basket

**The electrical parts can drop from $106.57–138.68 to $101.83–113.03, from four sellers instead of ten.** The low end barely moves, by $4.74. The high end falls $25.65, mostly by settling on parts already in the plan instead of dearer alternatives. I found no large safe saving in the parts themselves.

December 2026 prices, before tax and postage. Nothing was bought, built, powered or added to a cart. The [shopping checklist](../order/shopping.html) uses this basket and the [G2RL layout](installed/layout.svg). The original G2R remains an alternative in the [power study](../power/README.md). Keep the K1 drawings matched to the relay you receive.

[Whole basket with links](basket.csv) · [Options](options.csv) · [All results](totals.json)

## What to change

| Part | Now | Proposed | Change, low |
|---|---:|---:|---:|
| Mains cord, [18 AWG, 10 A, 3 ft](https://skycraftsurplus.com/products/18-3-replacement-iec-power-cord-3-foot-length.html) | $3.82–6.00 | $1.79 | -$2.03 |
| USB cable, [1 m with data](https://skycraftsurplus.com/products/usb-a-to-micro-usb-cable-1-meter-3-3-foot-white.html) | $2.95 | $0.99 | -$1.96 |
| Relay, [Omron G2RL-1A-E DC12](https://www.digikey.com/en/products/detail/aratas-formerly-omron-components/G2RL-1A-E-DC12/368853) | $5.16–7.00 | $4.06 | -$1.10 |
| Same Mean Well brick, [DigiKey](https://www.digikey.com/en/products/detail/mean-well-usa-inc/GST60A12-P1J/7703712) | $19.40–23.05 | $18.60–19.40 | -$0.80 |
| Same ESP32 board, DigiKey | $10.20–10.21 | $10.00–10.21 | -$0.20 |
| Same START button, DigiKey | $1.49–1.89 | $1.89 | +$0.40 |
| Plug strips, [real price](https://skycraftsurplus.com/products/pack-of-10-40-pin-1-x-40-header-connector.html) for an allowance | $1.00–3.50 | $1.95 | +$0.95 |
| Same STOP button and board, Skycraft only | $11.90–23.24 | $11.90 | $0 |

The cord, cable and relay swaps come from the earlier [savings study](../savings/README.md). They are now on the order sheet. The first two were rechecked today and are in stock. **They save nothing if you already own both cables:** the order list's stocked-workshop case falls by only $1.70 at the low end.

The full horizontal build goes from $271.48–411.57 to $266.74–385.92.

**Postage is probably the bigger saving.** Six fewer named sellers is worth about $30 if each charges $5. That $5 is an illustration. Only DigiKey's rate was found ([$4.99](https://www.digikey.com/en/help-support/delivery-information/delivery-time-and-cost), an old snapshot), so compare totals at checkout.

## Fix this when wiring

The [wire kit](https://bntechgo.com/bntechgo-22-gauge-silicone-wire-kit-ultra-flexible-7-colors-each-10-ft-high-temp-200-c-600v-22-awg-silicone-wire-60-strands-of-tinned-copper-wire-stranded-wire-for-model-battery/) supplies brown for bank B. The [wire list](installed/wires.csv) calls for 1.41 m of the available 3.05 m. Never join red and brown.

## What stays the same

Ten separate channels, both 5.5 V banks, all seven fuses, 3.3 V control, the sealed Mean Well brick, the latching STOP, and START after every cutoff. Only the relay affects the electrical results:

| Check | Present relay | G2RL-1A-E | Limit |
|---|---:|---:|---:|
| Brick current, full hold plus one large motor starting | 4.22 A | 4.33 A | 5 A |
| Lowest servo voltage while starting | 4.87 V | 4.87 V | 4.8 V |
| Contact rating | 16 A at 30 V DC | 16 A at 24 V DC | above the 5 A fuse |
| Coil voltage, worst case | 10.4 V | 10.4 V | at least 8.4 V |
| Space on the board | 29 × 13 mm | 29 × 12.7 mm | 29 × 13.5 mm |

Use the [board layout](installed/layout.svg), [wire schedule](installed/wires.csv), [small parts](installed/components.csv), [connections](installed/wiring.svg), [pins](installed/pins.csv) and [calculation](installed/report.json). The panel drilling and connector positions are unchanged. **The pin holes differ, so drill from the G2RL drawing:** coil 1 (+) and 8 (−), 12 V in on 3 and 6, out on 4 and 5. The coil has no polarity of its own, but D2's band must be at pin 1. These numbers are not for the G2R. See [relay pins and small parts](../power/README.md#relay-pins-and-small-parts). Two large motors starting during a full hold still overload the brick, at 5.4 A (5.2 A now). Keep the one-move-at-a-time rule.

## Test on arrival

No servo connected for 1 to 4.

1. **Cord:** find the UL mark and check for a snug fit. Otherwise do not use it.
2. **USB cable:** the computer must see the controller. A charge-only cable fails.
3. **Relay, loose:** pins 1 to 8 read about 360 Ω. Pins 3 to 6 and 4 to 5 are joined. Pins 3 to 4 are open. Its working tests are steps 2 and 3 of the [power bring-up](../power/README.md#before-all-ten-motors). It cannot close with the shipped firmware, and that is intended.
4. **Relay contact, during bring-up step 4:** with 4 A through it, at most 0.4 V across it. Then switch both regulators on 20 times and confirm it opens each time. Their switch-on surge is not published.
5. **Plug strips:** no current rating is published. Pass 2.3 A through one mated servo plug. Reject it above 37 mΩ, or if it gets hot.
6. Follow the [power bring-up](../power/README.md#before-all-ten-motors) in order from step 1. Never jumper the permit or a switch.

## Looked at and rejected

| Idea | Why not |
|---|---|
| **Sealed adapters straight to the motors, one per bank** | The plug must stay between 5.70 and 6.00 V, about ±2.6 %. No such adapter turned up. Mean Well's [5 V model](https://wellforces.com/products/mean-well-gst60a05-p1j-power-supply-30w-5v) is ±5 % and too low. Two with cords also cost $42.38, against $36.37 for the brick, cord and regulators. |
| **Mean Well plug-in wall unit** | It needs no cord, but [SGA60U12](https://www.bravoelectro.com/sga60u12-p1j.html) is $25–31. |
| **Other branded 12 V 5 A bricks** | [FSP](https://www.digikey.com/en/products/detail/fsp-technology-inc/FSP060-DHAN3/15713274) is about $23. [Adapter Technology](https://www.digikey.com/en/products/detail/magic-power/ATS065T-P120/22463766) at $12.00 showed zero US stock. It would save $6.60, so recheck it, including plug, tolerance and overload behaviour. |
| **Cheaper relay, Omron G5LE, $1.53** | Saves $2.53 more, but is rated 8 A instead of 16 A and overlaps the ESP32 on the drawn board. |
| **Soldered fuses, no holders** | [Littelfuse 251](https://www.digikey.com/en/products/detail/littelfuse-inc/0251003-MXL/700737) is $1.06 each. About $1.90 saved, and every blown fuse needs a soldering iron. |
| **Other 5.5 V regulators** | $12.90 and up for units with a 5.5 V setting, against $7.99. |
| **Ready-made servo boards** | They add cost, since the ESP32 already drives ten channels. The common type feeds all motors from one shared supply, losing the banks and separate fuses. |
| **NodeMCU-32S, $7.99** | Saves $2.01 and could ship with the Waveshare motors. One Waveshare page calls it discontinued, and I could not check its pins. |

**Wire option:** three Skycraft rolls of 20 AWG cost $1.89 more but remove a fourth seller. Choose them only if BNTECHGO charges more than $1.89 postage. The wire is stiffer in the moving loops, and both banks become red, so every bank wire needs a tag.

## How sure are the prices?

- **Read today, with stock shown:** cord, USB cable, STOP, board, plug strips, and the Mean Well at $19.40 from [Bravo Electro](https://www.bravoelectro.com/gst60a12-p1j.html).
- **Search snapshots, not confirmed live:** every DigiKey price, including the $18.60 brick and the relay. Relay snapshots ran from $2.93 to $4.06, and I used $4.06.
- **Regulators:** the maker's site returned an error today. A snapshot shows $7.99 on sale, $9.99 regular. [RC Dude](https://rcdude.com/tempest-switching-bec-2-8s-6a.html) lists them at $9.99.
- **Wire kit:** price read today, no stock shown.
- **Still allowances:** resistors (now 30, with four more 1k: two bleeders and two spares; allowance unchanged), diodes, heat shrink and ties. Skycraft's two sizes of heat shrink come to $2.88 before ties.

## Calculator

```sh
python value.py --price K1=3.10,PS1=19.40    # real cart prices
python value.py --own CORD,USB --postage 5   # leave out what you have, add postage per seller
python value.py --with wire20                # try an option
python value.py --check                      # is totals.json current
python -m pytest -q test_value.py            # 13 checks
```

It runs the [power model](../power/power.py) with the new relay and does not edit it. A price for a multi-part row is for the whole row.

## Sources

[Omron G2RL](https://omronfs.omron.com/en_US/ecb/products/pdf/en-g2rl.pdf) (16 A at 24 V DC, 360 Ω coil, pulls in by 70 %, 100 mΩ at most, 29 × 12.7 × 15.7 mm) · [Omron G5LE](https://omronfs.omron.com/en_US/ecb/products/pdf/en-g5le.pdf) (8 A at 30 V DC, 22.5 × 16.5 mm) · [Littelfuse 251](https://www.pdp8online.com/mfm/board/datasheets/Littlefuse_0251003_MXL.pdf) · loads and limits from the [power design](../power/README.md).
