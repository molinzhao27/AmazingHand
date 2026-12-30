# Lean parts list for the ten-motor bottle hand

**$200 is not reachable from an empty parts drawer.** The core parts come to **$250 at the lowest prices found**, or $304 at the higher ones. Items that open designs still need add $31–64, and tests add $12–39. All figures are before tax and shipping, December 2026. Nothing has been bought.

The list keeps all ten motors, two fused 5.5 V banks, the relay cutoff, the plug disconnect and the four equalizers. The arm and filament are left out. No price here shows that the hand will hold the 530 g bottle.

| Stage | Low | High |
|---|---:|---:|
| 1 Hand: pins, M2 kits, braid, elastic, tube | $58.51 | $58.51 |
| 2 Cover: glove box, 3 mm foam | $20.48 | $28.48 |
| 3 Motors: 4 MG996R, 6 MG90S | $35.50 | $50.18 |
| 4 Controller, power, protection, wire | $119.16 | $149.71 |
| 5 Desk: M3 kit, break-link lead and line | $16.67 | $17.37 |
| **Core** | **$250.32** | **$304.25** |
| 6 Supplements still open | $31.07 | $63.96 |
| 7 Tests | $12.00 | $38.59 |
| **Everything** | **$293.39** | **$406.80** |

## Ways to get lower

| If you have | Core, low |
|---|---:|
| Your own 12 V 5 A brick and cord that pass the checks | $227.10 |
| That, plus a small momentary stop button | $218.61 |
| That, plus a USB cable and enough M2 and M3 screws left from the arm | $199.58 |

The last row still leaves out stages 6 and 7. The small stop button (E-Switch PS1024B) is in the maker's datasheet as normally closed. I found no US listing, so its $1–2 is a guess. The relay still keeps the motors off after it is released, but the big latching button is easier to hit. I kept the big one in the list.

## Reductions already taken

- One 3 × 12 mm pin pack serves the equalizers and the thumb: saves $5.89. One pin must be cut to 10 mm and chamfered.
- One 18 AWG pair also replaces the 20 AWG wire: saves an $8.48 pack.
- Cheaper sources for the same jack and fuse holders: about $1.50 less.
- White 3 mm foam at $6.49, against $10.96 on the first shopping list.

## Costs the earlier lists missed

- **Tube:** the 14 rough cuts add up to 5.57 m, so one 5 m roll is too short. Two rolls, +$7.39.
- **Mains cord and USB cable:** the brick has no cord. +$6.77.
- **Wire:** real packs cost $21.96. The power list allowed $6–10 and assumed some stock.
- **Glove:** the smallest pack found is a box of 100, $13.99. It is ivory, not pure white.

## Savings I rejected

- **One 5 V supply instead of the brick and regulators.** With normal tolerance and wire loss it can fall below the motors' 4.8 V minimum. Open-frame versions also expose mains wiring.
- **One regulator.** A single 6 A unit is exceeded when a large motor starts during a full hold.
- **Self-resetting fuses.** Their resistance drops a starting motor to about 4.2 V.
- **Unbranded 12 V bricks.** Cheaper, but I could not confirm their safety listing.

## Settle before ordering

1. **Rack screws.** The rack draft uses 104 M3×16 and the M3 kit is listed with 30. Using 30 or fewer would save $7.78.
2. **M3 kit.** Counts of the 25 and 30 mm lengths are not confirmed. The rack needs 30 and 20.
3. **M2×6 screws.** The rack needs heads no taller than 1.3 mm. The socket-head kit will not fit. Check the screws that come with the motors.
4. **Side locks.** Four M3×4 cone-point screws hold the fingers sideways in the bottle grip. They are $6.79 and count as a supplement until that design is merged.
5. **Motors.** Buy one of each first. Waveshare ships from abroad, so freight and duty may erase its price advantage. US stock costs $14.68 more for all ten.
6. **Shipping.** The lowest prices are spread over many shops. Compare delivered totals. Putting ESP32, jack, relay, fuses, holders and START in one distributor order will usually beat chasing each low price.

## How sure are the prices?

`basis` in [bom.csv](bom.csv) says where each price came from.

- **Page read today:** pin kit, foam, regulators, USB cable, 22 AWG wire.
- **Search snapshot:** seen in search results, some undated. The mains cord price dates from 2021.
- **Repo snapshot:** copied from the existing [shopping list](../../../shopping/budget/README.md). Amazon blocked rechecks, so confirm these in the cart.
- **Unconfirmed listing:** the $9.49 stop button. The high figure is a $17.79 Dayton button at Zoro.
- **Allowance or estimate:** no listing behind it.

The rack, glove and side-lock quantities come from drafts not yet on `main` and may change. A soldering iron, printer and hand tools are assumed.

## Change it

```sh
python total.py                      # rebuild totals.json
python total.py --drop P2,P3         # what if I own the brick and cord
python total.py --set S7=12          # what if the plywood costs 12
python total.py --check              # is totals.json current
```

`low_usd` and `high_usd` are per pack. `status` is `core`, `open` or `test`.
