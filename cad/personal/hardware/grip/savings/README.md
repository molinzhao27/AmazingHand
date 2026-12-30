# Cheaper purchase paths for the ten-motor bottle hand

**The core drops from $250 to $227, but I found no honest $200 basket from an empty parts drawer.** Almost all of the saving is in the electronics, $119 to $96. It keeps all ten motors, both fused 5.5 V banks, the relay that needs START after every cutoff, the latching stop and the plug disconnect.

December 2026 prices, before tax and shipping. Nothing was bought, built or powered. Nothing outside this folder changed.

| Core parts | Low | High | Low against $200 |
|---|---:|---:|---:|
| [Economy list](../economy/README.md) | $250.32 | $304.25 | +$50.32 |
| **Recommended swaps** | **$227.19** | **$258.81** | **+$27.19** |
| Plus options A, B and C below | $214.18 | $237.59 | +$14.18 |
| Plus A, B, C, and spare M2 and M3 screw kits | $198.10 | $221.51 | -$1.90 |
| Recommended, if you own the brick, both cables and both screw kits | $198.38 | $230.00 | -$1.62 |

The last two rows need parts I cannot assume are spare. They are also only core parts, see [Still unfilled](#still-unfilled).

## What to swap

Most of it is one order from [Skycraft Surplus](https://skycraftsurplus.com/), Florida. I read its product pages today and they show live stock.

| Row | Swap | Price | Change, low |
|---|---|---:|---:|
| P2 | [12 V 5 A adapter](https://skycraftsurplus.com/products/12-volt-dc-5-amp-regulated-switching-adapter.html), 898 in stock | $9.95 | -$9.45 |
| P16, P17 | Three 40 ft rolls of 20 AWG wire: [red](https://skycraftsurplus.com/products/20awg-pvc-jacketed-stranded-hookup-wire-red-40ft.html), [black](https://skycraftsurplus.com/products/20awg-pvc-jacketed-stranded-hookup-wire-black-40ft.html), [blue](https://skycraftsurplus.com/products/20awg-pvc-jacketed-stranded-hookup-wire-blue-40ft.html) | $14.37 | -$7.59 |
| P15 | [120 x 80 mm board](https://skycraftsurplus.com/products/4-11-16in-x-3-1-8in-12x-8cm-protoboard-double-sided.html), the drawn size | $2.95 | -$2.50 |
| P3, P4 | [Mains cord](https://skycraftsurplus.com/products/18-3-replacement-iec-power-cord-3-foot-length.html) and [USB cable](https://skycraftsurplus.com/products/usb-a-to-micro-usb-cable-1-meter-3-3-foot-white.html) | $2.78 | -$3.99 |
| P7 | [Omron G2RL-1A-E relay](https://www.digikey.com/en/products/detail/aratas-formerly-omron-components/G2RL-1A-E-DC12/368853), DigiKey | $4.06 | -$1.17 |
| P8 | [Latching stop button](https://skycraftsurplus.com/products/spdt-latching-emergency-stop-switch-with-leds.html), 90 in stock. The old $9.49 listing was unconfirmed | $8.95 | -$0.54 |
| P6 | [2.5 mm jack](https://www.digikey.com/en/products/detail/tensility-international-corp/54-00152/9829988) to match the new brick | $4.40 | +$0.15 |
| Others | Real prices in place of allowances, and parts moved to DigiKey | | +$1.96 |

This also cuts the order from about 17 sellers to 11, which should save postage. Skycraft only shows postage at checkout. One search result put DigiKey ground at $6.99.

## Check before relying on it

1. **Brick.** The photo of its label shows a cULus Listed mark, file E329462. I could not look the file up. Check it in [UL Product iQ](https://productiq.ulprospector.com/) and match the label on arrival. The maker, voltage tolerance and overload behaviour are not published, so repeat the supply tests in the [power notes](../power/README.md). If any of this fails, buy the Mean Well at $19.40 **and** the original 2.1 mm jack.
2. **Wire.** Run each 18 AWG link, including the board buses, as **two 20 AWG strands side by side**. That is more copper than one 18 AWG wire. It still changes the drawing, so the power owner should agree. If not, keep both old packs (+$7.59).
3. **Relay.** Rated 16 A at 24 V DC, and it has margin to pull in. Its pins are laid out differently, so drill for the new part.
4. **Jack.** 6 A instead of 7.5 A, above the 5 A brick and fuse.
5. **Stop button.** Use its normally closed contact, and prove that it opens.

If Skycraft sells out, the listed fallbacks bring the core back to $251.79.

## Optional, each with a cost

| | Saves | What you give up |
|---|---:|---|
| **A** [Momentary mushroom stop](https://skycraftsurplus.com/products/red-mushroom-pushbutton-switch-switchboard-spst-nc.html), $5.95, 18 in stock | $3.00 | No lock-out. Motors still stay off until START |
| **B** [TRICARE textured white gloves](https://business.walmart.com/ip/TRICARE-Medical-Latex-Exam-Gloves-Small-Disposable-100-Count-White-Powder-free-5-5-Mil/2122439525), box of 100, $9.98 | $4.01 | 0.14 mm film, slightly thicker than the glove study. Price from a search result |
| **C** [Raspberry Pi Pico](https://www.adafruit.com/product/4864), $4.00 | $6.00 | New pin map and firmware, one fewer optional thermistor |

I left all three out of the recommendation.

## Still unfilled

| Gap | Cost |
|---|---:|
| **Missing from the economy list:** ten M4x25 screws and nuts for the wrist combs | $16.90 from Skycraft in packs of 90 and 25. Singles from a hardware store should be far cheaper, but I have no verified price |
| Ten M4 washers | Not priced |
| Open supplements, stage 6 | $31.07-63.96 |
| Tests, stage 7 | $12.00-38.59. A [$5.48-5.99 luggage scale](https://www.walmart.com/ip/Digital-Luggage-Scale-110lbs-Hanging-Baggage-Scale-Backlit-LCD-Display-Portable-Suitcase-Weighing-Scale-Travel-Weight-Hook-Strong-Straps-Travelers/17074158623) could trim $2.52 from the low end |
| Tax, postage, import duty on Waveshare motors | Not priced |
| **Recommended core plus every priced gap** | **$287.16-378.26** |

## Looked at and rejected

- **Cheaper regulators:** [ValueHobby's 7 A unit](https://valuehobby.com/7a-ubec.html) is $6.30 and in stock, but the page gives its output only as "4.75V-5.75V". At 4.75 V it is below the motors' minimum. Two would save $3.38 if the seller confirms it can be set to 5.5 V. Keep the Tempest. Its site returned errors when I rechecked, so the $7.99 rests on the economy list. Fallback: [Cobra 5.5 V 6 A](https://gravesrc.com/indc-ubec-6a-cobra-6a-switching-ubec/), $9.99.
- **Motor packs:** the ten-packs of MG90S I found were $35-44. Waveshare's six cost $15.54. One shop shows four MG996R for [$17.29](https://rcdronegood.com/products/deegoo-fpv-mg996r-55g-metal-gear-digital-servos-4-pack/), $2.67 less, but I could not vouch for the seller.
- **One pin kit for both sizes:** suitable kits were about $17.50, more than the two packs at $16.38.
- **PTFE tube:** no cheaper verified 10 m roll. A 1 m top-up is listed at [$1.09 on AliExpress](https://www.aliexpress.com/item/32730855848.html), with size and postage unconfirmed.
- **ESP32 clones:** single boards from US sellers were about $9, and the $5-6 ones were import listings without a postage price.
- **AliExpress stop button at $1.75:** postage and contact unconfirmed.
- **Skycraft's $0.99 inline jack:** no current rating. **Its red/black zip wire:** 25 ft minimum, so no saving.
- **5 % resistors:** too loose for the bank voltage sensing.
- **Other surplus shops:** All Electronics has closed. MPJA's address now leads to Skycraft. Electronic Goldmine and Jameco blocked my page reads.

## Use the numbers

[deltas.csv](deltas.csv) uses the economy columns and row ids, plus `set`, `fallback_link` and `fallback_usd`. Replace matching rows with the `base` set. `gap` adds the missing M4 row. The sets `stop`, `glove`, `pico` and `scale` are optional. All totals are in [totals.json](totals.json).

```sh
python savings.py                          # rebuild totals.json
python savings.py --bom base > merged.csv  # merged list, economy columns only
python -m pytest -q                        # 5 checks, under a second
```

The merged list runs through the economy `total.py` and gives the same $227.19. `basis` marks each price as a page I read or a search result. Search prices can be old, so confirm them in the cart.
