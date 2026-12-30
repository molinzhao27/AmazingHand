# What the optional motor-free station adds

**About $37 with ordinary shop leftovers, about $90 buying everything.** Tools add $8 to $24. This is on top of the [covered hand and wrist](../order/README.md), for the [two-slide station](../station/README.md) at commit 8482969.

| USD, before tax and shipping | Leftovers and saved bottles | Buy everything |
|---|---:|---:|
| Station material | **$37.32** | **$89.80** |
| Tools, if not borrowed | $8.00 | $23.97 |
| Station and tools | $45.32 | $113.77 |
| Covered hand and wrist, from the order | $91.27 | $130.67 |
| Hand, station and tools | $136.59 | $244.44 |

Every line, source and assumption: [costs.csv](costs.csv). Printer filament is left out.

- **The low column still buys** the plywood, the stud, the two M6 release pins and a hanging scale. It assumes you have loose wood screws, a straight batten, a 6 mm ply offcut, cord, glue and eleven empty bottles. Nobody has checked that you do.
- **The high column is not a ceiling.** It combines search snippets, old coupons and estimates. Confirm each price and dimension in the shop.

## A smaller cutting plan

Use [the compact drawing and cut order](small_sheet/README.md) for all 28 blanks. It needs a square **603 × 1212 mm or larger** sheet, 11.4–12.4 mm thick. Check the actual panel and kerf before cutting. A [common project panel](https://www.homedepot.com/p/202093791) clears those plan dimensions by very little. The original [sheet drawing](../station/sheet.dxf) needs 610 × 1214 mm and will not fit that size. Use the station drawings for slots, holes and finishing.

The budget carries the earlier $31.31 allowance for a larger 4 ft square panel. Check local prices before choosing by size. A smaller panel can cost more. Use both the [cut replay](small_sheet/layout.py) and the [detailed parts list](costs.csv).

## Already paid for

- **Tube and braid:** the order's 10 m of tube covers the station's 3.23 m and the later desk's 5.57 m. That leaves 1.2 m for guides and mistakes. The braid is a 100 m spool.
- **M3 screws:** try the order's assortment first. If you build the motor desk later, it needs the same sizes again.
- **Hanging scale and clamps:** these are T1 and T5 in the order. Buy them once.
- **Forks and wheels:** print [first_wheel](../fixture/plates/first_wheel.3mf) once and [idler_batch](../fixture/plates/idler_batch.3mf) twice. That gives 11 pairs, one spare, 78 g.

## Weights and guards

- **Weigh** saved 500 ml bottles with tap water on the hanging scale, cord and hook included. No sand is needed at the station's no-load test masses.
- **Hook:** tie the line to the bottle neck, or use one S-hook for about $1.
- **Guards** are in the wood and screw lines. Keep the collar, fences and weight catch.

## Open points

- #8 inch screws are up to 3.5 mm longer than the drawn metric ones. Check that no tip comes through before driving them.
- C-clamps must open 24 mm plus the desk top. The $3.99 price is from a coupon that ended in October 2025.
- Drill, saw, bits, caliper, eye protection and driver are assumed borrowed or owned, as in the order.
- This is a price list only. **It gives no permission to load the station.** Its own [limits](../station/README.md) stand.

`python check_cost.py` adds up the list and checks it against the screw, tube, plate and cutting lists.
