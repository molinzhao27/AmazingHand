# Cheaper springs for the four spread cartridges

**Try one $3.15 pack of ten before paying $32.16 for the four Lee springs.** The cheap spring has no published rate, so it is a gamble until it passes the hang test below. No CAD changes and no new parts to print.

**Nothing here was bought, measured or fitted.** Prices were read on 2026-12-29, before tax and shipping.

| Option | Price seen | For four | Published rate | On paper |
|---|---|---:|---|---|
| Lee LC 026E 12 M, music wire (current) | [$8.04 each, 1–19](https://www.leespring.com/product/compression-spring-lc026e12m-music-wire) | $32.16 | 0.473 N/mm | Pass |
| **Try first:** 0.7 × 9 × **35** mm, spring steel, 10 pieces | [eBay 204235423105, $3.15](https://www.ebay.com/itm/204235423105) | $3.15 | **None** | Unknown, test it |
| **Fallback:** Century 71041CS, music wire | [$7.49 each, in stock](https://www.mwcomponents.com/shop/71041cs) | $29.96 | 0.49 N/mm | Pass |
| SPEC C0360-026-1500-M, music wire | [$32.29 a pack](https://www.govets.com/spec-510-g3305570.html), listed as both 10 and 15 pieces | $32.29 | 0.49 N/mm | Pass, no saving |
| uxcell 0.7 × 9 × 35 mm, 304 stainless, 50 pieces | [eBay 168869625529, $16.99](https://www.ebay.com/itm/168869625529) | $16.99 | None | Same test, likelier to sag |
| SPEC C0360-026-1500-S, stainless, 10 pieces | [Zoro, $17.29 or $19.39](https://www.zoro.com/spec-compression-spring-stainless-steel-pk10-c03600261500s-c03600261500s/i/G3305659/), two readings | $17.29–19.39 | 0.41 N/mm | **Fail** |
| Lee LC 026E 12 S, stainless | [$8.04 each](https://www.leespring.com/product/compression-spring-lc026e12s-stainless-steel) | $32.16 | 0.385 N/mm | **Fail** |

- **eBay and Zoro prices come from search results.** Both sites blocked a direct read. The $3.15 may belong to another size in that listing. Shipping, seller location and delivery time are unknown. Check the total for **0.7 mm wire, 9 mm outside, 35 mm long** before ordering.
- **Amazon:** the [0.7 × 9 × 40 mm ten-pack](https://www.amazon.com/dp/B0DP9RGYGN) and the [Lee stainless five-pack](https://www.amazon.com/dp/B000FOBA3C) showed no active offer. I found no Amazon spring to recommend.
- **Pick 35 mm, not 40.** At 40 mm almost no coil count gives both the right preload and enough travel.

## Force and travel against the current spring

Same model as [travel.py](../short_lanes/travel.py). The worst lane is index side with high friction, which pulls 9.17 N. At least 1 mm should be left.

| Spring | Rings | Normal pull | At the 7 mm stop | Worst travel left, 150° servo | Same, spring 10% soft |
|---|---:|---:|---:|---:|---:|
| Lee 12 M (current) | 2.0 mm | 7.6 N | 10.2 N | 1.0 mm | 0.5 mm |
| Century 71041CS, SPEC M | 1.5 mm | 7.6 N | 10.3 N | 1.2 mm | 0.7 mm |
| SPEC S, stainless | 4.2 mm | 7.5 N | 9.8 N | **0.3 mm** | **-0.3 mm** |
| Lee 12 S, stainless | 5.3 mm | 7.5 N | 9.6 N | **-0.1 mm** | **-0.7 mm** |

- The current Lee spring also drops below 1 mm if it comes at the soft end of its tolerance. Measure whichever spring you use.
- SPEC says its stainless spring should stay longer than 20.54 mm in normal use. Here it would work at 19.8 mm and could sag.
- With a 120° servo and normal friction, every spring in the table leaves about 4.1 mm.

## Test the cheap spring

No screening jig is needed. The cartridge you have to print anyway does the job: print `spread_lane_first` from [short_lanes](../short_lanes/). Its rings stack to 5.5 mm, enough for every passing spring. You also need calipers, a scale and a water bottle to hang. Wear eye protection.

1. **Sort.** Keep springs 8.8–9.3 mm outside, 0.66–0.74 mm wire and 34–36 mm long. Count every coil, ends included: about **8¼ to 10¾** for spring steel, **7½ to 9½** for stainless. Outside that, do not bother testing.
2. **Set the hold.** Build the cartridge as in the short lanes README and hang weight from the drum line. Start with 3 mm of rings. Change them until the puller starts to move at about **705 g** (690–745 g). More ring raises it.
3. **Check the rate.** Add weight until the puller reaches the **5 mm notch**. That must take **240–342 g more**. Less means too soft, so travel runs out. More means too stiff, so it can pass 12 N at the stop.
4. **Check for sag.** Hang enough to hold it on the 7 mm stop, roughly 1.0–1.2 kg, overnight. Repeat steps 2 and 3. The hold must still be 690 g or more **without adding rings**, and the free length may shrink by no more than 0.5 mm.
5. Do all four springs, each in its own cartridge. Label them.

`python screen.py --hold 715 --at5 1010 --ring 4 --od 9 --wire 0.7 --coils 8.5` turns the readings into pass or fail. Friction in the cartridge blurs the readings, so take each one three times.

**If fewer than four pass, buy the Century springs** and set them the same way, starting with 1.5 mm of rings.

## Limits

- Coil counts come from the textbook rate formula. It matches the three published rates checked to within 5%.
- At the 7 mm stop the cheap spring sees about 700–800 MPa. That is high for unspecified wire, which is why the overnight test decides. The sag limits are my choice, not a maker's figure.
- The test says nothing about fatigue, friction in the real line or the unchosen 9.6–12 N break loop. The unpowered-only rule stays.

## Files

`screen.py` does the checks and writes [report.json](report.json). `test_screen.py` checks it against the current travel file.
