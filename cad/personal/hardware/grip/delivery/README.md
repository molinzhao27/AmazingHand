# Print sequence for the right hand

[First card](../first_card/first_print.pdf) · [Checklist](../order/shopping.html) · [Machine-readable project list](projects.csv) · [Geometry and quantity checks](../reconcile/README.md)

Use **Anycubic Slicer Next → Open project** with the Kobra X 0.4 mm profile. Confirm PETG, plate, nozzle, bed and brim, then slice and inspect the layers. Preserve each project's walls, orientation, support settings and blockers. Leave traditional timelapse off. Times are estimates from the slicer. The shopping totals exclude filament. There is no G-code in the projects.

## Start here

1. **Print only the [5 g lip and pin coupon](../first_print/plates/1_lip_coupon.3mf).** Follow the [one-page card](../first_card/first_print.pdf). The test uses a 2 × 12 mm smooth pin, 0.50 mm PE braid and 1 mm elastic. Stop if a cord binds or the wall marks, cracks or lifts. Do not drill the cord tunnels.
2. After a pass, [print the index](../first_print/plates/2_index_finger.3mf). Follow the [dry finger test](../first_print/README.md). Test both lines by hand. Check that the finger opens when released.
3. Before multiplying parts, read [the lip tests](../lip_trial/README.md), [wrist](../wrist/README.md) and [hand assembly](../kit/README.md). The destructive test is three separate batches. The port sample uses a cap from the heel adapter project. Keep the adapter and caps. Stop on a failed proof or blocked tube.

## Later options

| Stage | What to select | Guide |
|---|---|---|
| 04 | Keep the three sound index links and print eleven, or replace all fourteen. Always use the six-wall bases. Choose one palm core. The thicker insert moves the foam 1.6 mm toward the bottle. | [Part map](../kit/README.md) · [Palm](../pad/README.md) · [Insert check](../study/README.md) |
| 05–06 | Both fixtures need the slotted stand. Only the horizontal bench needs the three guide combs. Keep the heel adapter from stage 03. | [Assembly](../bench_fit/README.md) · [Fourteen lines](../bench_fit/lines.csv) |
| 07 | Separate motor-free station only. Print one first fork and two batches. Keep one spare pair. Use the ten station routes. | [Two slides](../station/README.md) · [Cut order](../station_cost/small_sheet/README.md) |
| 08 | Label the mirrored splitter for the index before removing it. Three standard splitters serve the other fingers. Use five M3×30 per unit on this rack. | [Pulley guide](../equalizer/README.md) · [Release tests](../release_check/README.md) |
| 09 | Desk only. Stop after the first two rack samples. The eleven runs include all six small drive sets and both beam batches. | [Rack sequence](../rack_print/README.md) |
| 10 | Choose either spring or elastic lanes. Each prints one hood. Print the two thumb hoods separately. Skip the older five-hood set. | [Springs](../short_lanes/README.md) · [Elastic trial](../spread_tune/README.md) |
| 11 | Unpowered panel fit only. Keep the ESP32 in dry mode. | [Wiring review](../drive_audit/README.md) |

**Breakaway tongues** are specific to the measured batch of lead. The two [refill plates](../refill/README.md) are examples. Confirm the widths and number of each before printing. Regenerate the manifest if you change a plate. No tongue or spring is qualified for a powered test.

**Skin.** Use the [finger patterns](../contact_pads/templates_letter.pdf), [palm template](../pad/pattern/palm_face_letter.pdf) and [glove card](../glove/test_card.pdf) with printing set to actual size. Follow the instructions for the index replacement on page 3. Test movement with loose cords before tensioning. Leave the motors off.

**Status.** A stage is a list of candidate parts. The sequence does not authorize moving past a failed check. Even the upright test ends at an empty bottle. Read the [bottle results](../study/README.md) before spending money on the drive system.

## Rebuild the offline pack

From `cad/personal` with the project environment and Pandoc available, run `python -m hardware.grip.delivery.plan` and `python -m hardware.grip.delivery.build`. The builder takes the current tracked files in this hand revision and the separately exported `out/Right-hand.html`. The packaged pages and assembly work offline. Supplier links and references to the earlier design open online. Unzip the folder before opening `Start.html`.
