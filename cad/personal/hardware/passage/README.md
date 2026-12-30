# Do the sliced beads leave the line tunnels open?

**Yes, in the toolpaths. All 93 checked routes (some tunnels twice, straight and round their lips) are open and none has support inside. Nothing was printed or threaded, so
this says nothing yet about a real part.** Checked on the ten-line hand of 8f262e1, Kobra X, 0.4 mm nozzle, 0.16 mm layers, PETG.

![Cuts through the sliced index](preview.png)

`check.py` slices the projects in `printing/plates` again, turns every bead into plastic at the slicer's own width, and
finds the thickest round line that can be pushed from end to end. "Bad print" assumes walls 0.10 mm thicker on each side
and ceilings 0.32 mm (two layers) lower. That allowance is a guess, not a measurement of this printer.

## Result

Thickest line that fits, mm:

| Tunnel | Has to hold | Drawn bore | As sliced | Bad print |
|---|---|---|---|---|
| finger links, bend line, straight and round the lips | 0.5 | 1.7 | 1.51 to 1.55 | 1.16 to 1.20 |
| index base, bend line | 0.5 | 1.7 | 1.53 | 1.18 |
| index base, side line | 0.5 | 1.3 | 1.12 | **0.76, the tightest for a line** |
| other bases and thumb carrier, lines | 0.5 | 1.3 / 1.7 | 1.12 to 1.58 | 0.77 to 1.37 |
| palm: knuckles, thumb eyelets, ten heel ports | 0.5 | 1.3 / 1.7 / 2.6 | 1.18 to 2.55 | 0.99 to 2.39 |
| finger links, return cord | 1.2 | 1.7 | 1.50 to 1.56 | **1.15 to 1.21** |
| bases, return cords | 1.2 | 1.7 | 1.49 to 1.56 | **1.16 to 1.21** |
| palm, return cords | 1.2 | 1.7 | 1.55 to 1.61 | 1.26 to 1.45 |

The beads follow the drawing within 0.02 mm. Nearly all of the loss from 1.7 to 1.5 is the 0.16 mm layer steps.

## What to watch

1. **A 1.2 mm cord has no reserve in 21 of 29 cord tunnels.** It fits as sliced, but not in the assumed bad print. A 1.0 mm
   cord fits in both. The printed strand in [elastic](../elastic/README.md) may be 1.49 mm corner to corner. That is the
   whole opening, inside this check's error, so treat that largest section as not fitting until tried.
2. **Long tunnel ceilings are laid mostly over air.** At 2.6 mm height one wall bead on each side of the bend tunnel rests on
   plastic for only a quarter of its width, for up to 38 mm (index) and 41 mm (middle finger). Drooping there is likely
   and is what the bad-print column allows for. Beads with almost nothing under them are short: 2.0 mm or less in the
   links, 3.0 mm at worst, in the thumb's bend eyelet.
3. **The rounded lips come out as steps.** At a finger joint the line turns over two to four layer edges, and one edge takes
   up to 38 of the first 60 degrees. This is the wear risk, not blockage. Smooth the lips as [wear](../wear/README.md) says.
4. **Small gaps are left inside the index base.** The slicer skips filler in pockets up to 2.3 mm wide and one layer high, right
   above the side-line tunnel and beside the cord tunnel. Only one layer separates the side-line tunnel from its pocket.
   Four to five whole layers lie above. They do not block a line; the strength was not analysed.
5. **The wall under the bend tunnel is all there:** five layers (0.84 mm) in the proximal and middle links, and three to four
   under the fingertips. The thumb fingertip has a slit 0.2 mm wide and 0.8 mm long in one of its four layers.

No blocker was found and no CAD change is needed for the lines to pass on paper.

## Before threading the first print

Print the index parts first. With the parts loose and no force:

1. Push a smooth 1.0 mm wire through each bend and return tunnel, and a 0.7 mm wire through the side-line tunnel.
2. Try the actual cord. If it drags, use 1.0 mm cord or clear the tunnel by hand with a 1.6 mm drill bit.
3. Then pull the 0.5 mm line back and forth and feel for hairs or a sharp step at each mouth.

## How sure

- **Method error:** a known hole reads between 0.10 mm too small and 0.02 mm too large. Halving the grid changes the result by under 0.05 mm.
- **Same part:** each part on the plate is matched to its committed STL (vertices within 0.002 mm) before it is measured.
- **Same result either way:** the saved projects and projects rebuilt from the STLs gave identical rows.
- **Controls:** a bead across a bore reads as blocked. So does the real index middle link with a wall drawn across its tunnel, sliced by the same slicer.
- **Careful side:** beads count as full-width bricks, though real ones have round edges. Filament flow is 0.96, so real beads are about 4 % smaller.

**Not covered:** droop, stringing, blobs, seams, shrinkage, warping and support scars as they really happen; friction, knots,
clamps and pins; bent joints; the open runs between the heel and the knuckles; the thumb carrier's flat return slot; the
screw holes. The brim is taken as peeled off. "Fits" means a stiff round line of that size, not that it threads easily.

## Run

```sh
cd cad/personal                                         # repo Python environment, Anycubic Slicer Next installed
python -m hardware.passage.check                        # 1 min with saved projects, report.json
python -m pytest -q hardware/passage/test_passage.py    # 20 s
python -m hardware.passage.draw                         # preview.png
```

`--plates FOLDER` reads an alternative set of projects. The eight current hand projects are included. Without them the plates are
rebuilt from the STLs with the hand's own settings. The slicer runs offline through
[check_slicing.py](../../printing/check_slicing.py), and G-code exists only in a temporary folder.
The test fails if a hand STL changes after this report.
