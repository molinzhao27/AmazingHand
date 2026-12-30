# All 12 mm plywood from one 603 x 1212 mm panel

**Optional.** All 28 pieces tagged `ply 12` in [cut.csv](../../station/cut.csv) fit at full size on one retail "2 x 4 ft" panel. The [610 x 1220 drawing](../../station/sheet.dxf) stays valid for a bigger sheet.

- **Drawing:** [sheet_603x1212.dxf](sheet_603x1212.dxf), 1:1 in mm. Layer `CUT` holds the pieces, `ORDER` the numbered saw lines.
- **Cut list:** [cut_order.csv](cut_order.csv), 45 straight edge-to-edge cuts after trimming two edges.
- **Margins:** 4 mm reserved per cut and 5 mm free on all four edges. A 3.2 mm blade fits.

## Before buying

Measure the panel. It must be at least 603 x 1212 mm, square, and **11.4 to 12.4 mm thick**.

## Cutting

1. Trim 5 mm, blade width included, off the left edge and the bottom edge. Every later size is measured from a clean left or bottom edge.
2. Cut the panel into rows, bottom to top. These are steps 1, 7, 20, 26 and 40 in the list:

| Row | Set, mm | Pieces |
|---|---:|---|
| 1 | 100 | B1, C4, C5 |
| 2 | 267 | A9, A2, A3, C3 x2, C6, D1, A5 |
| 3 | 114 | C2, A6, A7 |
| 4 | 140 | C1, A8 x9, A4 |
| 5 | 450 | A1 |
| 6 | the rest, 116 | B1, A6 |

3. Cut each row up by the list. `set_mm` is the finished size to keep, so the blade runs on the waste side of the line. `about_mm` is the other part and grows a little with a thin blade.

- **Cut the small pieces by hand:** A4, A5, C4, C5, C6 and D1 are too small to hold safely at a power saw.
- **These are blanks:** cut the bed corners, holes and slots from the station drawings afterwards. Sand A4 and C6 to 11.5 mm.

`python layout.py` rebuilds both files. `--check` only tests: pieces against `cut.csv`, gaps, edges, every saw path, and the DXF read back.
