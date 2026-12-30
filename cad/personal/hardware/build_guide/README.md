# Hand assembly guide

[hand_assembly.pdf](hand_assembly.pdf) is a nine-page Letter guide for building the slim 199 mm right hand by hand, unpowered.
It covers the ten-line hand in `../assembly/hand_10.step` with a plain white knit skin and no shell.

**The design is checked in CAD only. The guide reports no printed, assembled or pulled result.**

| Page | Content |
|---|---|
| 1 | Ten motions, line colours, build order |
| 2 | Standard parts first, actual-size metal parts, printed parts, tools, fit test |
| 3 to 5 | Index exploded view, curl line and elastic, pivot hardware and deep return clamp |
| 6, 7 | Palm, four fingers, thumb |
| 8 | Wrist ports and curl lines |
| 9 | Hand checks, white skin, open fits |

Print at 100 percent and check the 20 mm bar on page 2.

## Where the drawings come from

- Every solid is read from the STEP file and only moved. Cut views are exact sections of those solids.
- Line routes come from `../assembly/hand_10.json` and the hinge generators. Order, depths and tool sizes come from [../access](../access/README.md).
- Lines, elastics, knots and end stops are not in the STEP. The guide draws them as coloured lines and blocks. Block sizes show the room available.
- The orange outline on page 5 is the largest driver that clears.

## Rebuild

From `cad/personal`, with the project's Python and `pymupdf` for the checks

```sh
python hardware/build_guide/guide.py        # writes the PDF, rendered on the CPU
python hardware/build_guide/guide.py 5      # quick draft of one page in out/
python hardware/build_guide/check.py        # quantities, ports, drawn index lines, text, margins, image resolution
```

`out/` is a cache and can be deleted. Arial is embedded when macOS provides it, otherwise the PDF uses plain Helvetica and the font check fails.

## Limits

- Dowel press fits, M2 threads in PETG, elastic grade and tension, line material, end stops and glove size are open. Page 9 lists them.
- The index drawing check covers page 4 only. The other views were checked by eye.
- Sheaths, wrist fitting, desk parts, arm, electronics and other spring designs are left out.
