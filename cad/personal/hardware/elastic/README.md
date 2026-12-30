# Return strand with a section per joint

Start with [1 mm round elastic](../START.md) for the first fit. This folder records the early guide-centre trial. The largest original strips take the entire nominal sliced clearance and may jam. Use the [slimmer matched study](balanced/README.md) for the current rounded guides. The Kobra X supports single-material PETG and selected TPU grades per [Anycubic](https://store.anycubic.com/products/kobra-x/). Check [the TPU guide](https://wiki.anycubic.com/en/fdm-3d-printer/anycubic-kobra-x/tpu-printing-guide) for the feed path. No Shore grade guarantees the assumed force.

One TPU strip per digit replaces the constant cord in the dorsal tunnel. Each span between clamps gets its own width,
layer count and relaxed length, so it can meet both force targets in [spring_targets.csv](../dynamics/spring_targets.csv).

**Status: a hypothesis. Designed, checked against the hand's STLs and sliced. Nothing is printed, hung or measured.
The strands in `out/` are trial shapes that assume 48 or 52 MPa. That stiffness is a guess, not material data.**

## Findings

1. **The Kobra X can lay a controlled section, but not with its stock preset.** From the sliced G-code, 0.2 mm layers:

   | wall generator | 0.55 to 0.85 mm wide strip |
   |---|---|
   | classic (stock 0.20 mm Standard) | the same 0.635 mm² for every width: the taper vanishes |
   | Arachne (used here) | 0.2 x (width - 0.043) mm² per layer, linear, two clean beads from 0.70 to 1.10 mm |

   Real extrusion will differ. That is what the coupons are for.
2. **Usable sections are 0.39 to 1.06 mm²** (3 to 5 layers, 0.70 to 1.10 mm). The largest is 1.49 mm corner to corner in the 1.7 mm tunnel.
3. **The material decides.** If force rises in a straight line, the printed material must be this stiff to stay within 5 %:

   | digit | works from, MPa | best one-gauge cord, N per unit strain | its worst error at rest / fist |
   |---|---|---|---|
   | index | 42 to 68 | 34 | 7 / 15 % |
   | middle | 42 to 66 | 33 | 6 / 15 % |
   | ring | 40 to 63 | 32 | 7 / 15 % |
   | little | 30 to 52 | 26 | 6 / 11 % |
   | thumb | 38 to 98 | 39 | 4 / 5 % |

   The BASF 95A figure quoted in [return_tuning](../return_tuning/README.md) (6 MPa at 20 % stretch) is about 30 MPa. **95A is therefore probably too
   soft for full tension.** At 30 MPa the index, middle and ring only work at 75 % of the model's flexor tension, and at less if the
   force curve bends over. A harder grade may be needed. Measure before buying more.
4. **Clamp position matters as much as the section.** Marks off by 0.3 mm move the index DIP rest force by 35 to 54 %; 0.1 mm by about 15 %.
   Width off by 0.04 mm costs 5 to 10 %. One newton at rest turns a finger joint 16 to 29 deg. Always finish with the angle trim on the
   existing jig (`calibrate.py finger`).
5. **Use the correct anchor.** The four knuckle pockets end 6.8 to 7.4 mm behind the pin. The thumb uses the old
   13 mm tab seat. The CAD, model and fitting tool now share [one dimension](../anchors.py).
   The spans in the CSV already account for the different seats. Do not subtract another allowance.

**Practical alternative:** a bought 1 mm cord of one gauge, near 26 to 34 N per unit strain for the fingers, with its marks placed by
`tune.py cord`. It misses the fist by up to 15 % but needs no TPU printing. Try it first if a cord in that range turns up.

## Print

Open the projects in `plates/`; do not slice the STLs with a stock preset. TPU goes on the **external spool**, dry, preset
"Anycubic TPU 95A" (205 °C, at most 3.2 mm³/s). Times and weights are the slicer's.

| project | what | time | weight |
|---|---|---|---|
| `coupons.3mf` | 8 test strips, 3 to 5 layers, 0.70 to 1.10 mm wide, 110 mm long, heads on both ends | 25 min | 2.4 g |
| `trial_index.3mf` and the other digits | first strand shapes | about 3 min each | 0.3 g |
| `hooks_petg.3mf` | two hooks that grip a strand head, in PETG | 14 min | 4.1 g |

## Test

Needs a caliper, a small bag and weights to 900 g (the largest target is 8.0 N, 820 g). The jig's spring stops at 5.3 N, so use hanging weights here. Wear eye protection.

1. Draw two fine marks 100 mm apart on each coupon. Drop one head into a hook on a shelf edge and hang the bag from the other.
2. Stretch it ten times to 30 %. Then record the gap at 0 g, and every 50 to 100 g up and back down, 60 s after each change. Stop at 40 % stretch.
3. Fill in a copy of `templates/coupons.csv` and run:

       PY=python
       $PY tune.py design coupons.csv --digit index      # strand STL, marks and a 1:1 PDF in out/
       $PY slicing.py plates                             # slices everything in out/

4. Hang the finished strand the same way, with the clamp marks as gaps and `span` set to mcp, pip or dip. The mcp gap starts at the head's face.
   `tune.py verify strand.csv` compares it with the targets. If it fails, run `design` on that same file and print again.
5. Repeat after 24 h under load. Creep is not modelled.

A quicker start is to print `trial_index`, hang it and go straight to step 4: one strand holds three sections.

## Mark and fit

Untested order. The strand passes from the knuckle's knot pocket towards the tip.

1. Print the PDF from `out/` at 100 %, check its 100 mm bar, lay the relaxed strand on it and mark the clamps.
2. Leave the DIP pin out. Push the thin leader in from the knot pocket and pull it out of the middle bone until the head seats.
3. Pull the leader until the MCP mark shows in its screw hole. Tighten that M2 screw.
4. Cut at the dashed line, 1.5 mm past the last mark. Push the end into the fingertip bone and clamp it on the DIP mark.
5. Pull the fingertip bone until the PIP mark shows in the middle bone's hole. Clamp, then fit the DIP pin.
6. Trim on the jig: move a clamp by the millimetres `calibrate.py finger` reports.

Full section runs 1.5 mm either side of each clamp, then tapers over 2 mm. Layer steps are 0.2 mm each. The slicer leaves no spot thinner
than the thinner neighbour.

## Commands

`tune.py targets | window | design | verify | cord`, `slicing.py sweep | plates`, `check.py` (about 10 s, all checks pass). `--scale 0.75` tunes for 75 % of the
flexor tension; rebalance the hand model at that tension before using it.

With invented materials and 0.1 mm caliper noise, a design lands within 7 % of target (24 runs) and `verify` reads the error to 3 %.
With a 0.25 mm ruler `verify` can be off by 12 %. These test the arithmetic, not TPU.

## Not covered

Friction in the tunnel and over the tongue, creep, fatigue, screw damage to the strand, layer bonding, clamp slip, and the glove's
own stiffness. The 90 % bands use assumed errors: caliper 0.1 mm, marks 0.3 mm, bead width 0.04 mm. Replace them at the top of `tune.py`.
