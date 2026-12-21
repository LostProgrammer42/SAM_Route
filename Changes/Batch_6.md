# Batch 6: cleanup of notches and steps (new `Cleanup.hpp`)

## Why
Magic DRC on the routed cells (after Batch 5) gave 65 errors in 14 of 38 cells. Almost all were
same-net defects left where wires meet pads or jog:
- **notch**: two pieces of one net with a gap smaller than the spacing rule
- **step / ear**: a short exposed edge (shorter than the minimum width) at a concave corner

## What changed
- `Header_Files/Cleanup.hpp` (new): `cleanupGeometry(planeRoots)` runs on poly, li and met1 after `finalizeVias`.
  Per layer it builds a 1-lambda raster and repeats two passes (max 12 rounds):
  1. `fillNotches`: fill gaps of 1..spacing-1 cells between two cells of the same net, if no other net is within spacing.
  2. `extendShortEdges`: push a short exposed edge (< min width) outward one row if it ends at a concave corner and spacing to other nets holds.
  Added cells are written back as same-net 1-high rectangles and coalesced.
  Poly keeps `polySpacing` away from diffusion and gates. Widths and spacings come from `Rules`; nothing is hard-coded.
- `SAM_Route.cpp`: includes it and calls it after `finalizeVias`. `SAM_NO_CLEANUP=1` switches it off (for comparison).
- Nothing is removed or moved, only metal added. STATS (length, bends, vias, dead fronts) is unchanged.

## How you'd explain it
"The router lays pieces one by one, so small slits and tabs appear. At the end we look at each layer as a grid and
close any slit that is narrower than the spacing rule, and fatten any tab that is narrower than the width rule, as long as
that does not come closer than the spacing to another net."

## Results (magic, 38 cells)
| | before | after |
|---|---|---|
| DRC errors | 65 (14 cells) | 13 (4 cells) |
| li / poly spacing | 24 / 13 | 2 / 6 |
| met1 spacing | 27 | 9 |
| widths | li 7, poly 7, met1 5 | li 1 |
Added area: poly +2.2 %, met1 +8.1 %, li +18.9 %.

## Remaining 13 errors
`XNOR2X1` 1, `gac1x0` 3, `ggc3n11x0` 3, `ggc3n12x0` 6. Some are a leftover pocket after the edge pass
(e.g. gac1x0 met1 at 64,18), some are real different-net router bugs (`ggc3n12x0`, nets `#8`/`#9` and Vdd/GND poly at gap 2).
Those need fixing in the router, not in cleanup.

## Caveats
- Magic's width rule does not flag lone thin strips, so "clean" is not proof of width-cleanliness.
- li grows 19 %: worth checking the area against what you want.
