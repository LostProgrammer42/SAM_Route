# Batch 23: look-ahead that cannot lose a route, a spacing check on every wire, exact removal of test pads, shorter detours

Found by looking at gcelem2x0 (net 1 u-turn, net 6 li bump, unneeded poly fill) and then at why gffx0 and g0n1n2naa failed.
Numbers are the 38 cells in `Test_Cells`, li first, cleanup on.

## What changed

| Area | Change |
|---|---|
| Head cut (`shortcutHead`, Router.hpp) | After a route is found: if a later run of the wire passes straight by another port of the start shape, leave by that port and join that run, instead of going sideways and back (gcelem2x0 net 1). Done for both ends. `SAM_NO_HEAD_CUT=1` turns it off. |
| Look-ahead fallback (Router.hpp) | The look-ahead search marks a tile dead when it backs out of it, even if it only looked dead from the path it was on, and the router then also skipped port pairs because of it. When look-ahead finds nothing, the complete search (A*) now decides whether a route exists. It fires on about 20 % of look-ahead failures and finds a route in 58 of 269 cases on the 38 cells. `SAM_NO_FALLBACK=1` turns it off. |
| Spacing check (`wireKeepsSpacing`, Router.hpp) | The bloated plane keeps only one net's keep-out where two overlap, so a wire could pass a spot too close to another net (a short in g0n1n2naa). Every finished path is now checked against the real plane and rejected if another named net's metal is within the layer spacing. `SAM_NO_SPACING_CHECK=1` turns it off. |
| Test pads (`undoPads`, Switch_Routing.hpp, `deleteRectExactly`, Corner_Stitch.hpp) | Trying a via site places a temporary pad and removes it again, but `deleteRect` only clears tiles completely inside the rectangle, so a pad that had merged with same-net metal stayed in the layout as stray metal (the bump under net 6 in gcelem2x0). Removal now cuts the tile edges first and takes out exactly what was added. **Default.** `SAM_KEEP_TEST_PADS=1` keeps the old behaviour: the stray pads stay, and the router reuses them, which makes routes about 1.5 % shorter. To be replaced by planned reuse later. |
| Cleanup: slot rule (Cleanup.hpp) | The "gap exactly as wide as the spacing, closed on one side" fill is now li only. Magic does not flag it on poly or met1 (checked on small test shapes), and it filled 6 poly cells in gcelem2x0 for nothing. |
| Cleanup: thin seam (Cleanup.hpp) | Poly: a wire end exactly minimum wide that runs along a wall of its own net and joins it over a seam shorter than the minimum width (XNOR2X1) leaves a pocket magic flags; that pocket is now filled. 2 cells in the whole set. |

## Results (38 cells)

| | v27 | now | now, `SAM_KEEP_TEST_PADS=1` |
|---|---|---|---|
| A* | 6741, 1 unrouted, 2 DRC | 6729, 0 unrouted, 0 DRC | 6644, 0, 0 |
| depth 3 | 6829, 0 unrouted, 0 DRC | 6674, 0, 0 | 6584, 0, 0 |
| interval | 6565, 0 unrouted, 0 DRC | 6709, 0, 0 | 6569, 0, 0 |

Connectivity is clean in every mode. Cleanup adds fewer cells than in v27.

76 mirrored + shifted cells, unrouted nets (v27 in brackets): A* 2 (3), depth 3 3 (3), interval 1 (not measured). 0 DRC in every mode.
Still unrouted: MUX2X1__mx, XNOR2X1__mx (A*, depth 3), ggc3n12x0__mx (depth 3), XNOR2X1__mx (interval).
Correction to Batch 22: its text said the mirrored cells route fully; the earlier count only counted output files.

ASAN: no memory errors (A*, depth 3). UBSan reports integer overflows in the old tile code, where a maximum-value sentinel is used in arithmetic.

## Known gaps

- The mirrored cells above. Mirroring changes odd-width rounding (a 3-wide wire covers 1 below and 2 above its centre) and tie-breaks between equal choices; not yet measured which matters.
- Test pads: the default is clean but 1 to 2 % longer. The shorter routes come from reusing stray metal; the plan is to place that reuse on purpose.
- `SAM_MET1_FIRST=1` still places poly contacts late (see Batch 22).
