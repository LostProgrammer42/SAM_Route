# Batch 21 - li first: li is the main routing layer, met1 only as an escape layer

## Why
met1 is what the chip-level routers need above the cells, so a cell router should use as little of it as it can.
Before this batch met1 was the main layer (li only for hops) and every cell used met1.
`SAM_MET1_FIRST=1` still gives the old behaviour (same numbers as v24), so the two can be compared.

## What changed (how you'd explain each)
1. **One setting says which metal is main** (`mainMetalAttr`, `Layers.hpp`). The code that hard-coded met1
   (route layer, hop, contact pads, interlayer vias, done-check) now asks that setting.
2. **Hop goes the other way.** With li first a net hops li -> met1 -> li (two mcon vias) when li is blocked or the
   detour is longer than 20 (`SAM_HOP_ADD`). Also when a pad has no free exit at all (new: "no ports" used to give up).
3. **Poly meets li directly** (poly -> licon -> li) instead of a poly-li-met1 stack.
4. **Diffusion contact pads are licon-sized on li**: 3 wide x 5 tall from layout.conf (licon 3, li reaches 1 past it),
   not the old 5x5 square (5x5 squares were closer than the li spacing of 3 in some cells).
5. **Pads are checked against the real spacing** (`padFreeBloated`): a pad only has to keep the layer spacing from other nets,
   not the wire-centre-line bloat (that added half a wire width and walled pads in).
6. **Odd wire widths** (li is 3 wide): a wire is drawn from c-1 to c+2, so an obstacle needs one less bloat on its right and top
   (`layerBloatHigh`). Needed for exactly-fitting corridors (9 = 3 + 3 + 3).
7. **Ports on a pad as wide as the wire** (`getPorts`): the old 0.45*W test dropped the centre port of a 3-wide pad on li
   (nothing could leave it). Now the test is "does the drawn wire fit inside the edge". Same result for even widths.
8. **The li pad of an mcon via is only 3x3** (met1 pad 5x5): li has 0 surround around mcon in layout.conf, and a 5-wide li pad
   leaves 1-unit ears on a 3-wide wire. li-first only.
9. **Cleanup may run 40 rounds instead of 12** (pushing an ear up a long wire needs one round per row).
10. `Sweep.sh` now prints length per layer and how many cells use met1.

## Results (38 cells, connectivity clean, magic with cleanup, ASAN clean in all four modes)
| mode | length (poly / li / met1) | cells using met1 | bends | vias | unrouted | magic |
|---|---|---|---|---|---|---|
| met1 first (v24)    | 4902 (609 / 529 / 3764) | 38 | 223 | 30 | 0 | 0 |
| **li first, A***    | 4908 (609 / 3447 / 852) | 15 | 223 | 41 | 0 | 0 |
| li first, depth 1   | 4946 (670 / 3226 / 1050) | 19 | 210 | 49 | 0 | 0 |
| li first, depth 3   | 5087 (745 / 3431 / 911) | 15 | 225 | 41 | 0 | 0 |
| li first, interval  | 5026 (615 / 3546 / 865) | 15 | 207 | 43 | 0 | 0 |

met1 wire length -77 % (A*), 23 of 38 cells use no met1 at all, total length and bends unchanged, vias +11.

Hop threshold (A*, `SAM_HOP_ADD`): how much met1 to allow for how much length
| threshold | total length | met1 length | cells with met1 | vias |
|---|---|---|---|---|
| 12  | 4707 | 1271 | 20 | 61 |
| 20 (default) | 4908 | 852 | 15 | 41 |
| 30  | 5243 | 406 | 9 | 21 |
| 40  | 5290 | 412 | 8 | 19 |
| 100 | 5446 | 282 | 6 | 14 |

Mirrored + shifted copies of every cell (`Tools/make_variants.py`, 76 cells): all route, connectivity clean,
magic errors 23 -> 3 in A* (3 cells: AND2X2, gac1x0, ggc3n11x0 mirrored), 3 in depth 3, 2 in interval.

## Known limits
- Diffusion contacts are li pads only (no licon cut is written yet), same gap as before.
- The li pad of a poly-li via is still 5x5 (could leave ears like the mcon pad did).
- 3 mirrored cells still have 1 DRC error each.

## Addendum: metal connectivity check, and what MUX2X1 showed
- `Tools/check_connectivity.py` now also reports `metalOpens`: a named net whose li / met1 shapes (joined through mcon and
  poly contacts) form more than one piece. Sweep.sh `--check` requires it to be 0. Tested: cutting two shapes out of a routed
  MUX2X1 gives `metalOpens=1 [('Y', 3)]`.
- Result: 0 metal opens on all 38 cells, in every mode, also with cleanup off. So no net is left disconnected.
- The MUX2X1 wire that stops 1 unit short of another Y wire (met1 x 43-45, y 11..31 vs wire ending at y 10) is therefore a
  redundant branch: Y is already connected through li and the mcon vias, and cleanup only closes the 1-unit gap.
  Open question: why the router lays that extra met1 wire (a hop whose far end lands 1 short, or a pair routed between two
  pieces that were already joined through a via stack). Not fixed yet.
- Other MUX2X1 findings with cleanup off (not bugs by themselves): a li wire lands 1 unit off the centre of an mcon pad (1-wide ear),
  a met1 wire ends half on a pad edge (1x1 tab), and the 3x5 diffusion pad leaves 1-high tabs when a horizontal wire crosses it.
