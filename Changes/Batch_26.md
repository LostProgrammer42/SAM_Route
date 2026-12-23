# Batch 26: staircases straightened, order pass (opt-in), detours traced

## What changed

| Area | Change |
|---|---|
| Smoothing (`straightenPath`, Search.hpp) | A staircase (across, down, across, down; 3 bends) with a tiny step (jog of 1 or 2) was never joined into one L, because the smoothing refused any new leg shorter than the wire width, judged BEFORE the legs merged with their neighbours. Now the short-leg rule is judged on the finished path (`shortestInnerLeg`): a short step may disappear when the arms are joined, a new short jog is still refused. |
| Order pass (`improveByOrder`, Router.hpp; hook in SAM_Route.cpp) | **Off by default**, `SAM_ORDER=n` turns it on with n trials. The start of the main metal layer is remembered. For a net with a long detour (also one with vias, which the quality pass leaves alone) the layer is routed again from that start with the net first. Kept only if everything is connected and length + 4 per bend + 20 per via of the whole cell got better by 4, otherwise the finished layer is put back exactly. `SAM_ORDER_WORTH` (default 16) is the smallest detour that gets a trial. |
| Hop must pay (`hopIfItPaysOff`, Router.hpp) | **Why the odd detours were chosen:** when a li route was much longer than the straight distance, the router hopped to met1 and accepted the hop if it worked, WITHOUT comparing. In gac1x0 the li route for `out` cost 44; the hop's met1 wire was 44 too, plus bridges and two vias, so it only added vias and put the same detour on met1. Now the hop is tried for real and kept only if (its wire + 10 per via) + 4 is no more than the direct route cost; otherwise everything it did is taken back (snapshot) and the direct route is used. gac1x0: `hop 68 vs direct 44 (taken back)`. `SAM_HOP_ALWAYS=1` gives the old behaviour. |
| Debug | `SAM_LIST_ROUTES=1` prints each route in order (net name, plane, length, ideal). |

## Results (38 cells, 0 DRC, 0 unrouted, connectivity clean)

| mode | before (Batch 25) | staircases | + `SAM_ORDER=6` |
|---|---|---|---|
| depth 3 | 6252 / 293 bends / 118 vias | 6208 / 287 / 116 | **6173** / 285 / 116 |
| A* | 6223 / 315 / 119 | 6240 / 283 / 115 | 6222 / 278 / 115 |
| interval | 6328 / 265 / 130 | 6339 / 265 / 130 | 6321 / 268 / 130 |

Of 13 trials 1 was kept in the Batch 25 code (var__one__bit_3f_4, net dt, 345 -> 310). Trying the net first mostly just moves the detour to the net that was first before (gac1x0 / ggc3n11x0 `out`: 520 -> 563, g0n1n2naa_01ox0 Vdd 752 -> 905), which is why almost every trial is taken back. Run time is about 40 % more.

76 mirrored + shifted cells, depth 3: 12472 -> 12436, bends 596 -> 571. A*: 12477 -> 12467, bends 645 -> 558. 0 magic errors, all routed.
Staircases left over 38 cells (depth 3): 5 -> 1 (MUX2X1 net _S, the straight L is blocked).

## The two odd detours

gac1x0 and ggc3n11x0, net `out` on met1, 48 for 24 apart: net 3's 59-long met1 link at y~12 is a fence between `out`'s bottom pad and its target, and li is blocked by nets 5 and 1. Routing `out` first costs more elsewhere (see above), so it stays.

## Hop must pay: results (38 cells, 0 DRC, 0 unrouted)

| mode | before | now |
|---|---|---|
| depth 3 | 6208 / 287 / 116 vias, met1 1774 | 6218 / 285 / **106**, met1 **1423** |
| A* | 6240 / 283 / 115 | **6223** / 279 / 107 |
| interval | 6339 / 265 / 130 | **6248** / 264 / 119 |

76 mirrored + shifted (all routed, 0 magic): depth 3 12436 / 571 / 233 -> 12495 / 567 / 217, A* 12467 / 558 / 228 -> 12507 / 553 / 218 (a little more li wire, fewer vias).
Wandering: total detour unchanged (1003 at depth 3), but fewer hops means more of it sits on li (routes 25+ over: 6, 4 in A*; two are the long `#6` / `#9` poly-side nets that are just long). Hops taken back: 10 at depth 3.

## Arm slid onto the pad (`slideArmOntoPad`, Search.hpp; called next to the port slide in Router.hpp)

A wire that ran past a pad and then stepped in with a short jog (across, down, 1 across into the pad) now comes straight down onto the pad: the arm slides sideways until the wire lands with its whole width on the pad, and the two bends of the jog become one. Example: XNOR2X1 poly net A, `(21,33) (21,44) (44,44) (44,40) (45,40)` -> `(21,33) (21,44) (46,44) (46,40)`. Done only when the jog is at most the wire width + 2, the pad is wide enough, the new runs are free, and length + 4 per bend gets smaller. `SAM_NO_ARM=1` switches it off.

| mode (38 cells, 0 DRC, 0 unrouted) | before | after |
|---|---|---|
| depth 3 | 6218 / 285 bends / 106 vias | 6261 / **254** / 106 |
| A* | 6223 / 279 / 107 | 6244 / **249** / 107 |
| interval | 6248 / 264 / 119 | 6262 / **241** / 116 |

76 mirrored + shifted (all routed, 0 magic): depth 3 12495 / 567 -> 12554 / **508** bends; A* 12507 / 553 -> 12530 / **496**.

## New script: Scripts/Gen_Cells.sh

`./Scripts/Gen_Cells.sh design.act top_process [-p] [-r]` makes the unrouted `.rect` of the cells a design needs that are not in the routed library yet (runs in the folder you start it from, the design is not copied, so `import` of other files works as for you; chp2prs -> cell map merged with `$ACT_CELLS/cells.act` -> layout; the new ones come out of `$ACT_CELLS/todo` into `Cells_New/`), and with `-r` routes them into `Routed_New/`.
