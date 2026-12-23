# Batch 24: quality rip-up back in (off by default, worth 8 calibrated), same answer on every machine

Started from three pictures (gac1x0, ggc3n11x0, ggc3n12x0 at depth 3): odd li bends on net 2 and a huge li loop of net 1.

## What changed

| Area | Change |
|---|---|
| Quality rip-up (`improveDetours`, Router.hpp; hook in SAM_Route.cpp; route log in RipUp.hpp) | The Batch 19 pass is back. After a layer is routed, a route that is much longer than the distance between its two ports is a "detour". The net whose wire is in the way is taken out, the detoured net goes first, the other net routes again. Kept only if everything is still connected and the layer score (length + 4 per bend + 20 per via) got better by 4, otherwise the planes are put back exactly. **Off by default.** `SAM_QUALITY=n` turns it on with n trial re-routes, `SAM_QUALITY_WORTH=d` is the smallest detour worth a try (default 20), `SAM_QUALITY_VIA=v` is the via price in the score. Nets with li-m1 vias or hop vias are left alone; the poly contacts planned before li routing do not count, because ripping li wires leaves them in place. |
| Run statistics (`ripUpNet`) | A ripped net's routes are now taken out of the length / bend / route counts. Before, a net ripped and re-routed was counted twice. **The routed layouts are unchanged, only the reported numbers are lower** (38 cells, v28 code: A* 6729 -> 6339, depth 3 6674 -> 6567). Compare new runs with these, not with the old totals. |
| Search tie-break (Search.hpp, both searches) | When two tiles had the same cost the search took the one at the lower memory address. Which one that is depends on how the program allocated memory, so the same cell could route differently under valgrind, with a different compiler or on another machine. Ties now go to the tile found first. Verified: one cell routed 5 ways (-O2, -O0, valgrind, malloc perturb, ASLR off) gives one result; v28 gave two. On the 38 cells the totals barely move (depth 3 and interval identical, A* 6339 -> 6345). |
| Debug (Router.hpp) | `SAM_DEBUG=search` says which segment of a rejected path was too close to which net's tile. |

## Calibration of the worth value (38 cells, 12 trials, magic DRC 0 and connectivity clean in every row)

| mode | worth | length | bends | vias | rip-ups |
|---|---|---|---|---|---|
| depth 3 | off | 6567 | 315 | 107 | 1 |
| depth 3 | 20 | 6494 | 314 | 107 | 2 |
| depth 3 | 16 / 12 / 10 | 6493 | 313 | 107 | 3 |
| depth 3 | **8** | **6457** | **311** | 107 | 4 |
| depth 3 | 6 / 4 | 6457 | 311 | 107 | 4 |
| A* | off | 6345 | 327 | 113 | 8 |
| A* | 8 | 6331 | 324 | 115 | 9 |
| interval | off | 6466 | 282 | 116 | 6 |
| interval | 8 | 6423 | 280 | 116 | 7 |

76 mirrored + shifted cells: depth 3 off 12863 / 618 / 205, worth 20 12790, **worth 8 12647 / 607 / 209**; A* off 12663 / 658 / 221, worth 8 12644 / 651 / 225. 0 DRC everywhere; the unrouted nets are the same as before (MUX2X1__mx, XNOR2X1__mx, and ggc3n12x0__mx at depth 3).
Below 8 nothing new qualifies, so 8 is the floor. Look-ahead and interval gain about 1.7 %, A* about 0.2 % with 2 more vias, so the pass is worth switching on for look-ahead / interval.
Cross-check of the length counts: total li rectangle area of the 38 routed cells (depth 3) 18307 -> 18007 with worth 8, which is the same direction and size.

## The pictures

- ggc3n12x0 net 1: the loop under and over the whole cell (li 357) becomes a loop on the right (li 284 with worth 20). The new loop runs out to x about 108, past the cell edge at 103; the old one also left the cell at the top and bottom. The router has no cell boundary yet.
- gac1x0 / ggc3n11x0 net 2 (46 long for 21 apart): the way between is closed by neighbours' keep-outs. Not a rip-up case (nothing the router laid is in the straight box).

## Found and not adopted

A wire centre exactly on the seam between two other nets' keep-out zones counted as legal when part of one zone had been cut away by the other (the first net to be bloated keeps a tile, the second net's keep-out is missing in the overlap). The router then proposed an illegal short path, the real-plane spacing check threw it out, and A* found the long way (gac1x0). Marking the overlap as blocked for everyone stopped the illegal proposals but made depth 3 longer (6567 -> 6617) and A* equal, so it is not in the code.

## Known gaps

- Wires can leave the cell boundary (no boundary check).
- Quality pass only tries nets whose blocker is a wire the router laid; detours caused by pads or pins are not helped.
