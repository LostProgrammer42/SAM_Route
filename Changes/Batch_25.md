# Batch 25: quality pass on by default, two bugs fixed (via bridge, port with no way out), wandering traced

## What changed

| Area | Change |
|---|---|
| Quality rip-up (SAM_Route.cpp, Router.hpp) | On by default: `SAM_QUALITY` 12 trials (0 = off), `SAM_QUALITY_WORTH` 8. Calibrated in Batch 24. |
| Via bridge (`sortSitesByBridgeCost`, `placeViaStack` in Switch_Routing.hpp) | The wire joining the anchor to a new via pad was aimed at the corner of the via footprint. The li pad of a li-met1 via is smaller than the footprint, so that corner is often not on the pad: every such bridge was "pair skipped, shape has moved" and the hop to met1 failed ("dst via placement failed"). It now aims at the pad tile itself. `SAM_OLD_VIA_LINK=1` restores the old target for comparison. |
| Port with no way out (`withUsableFirstMove`, Search.hpp, all three searches) | A port points one way and the wire had to step that way first. If the empty tile it points into runs to the edge of the plane there is no neighbour that way, so the port counted as boxed in although it was in the open. This left MUX2X1__mx's Vdd net unrouted. Now, when the port's direction has no tile to step into, the wire may leave any way. |
| Statistics | STATS line ends with `detour=N` (sum of route length minus distance between its ports). `SAM_DEBUG` prints `wander:` lines for routes 25 or more over. Added at the END of the line because Scripts/Sweep.sh parses the line. |
| Cell outline (Boundary.hpp) | Tried a wall round the `bbox`, **off by default** (`SAM_BOUNDARY=1`). With the wall on (depth 3): inset 3 -> 7 unrouted nets, inset 0 -> 3 unrouted, inset -2 -> 1 unrouted, inset -4 -> all routed but length 6573 (worse than 6305) and wires still leave by up to 7. A hard wall costs more than it saves; a soft cost is the next idea. |

## Final results, 38 cells (after both fixes)

| mode | v29 | final |
|---|---|---|
| depth 3 | 6457 / 311 / 107 | **6252** / 293 / 118 |
| A* | 6331 / 324 / 115 | **6223** / 315 / 119 |
| interval | 6423 / 280 / 116 | 6328 / 265 / 130 |

0 unrouted and 0 magic errors in every row. 76 mirrored + shifted cells: all routed in all modes, 0 magic errors (depth 3 12472, A* 12477). Depth 3 wandering: total detour 1001, only 3 routes 25+ over (was 8).

## Intermediate results, 38 cells (via bridge fix only) (--check --drc, 0 DRC and connectivity clean, 0 unrouted in every row)

| mode | before fix | after fix |
|---|---|---|
| depth 3 | 6457 / 311 bends / 107 vias (li 4257, met1 1440) | **6305** / 310 / 116 (poly 760, li 3787, met1 1758) |
| A* | 6331 / 324 / 115 | 6432 / 323 / 120 |
| interval | 6423 / 280 / 116 | 6533 / 285 / 122 |

Total detour (wandering): depth 3 1183 -> 1031 (routes 25+ over: 8 -> 3), A* 1080 -> 1157, interval 1185 -> 1249.
Trade-off: depth 3 gets shorter but moves about 320 units of wire from li to met1; A* and interval get a little longer and also use more met1.

## Mirrored + shifted set (76 cells)

Unrouted nets: before 3 (depth 3) / 2 (A*), now only MUX2X1__mx in both. Magic errors 0. Depth 3 12863 -> 12724.
Cause of the failures: giant li loops of other nets (net 3 of XNOR2X1__mx under the cell) wall a pad in, and the met1 hop that should rescue it was failing because of the via bridge bug above.

## Where the remaining wandering comes from (depth 3)

g0n1n2naa_01ox0 (Vdd 108 for 41 apart, #8 86 for 37) and gffx0 (out 74 for 48). Trace for g0n1n2naa_01ox0: GND's short link (46,9)-(55,9) cannot go on li (too close to in[1]/out pads), so it hops to met1 and runs along the middle row; #10 then cannot use that row either and hops to met1 along the bottom row (y 4, 80 for 69); Vdd's pad at (41,-4) is now below a met1 fence that spans the cell, so its met1 hop goes round the left end. Each met1 wire is a horizontal fence, and a hop is accepted whatever the length of its met1 part. Ideas not done: price the met1 part of a hop and try other via sites; let a late net cross a fence on li (li can cross met1 freely). Letting the escape metal hop back was tried and changed nothing here, so it was removed.
`SAM_LIST_ROUTES=1` prints every route in order (net name, plane, length, distance between ports) for this kind of tracing.
