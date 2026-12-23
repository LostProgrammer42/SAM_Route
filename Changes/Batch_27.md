# Batch 27: two gaps in the poly -> li hop (found on XOR2X1__mx)

## What was wrong
1. `Router.hpp` (attemptRoutePair, "no route at all" branch): the hop to the other layer was only tried for the main metal.
   A poly pair with no route at all never tried poly -> li -> poly (it was only tried when a route existed but was too long).
   Now poly (plane 0) is tried too.
2. `Switch_Routing.hpp` (findViaAnchors): a gate stub counted as a via anchor only if it was unlabelled (`#`) or the flag
   `gateStubsAreNamed` was set. That flag is on only in the final via step, but since Gate_Stubs.hpp the stubs carry the gate
   net from the start, so during routing the hop found no anchor and failed with "src via placement failed".
   Now a stub on the same net as the tile is always an anchor (the flag is no longer needed there).

## How you'd explain it
- "If poly has no way through, try going up to li, the same as the metal does."
- "A stub that already has our net's name is still a stub: use it."

## Results (depth 3, `--check --drc`)
| set | before | after |
|---|---|---|
| 38 old cells | 6261 / 254 / 106 | 6261 / 254 / 106 (same) |
| 76 mirrored/shifted old | 12554 / 508 / 217 | 12554 / 508 / 217 (same) |
| 74 mirrored/shifted snn_v2 | 11542 / 511 / 198 | 11477 / 506 / 207 |

## Still open
`_0_0syn_0_0XOR2X1__mx` net A stays unrouted. The hop now finds anchors but both gate stubs of A are walled in: the poly pad of
C's pre-placed via sits under the bottom stub, and B's top wire (y 43-45) over the top stub. Needs a smarter choice of C's pad
site or of B's route, not a hop fix.
