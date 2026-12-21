# Batch 15 - hunting the nets that did not route: four hidden bugs

Started from the three cases that still needed rip-up (XNOR2X1 depth 2, ggc3n12x0 depth 1, AOI22X1 interval).

Bugs found and fixed
1. A wire could run along the EDGE of a foreign real shape (the stub): the bloat ring sat on one side, the shape on the other,
   the centre line touched neither inside, but the wire overlapped the stub. The insert then failed halfway and left dangling
   wire pieces. Fix: a real shape blocks its closed area; only bloat tiles may be touched along an edge (`centreLineClear`).
2. One obstacle is stored as several touching bloat tiles. A straightened line along the seam between two of them passed
   (each tile alone says "edge, fine"): a Y/Vdd short on OAI22X1 at depth 3, caught by `check_connectivity.py`.
   Fix: touching blocked tiles of the same net count as one obstacle.
3. After a failed switch-routing attempt `attemptRoutePair` kept using tile pointers the attempt had invalidated
   (inserts with attr 0). Fix: start the pair again, without switch routing.
4. A pair whose tile moved earlier in the same pass is skipped instead of routed from a space tile ("pair skipped: the shape ... has moved").

Not bugs, left alone
- Remaining rip-ups: a pin on the metal layer is walled in by earlier wires in greedy modes (depth 1: ggc3n12x0 gets stuck; interval: AOI22X1).
  Rip-up handles them. A real fix would be to reserve a corridor out of each unrouted pin.
- `LEGACY_POLY_PAD_EXTRA_H` is not exercised any more (no poly contacts with gate stubs). Kept, comment updated.
- Pair order (short first) was tried: no change in any mode. Not kept.

Results, 38 cells (len / bends / vias, unrouted always 0)
| mode | len / bends / vias | rip-ups | magic | connectivity |
|---|---|---|---|---|
| A* | 5002 / 251 / 26 | 0 | 0 | clean |
| depth 1 | 5316 / 263 / 30 | 9 | 3 | clean |
| depth 2 | 5062 / 249 / 30 | 0 | 0 | clean |
| depth 3 | 5051 / 249 / 30 | 0 | 0 | clean |
| depth 5 | 5108 / 244 / 28 | 0 | 0 | clean |
| interval | 5176 / 234 / 24 | 1 | 0 | clean |
A* without cleanup: 7 magic errors. ASAN clean on A*, depth 1, depth 3, interval. 0 failed insertions in every mode.
