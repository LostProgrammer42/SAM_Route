# Batch 14 - one picture of the wire: the poly bloat trim is gone

The hole: the bloat is drawn around the CENTRE LINE of the wire (spacing + half the width). But two places tested
the wire against it the wrong way, counting the half width twice:
  * `portPushOut` (can a wire leave this port?) tested the full W-wide wire footprint;
  * `lineIsFree` (straightening, landing) tested a one-cell-wide strip, which is blocked when the line runs exactly along a bloat edge;
  * `getPorts` probed one point just outside the tile, which is wrongly "inside" when the port sits on a bloat edge.
`LEGACY_POLY_BLOAT_TRIM = 1` hid this by making poly bloat 1 too small, so wires ended 2 from foreign poly instead of 3.

Code
- `Ports_Paths.hpp`: `centreLineClear(root, a, b, passable)` - the centre line may touch a bloat edge, only the inside blocks.
- `Search.hpp`: `lineIsFree` uses it. `Router.hpp`: `portPushOut` uses it (just the centre line out of the port).
  `Ports_Paths.hpp`: `getPorts` uses it (`freeOut`).
- `Layers.hpp`: `LEGACY_POLY_BLOAT_TRIM` removed; poly bloat = spacing + half width, same formula as li and met1.
- Still legacy and untouched: `LEGACY_POLY_PAD_EXTRA_H` (poly via pad 2 taller than the rule asks).

Results, 38 cells (len / bends / vias / unrouted, magic errors with cleanup)
| mode | len / bends / vias | unrouted | magic |
|---|---|---|---|
| A* | 5237 / 251 / 32 | 0 | 0 |
| depth 1 | 5668 / 254 / 28 | 0 (2 rip-ups) | 1 |
| depth 2 | 5383 / 270 / 30 | 0 | 4 |
| depth 3 | 5203 / 253 / 26 | 0 | 0 |
| depth 5 | 5108 / 244 / 28 | 0 | 0 |
| interval | 5175 / 234 / 24 | 0 | 0 |
A* without cleanup: 9 magic errors (was 48 before the stub work). Connectivity checker clean in A*, depth 1, interval; ASAN clean.
Cost: length +5 % in A* (4987 -> 5237) because wires now keep the real spacing.
