# Batch 9: rip-up and re-route (`RipUp.hpp`, `ripUpAndReroute` in `Router.hpp`; `SAM_RIPUP=n`, off by default)

## How it works
When a layer ends with nets still in more than one piece, `ripUpAndReroute` runs (up to `n` trials over the whole run):
1. Rank the other nets by how much of their wire lies in the box around the stuck nets (box + 6 cells).
   A net is ripped at most twice. Candidates: each of the best three alone, then the best two together.
2. Copy the three planes (`Snapshot`), remove the candidate's wires on that plane (only wires: pins, pads and vias stay;
   the log `wireLog` says which tiles are wire).
3. Route the stuck nets first (`routeFirst`), then everything else including the removed net, with the usual iterations.
4. Keep the result only if FEWER nets are stuck than before; otherwise put the copy back (planes, wire log, via records, route
   statistics) and try the next candidate. So rip-up can never leave the layout worse than it was.

## Metrics used (all over the 38 cells)
- **unrouted nets**: nets that the layer loop gave up on (still in more than one piece after the last iteration). This is the completeness measure;
  `STATS ... unrouted=` per cell. It is more honest than length, because length only counts nets that were routed.
- **length / bends / vias**: as before (routes taken back are not counted).
- **dead fronts**: searches that ran out of room. **ripups**: trials made (kept or not). **time**: all 38 cells.

## Results
| search | unrouted | length | bends | vias | dead | time |
|---|---|---|---|---|---|---|
| plain A* | 0 | 7433 | 436 | 89 | 97 | 4 s |
| plain A* + rip-up | 0 (nothing to do) | 7433 | 436 | 89 | 97 | 4 s |
| depth 1 | 4 (2 cells) | 7853 | 430 | 95 | 1367 | 12 s |
| depth 1 + rip-up | **0** | 8555 | 448 | 97 | 1639 | 13 s |
| depth 2 | 2 (ggc3n12x0) | 7634 | 436 | 93 | 1338 | 12 s |
| depth 2 + rip-up | 2 (unchanged, all trials taken back) | 7634 | 436 | 93 | 3800 | 27 s |
| depth 3 | 1 (XNOR2X1) | 7452 | 412 | 96 | 184 | 4 s |
| depth 3 + rip-up | 1 (unchanged) | 7452 | 412 | 96 | 324 | 6 s |
| depth 5 | 0 | 7775 | 411 | 92 | 214 | 5 s |
| interval | 4 (2 cells) | 7059 | 369 | 83 | 1991 | 12 s |
| interval + rip-up | **0** | 7495 | 380 | 88 | 1823 | 12 s |
(The length rise after rip-up is the nets that now get routed; before, they were missing from the total.)

## What it does not fix yet
The two cells left (ggc3n12x0 at depth 2, XNOR2X1 at depth 3): the log says "other end outside the region this port can reach",
i.e. the pin is walled in by things a plane-wire rip-up cannot remove (via pads on met1, diffusion squares, wires of other layers).
Next candidates: rip the nets' li / pad structures too, or rip more nets at once, or re-order the nets.

## Bugs found on the way (existing code, now fixed)
Two stale-pointer bugs in `Switch_Routing.hpp` (found with AddressSanitizer once rip-up changed the tile shapes): `attemptSwitchRouting` used the
second tile found before the first via was placed, and `placeViaStack` used the anchor tile after pad insertion; both now find the tile again by position.
Also: `llabs(LONG_MIN)` in the interval search (infinite outer tiles) fixed.
