# Batch 11 - rip-up widened and switched on by default

Code changes
- `Router.hpp`: `ripUpCandidates(victims)` - every victim alone (best 6), then pairs of the best 4.
  "First pull out one net at a time; if that is not enough, pull out two together."
- `Router.hpp`: `netsWithWires(layer)` - last resort candidate = start the layer over with the stuck nets routed first.
- `SAM_Route.cpp`: rip-up default is now on (`SAM_RIPUP`, default 12 attempts per run, 0 = off).
  It only runs after a layer gave up, so default A* (never gives up on the test cells) is unchanged.

Results, 38 cells (len / bends / vias / unrouted nets / time)
| mode | no rip-up | with rip-up |
|---|---|---|
| A* (default) | 7433 / 436 / 89 / 0 / 5s | same, never needed |
| depth 1 | 7853 / 430 / 95 / 4 | 8555 / 448 / 97 / 0 |
| depth 2 | 7634 / 436 / 93 / 2 | 8089 / 453 / 93 / 0 |
| depth 3 | 7452 / 412 / 96 / 1 | same, 1 left (XNOR2X1) |
| depth 5 | 7775 / 411 / 92 / 0 | same, never needed |
| interval | 7059 / 369 / 83 / 4 | 7495 / 380 / 88 / 0 |

Magic DRC (with cleanup): A* 5 errors/3 cells, depth 5 6/4, interval 6/5, depth 1 19/9.
ASAN clean on depth 1, depth 2 and interval over all 38 cells.

Known limit: XNOR2X1 depth 3. Net B's gate lead-in is walled in by neighbouring lead-ins and the `#` end-cap poly is not
offered as a port, so no rip-up order can help. This is a port-generation question, not a rip-up one.
