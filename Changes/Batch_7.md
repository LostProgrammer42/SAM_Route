# Batch 7: coalesce fix, A* search, path straightening

## 1. Coalesce after cleanup (`Cleanup.hpp`)
The router leaves a few filled tiles flagged `virt = 1` ("inserted, not yet committed"). The flag stops equal
neighbours from merging, so 225 tiles over the 38 cells never merged. New `commitAndCoalesce` clears the flag and
coalesces every plane; `finishGeometry(planeRoots, doCleanup)` runs cleanup then this. Exported rect lines: 3420 -> 3191. DRC unchanged.

## 2. A* search (new `Header_Files/Search.hpp`, used in `Router.hpp`)
The old search walked tile to tile taking the neighbour that looked closest to the target and backed up when stuck:
it finds *a* path, not a good one. `searchPath` now looks at all ways forward and returns the cheapest
(length + a price per bend). A node is (tile, direction entered); the wire enters a tile at the point nearest to where it left the last one.
Kept from the old search: the first move must follow the port's normal; own-net metal can be entered; reaching metal already joined to the target ends the route;
metal joined to the source is a valid place to leave from (search restarts there).
`SAM_OLD_SEARCH=1` brings the old walk back for comparison.

## 3. Straightening (`straightenPath` in `Search.hpp`)
After the path is found, any stretch between two corners that can be replaced by a straight line or one L-turn
(and the line is free on the bloated plane, legs at least one wire width) is replaced. The two port push-outs are never touched.
`SAM_NO_SMOOTH=1` switches it off. `SAM_BEND=n` sets the bend price (default 4; 0..20 made no real difference).

## Results (38 cells)
| | Batch 6 | A* only | A* + straighten |
|---|---|---|---|
| unfinished cells | 1 | 2 | **0** |
| total length | 7537 | 7200 | 7431 (all nets now routed) |
| bends | 538 | 564 | **436** |
| dead fronts | 557 | 441 | **97** |
| magic errors, with cleanup | 13 (4 cells) | | **5 (3 cells)**, all poly spacing |
| magic errors, no cleanup | 65 -> | | 48 (17 cells) |
Cleanup now adds: poly +1.3 %, met1 +7.9 %, li +19.3 %.

## 4. Look-ahead search (`searchLookahead` in `Search.hpp`)
Two fronts take turns (bidirectional). Each looks `n` moves ahead, scores every sequence (cost + bend price + distance
left), commits the first move(s) of the best one, and backs up (and never re-enters that tile) when boxed in.
Same restart-from-own-metal and finish-on-joined-metal rules as the full search.
Knobs: `SAM_DEPTH=n` (unset/0 = full A* of section 2, the default), `SAM_TARGET` (1 = each front aims at the other
port's fixed push-out tip, default; 0 = chase the other front's current point), `SAM_COMMIT=k` (moves taken per look, default 1).

| setting | time | length | bends | dead fronts | unfinished |
|---|---|---|---|---|---|
| depth 3, chase (first try) | 5 s | 8036 | 431 | 147 | 0 |
| depth 3, fixed target | 5 s | 7450 | 412 | 185 | 1 |
| depth 3, fixed, commit 3 | 10 s | 7289 | 426 | 760 | 5 |
| depth 5, fixed target | 6 s | 7775 | 411 | 214 | 0 |
| depth 6, fixed target | 18 s | 7578 | 406 | 1406 | 1 |
| depth 8, fixed target | 39 s | 7601 | 406 | 1479 | 1 |
| full A* | 4 s | 7433 | 436 | 97 | 0 |
Fixed targets fix most of the "chasing" problem (length 8036 -> 7450 at depth 3). Committing more than one move per look
makes more routes fail. Depth 5 or more gives the fewest bends but is slower and not always complete; the full search is still best on length, dead fronts and completeness.

## Still messy / next
- Some routes still go round the whole cell (blocked by bloat of earlier wires): that needs rip-up or a better net order.
- The cleanup is still what makes the layout DRC-quiet; the li area it adds is large.
