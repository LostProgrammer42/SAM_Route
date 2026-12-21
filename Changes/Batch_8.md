# Batch 8: two studies (interval entry points, placement pre-pass). Both OFF by default.

## 1. Edge-interval search (`searchIntervalPath` in `Search.hpp`, switch `SAM_INTERVAL=1`)
The wire may cross into a neighbour tile at several places along the shared edge (straight ahead, lined up with the target,
or either end) instead of one point. The state is (tile, entry point, orientation of the last segment), so bends are counted
for real (the L-turn inside a tile is worked out, not guessed).
| 38 cells | plain A* | interval |
|---|---|---|
| time | 4 s | 12 s |
| length | 7433 | 7059 |
| bends | 436 | 369 (383 vs 564 before straightening) |
| vias | 89 | 83 |
| dead fronts | 97 | 1991 |
| unfinished cells | 0 | 2 (AOI22X1, ggc3n12x0) |
Not "better on all fronts", so not the default. Cause of the failures: tighter wires hug the pads and later nets find
"no ports" (no room to leave a port). Idea: reserve the port exits of unrouted nets so wires keep clear (helps every search mode).
Also fixed on the way: a failed search after a restart now reports the union of all tiles it looked at, and the router prints why a pair was skipped
(`pair skipped: ...`, `SAM_DEBUG=search`).

## 2. Placement pre-pass (study, `Tools/reorder.py`, python, not part of the router)
Finds the transistor chains (connected diffusion + gate poly, per row) and reorders / mirrors whole chains left-right, then slides
them so gate pins line up. Moves are rigid, labels move with the chain, so the transistor list cannot change. Cost = x-extent of every
net (gate nets x2) + 40 per pair of gate nets that cross between the rows (poly cannot cross poly).
Findings on the 38 cells:
- 30 of 38 cells have ONE chain per row, so chain reordering has nothing to move. Only 8 have 2-3 chains per row.
- Of those 8 only 3 change: gffx0 (cost 222 -> 180), ggc3n12x0 (362 -> 216), MUX2X1 (234 -> 227). XOR / XNOR are already best in this cost (400 -> 400):
  the generator already puts the chains in a good order and aligns the n and p chains in columns.
- Routing the changed cells: gffx0 total length 610 -> 566 (-7 %); MUX2X1 380 -> 391 (+3 %); ggc3n12x0 shorter wire (915 -> 693)
  but poly no longer finishes. Magic DRC of the reordered, unrouted cells: 0 errors.
- First version without the crossing price made var__one__bit and ggc3n12x0 fail on poly (gate nets crossed).
Conclusion: level-1 reordering gives little. The room is inside a single chain (which gate sits where: the Euler-path / gate-order problem),
and the long poly routes in XOR come from a signal and its complement being in different chains.

## 3. Port-exit reservation (`portReserve` in `Router.hpp`, `SAM_RESERVE=n`, off by default)
When routing a pair, shapes of OTHER nets that are not fully routed get `n` extra cells of bloat, so a wire keeps clear of their ports.
If the pair cannot be routed that way, it is tried again with the normal bloat.
| 38 cells | off | plain, n=3 | interval, n=2 | interval, n=3 |
|---|---|---|---|---|
| time | 5 s | 6 s | 6 s | 10 s |
| length | 7433 | 7503 | 7623 | 7348 |
| bends | 436 | 433 | 368 (359 at bend price 8) | 348 |
| vias | 89 | 102 | 104 | 103 |
| dead fronts | 97 | 97 | 59 | 388 |
| unfinished | 0 | 0 | 0 | 1 |
(n=1 and n=2 on the plain search are worse: thousands of dead fronts.)
Magic (with cleanup): off 5 errors / 3 cells; plain n=3 8 / 5; interval n=2 6 / 6, including 4 "poly touching diffusion" boxes in
gcelem2x0 and gcelem3x0 (interval wires). Without cleanup: off 48 / 17 cells, plain n=3 35 / 17.
Reading: reservation makes the interval search complete all 38 cells (what failed before) with the fewest bends, but costs about 3 % length and
15-17 % more vias, and DRC is not better. So no setting is better on every front; left off.

## 4. Euler-path study (`Tools/euler_study.py`, python, nothing in the router)
How much could re-ordering the gates INSIDE a chain (not only whole chains) save? Idealised model: each transistor one slot of 7 cells,
a diffusion break 6 cells; every ordering/orientation of each row that keeps neighbours sharing a net (fewest breaks) is tried against every other row ordering;
cost as in `reorder.py`. Cost now -> best:
XOR / XNOR 309 -> 171, ggc3n12x0 248 -> 98, gffx0 164 -> 70, gac1x0 114 -> 56, ggc3n11x0 156 -> 98, MUX2X1 196 -> 154, var__one__bit 148 -> 70,
OAI21X1 44 -> 14, AND2X1 / OR2X1 52 -> 34, gcelem2/3 132 -> 124 / 160 -> 152 (little), NAND/NOR/INV: nothing to gain.
This is an upper bound on a simplified model (it ignores transistor widths and the real diffusion shapes). To use it, the chain geometry has to be rebuilt
for the new order (gate poly, lead-ins, diffusion nodes with their steps), i.e. a small cell generator of our own; not done.
