# Batch 13 - wires land on the middle of the metal they join

Problem: the search ends a wire at the nearest point of the target tile, often the tile's corner. A 2-wide wire centred
on the corner of a 2-wide stub hangs half off it and leaves a 1-unit staircase (poly width < 2 in magic).

Code
- `Search.hpp`: `landWholeWidth(path, atEnd, ...)` - if the first/last straight run ends on metal of its own net, slide that run
  sideways so the wire sits fully on the metal. Only done when the new bits are free on the bloated plane and the metal is at least as wide as the wire.
- `Router.hpp`: called on both ends of every path just before the wire is inserted. `SAM_NO_LAND=1` turns it off.

Results (38 cells)
| mode | len / bends / vias | magic errors before -> after |
|---|---|---|
| A* | 4987 / 261 / 28 | 9 -> 4 (XNOR2X1 2, XOR2X1 2) |
| depth 1 | 4949 / 238 / 34 | 13 -> 7 |
| depth 3 | 5009 / 245 / 34 | 5 -> 5 |
| depth 5 | 5067 / 244 / 32 | 5 |
| interval | 5154 / 233 / 26 | 6 -> 1 |
Connectivity checker clean (0 opens, 0 shorts) in A*, depth 1, interval; ASAN clean.
Left: only poly spacing (wire 2 from a foreign stub; the legacy poly bloat trim). Poly width errors are gone.
