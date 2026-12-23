# Batch 34: no climb to the tile middle (`flattenPushOut`)

## What was seen
In gac1x0 (net 3) and gcelem3x0__mx (net 6) the poly left a fat stub, climbed about 4 units, ran across and came
back down, even though going straight across at the stub's height was free. The mirrored gac1x0 did go straight out.
It was not diffusion spacing (an earlier guess of mine was wrong): the same diffusion sits beside the mirrored stub.

## Cause
The tile search moves between tile edge midpoints. In a tall empty tile the midpoint of the tile edge is the middle
of the tile, so the path goes up to it. `straightenPath` never touches the first and last runs (the push-outs from
the ports), and a path of 4 corners `out, across, back` has nothing but those two runs, so the U stayed.

## Change
`Header_Files/Search.hpp`: new `flattenPushOut(path, atEnd, bloatedRoot, srcRef)`.
If the path starts out-across-back (4 corners) it tries the plain L (across at the port's level, then the last run) and
keeps it only if both pieces are free and the path is shorter. Called for both ends in `Router.hpp`, after the slides
and before `landWholeWidth`. Off with `SAM_NO_FLATTEN=1`.

How you'd explain it: "don't climb to the middle of the tile if you can go straight across at the stub's height."

## Result (user's 43 cells, depth 3)
| | len | bends | vias |
|---|---|---|---|
| before (v49) | 10465 | 443 | 384 |
| after | 10423 | 429 | 384 |

7 cells change (gac1x0, gcelem2x0__mx, gcelem3x0__mx, ggc3n11x0, ginvx5, INVX4, INVX8), none worse on length, bends or vias.
DRC 43/43 clean, connectivity clean, supplies 86/86, no port without a pin.
