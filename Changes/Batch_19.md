# Batch 19 - quality rip-up (`improveDetours`), kept OFF by default

## What it does
After a layer finishes routing, find nets whose wire is much longer than the
straight distance between their two ports (a "detour"). For each one, take the
net that sits in its way out, route the detoured net first, then put the other
net back. Keep the result only if everything is still connected and the score
(length + bends + vias) got better by at least a margin. Otherwise the old
wires are put back (snapshot).

How you'd explain it: "rip out the net that is in the way, route the unlucky
net first, re-route the other, keep it only if the whole layer got better."

## Switches
- `SAM_QUALITY=N`  number of trial reroutes allowed (default 0 = off)
- `SAM_QUALITY_WORTH=D` smallest detour worth trying (default 20)

## Results (38 cells, --check --drc, connectivity clean everywhere)
| mode | setting | length | bends | vias | magic |
|---|---|---|---|---|---|
| A*       | off (v18)  | 4902 | 223 | 30 | 0 |
| A*       | worth 10   | 4802 | 199 | 42 | 3 |
| A*       | worth 6    | 4786 | 196 | 44 | 3 |
| depth 3  | off (v18)  | 4925 | 218 | 38 | 0 |
| depth 3  | worth 10   | 4957 | 217 | 48 | 2 |
| interval | off (v18)  | 5033 | 212 | 32 | 0 |
| interval | worth 10   | 4816 | 201 | 54 | 6 |

At the default worth of 20 only XNOR2X1 has a candidate and none of its
trials connect (planar conflict on poly), so nothing changes.
Lower worth gives real wins on single cells (INVX4 score 127 -> 60,
gffx0 238 -> 105, gac1x0 185 -> 125) but costs vias and adds DRC errors
(var__one__bit_3f_4: two m1 spacing boxes after the re-route).

## Decision
Not an improvement on all fronts, so it stays off. Code is kept because it
is small and isolated, and it is the natural place to start if the via cost
and the DRC cases get fixed (idea: count a via as more than a bend in
`routeScore`, and run the DRC-style spacing check on the trial before keeping it).

## Other changes
- `RipUp.hpp`: route log (`RouteRec`, `logRoute`), saved/restored with snapshots;
  `ripUpNet` removes a ripped net's routes from the run statistics.
- `Router.hpp`: `routeScore`, `netHasVias`, `improveDetours`, `logRoute` call.
- `SAM_Route.cpp`: hook after each layer finishes (only if `SAM_QUALITY>0`).
- Default behaviour is identical to v18 (checked: 4902/223/30, magic 0).

## Round 2 and final decision: REMOVED
Tried the two fixes: a via now costs `SAM_QUALITY_VIA` in the score (20 and 40).
(38 cells, worth 6, base = v18)
| mode | base | via 20 | via 40 |
|---|---|---|---|
| A*       | 4902/223/30 m0 | 4807/198/42 m3 | 4865/209/34 m1 |
| depth 3  | 4925/218/38 m0 | 4957/217/48 m2 | 4962/222/42 m2 |
| interval | 5033/212/32 m0 | 4825/201/50 m4 | 4985/212/36 m1 |
(length/bends/vias, m = magic errors)
Raising the via price removes the extra vias but also removes most of the gain,
and DRC errors (ggc3n12x0, gffx0) stay. Depth 3 gets worse on every number.
Never better on all fronts, so the pass is taken out of the code (route log,
`improveDetours`, hook). The Router part is saved in `Experiments/quality_rip_up.txt`
for reference. Code is back to exactly v18; results identical (4902/223/30, magic 0).
