# Batch 18 - junction tidy: slide the port along the pad (item 3)

Measured first: 268 routed paths over the 38 cells, 23 had a Z-jog (a short step of <= 4 between two parallel runs), 21 of them right at a pad.
Cause: the search leaves a pad from one fixed port (usually the middle of the edge). When the wire then has to run at another height,
it steps over straight away, although the pad's edge is long enough to leave at that height.

Change
- `Search.hpp`: `slidePortToStraighten(path, atEnd, ...)` - if the path goes  port -> short leg -> turn -> run (same direction),
  slide the port along the pad edge to the height of the run, when the edge reaches that far (wire stays fully on the edge) and the
  short piece is free. The Z collapses into a straight line. Both ends are tried.
- `Router.hpp`: called with `landWholeWidth` just before the wire is inserted. `SAM_NO_SLIDE=1` turns it off.

Result: Z-jogs 23 -> 10. The 10 left are real: the two pads have no height in common (e.g. INVX8: pad edges reach y 32..35 and 29..31),
so a jog between them cannot be removed by sliding.
Dead-end spurs: none found in the router's output (checked A* on 5 cells); the "bits" in older pictures were poly pads/vias, gone since v12.

Results, 38 cells (len / bends / vias, rip-ups, magic; connectivity clean everywhere; ASAN clean A*, d1, d3, interval)
| mode | before (v17) | now | rip-ups | magic |
|---|---|---|---|---|
| A* | 4916 / 245 / 30 | 4902 / 223 / 30 | 0 | 0 |
| depth 1 | 4856 / 229 / 38 | 4848 / 215 / 38 | 0 | 2 |
| depth 2 | 4980 / 237 / 34 | 4971 / 223 / 34 | 0 | 0 |
| depth 3 | 4936 / 236 / 38 | 4925 / 218 / 38 | 0 | 0 |
| depth 5 | 5013 / 237 / 34 | 5003 / 219 / 34 | 0 | 0 |
| interval | 5039 / 224 / 32 | 5033 / 212 / 32 | 1 | 0 |
A* without cleanup: 8 magic boxes (was 11).
