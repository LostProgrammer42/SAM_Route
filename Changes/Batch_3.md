# Batch 3 — Step 2: bloat derived from the rules (output identical)

### What the experiment showed (all 38 cells, bloat poly/li/met1, scratch copy)
| setting | wire length | dead fronts | DRC (width/spacing/area, prototype checker) |
|---|---|---|---|
| 3/5/3 (current) | 7218 | 367 | clean except `ggc3n12x0` (15 poly + 25 met1 spacing pairs) |
| li 4 | 7346 | 87 | 1053 li spacing violations, 8 cells |
| li 6 | 7240 | 478 | same as current |
| met1 2 | 7421 | 362 | 4172 met1 violations, 30 cells |
| met1 4 | 5706 | 902 | clean, but many routes fail (shorter length is NOT better) |
| poly 2 | 7065 | 89 | poly violations in 3 cells |
| poly 4 | 7221 | 368 | same as current |
Reading: li and met1 are at the exact minimum that is DRC-clean. Formula that reproduces them:
`bloat = spacing + ceil(wire width / 2)` -> li 3+2 = 5, met1 2+1 = 3. Diffusion 2 = poly-to-diffusion spacing 1 + half poly width 1.
Poly: formula says 4, 3 works as well -> kept as `LEGACY_POLY_BLOAT_TRIM = 1`.

### Layers.hpp
- `layerBloat(layer)`: was hard-coded 2/0/3/5/3; now returns cached values computed in `initTech()` from the formula above. Transistor stays 0 (gate is flanked by diffusion and its own poly).
- `LEGACY_POLY_BLOAT_TRIM`: the one number the rules do not explain.

### Tools/drc_proto.py
Throwaway prototype checker (python, rasterises at 1 lambda): width, spacing, minarea for poly/li/met1. Rules hard-coded for sky130l. Will be replaced by a real checker driven by Rules (step 6).

### Checks run
- All 38 cells identical to the baseline again (stats + md5 of Routed.rect).

### Findings (not fixed yet)
1. `ggc3n12x0` produces real DRC errors: poly gap 2 (needs 3) between a Vdd poly piece (29,25,34,27) and the input's GND poly (13,25,27,27); met1 gap 1 between internal nets #8 and #9 near (51,37,56,38) — that piece is 5 x 1, thinner than the met1 width 2.
2. `STATS len` goes DOWN when routes fail (met1 bloat 4: length 5706 but 902 dead fronts). The score needs "nets left unrouted" next to length.

