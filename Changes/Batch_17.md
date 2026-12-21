# Batch 17 - take the layer hop when a detour is longer than two vias are worth

Seen on AND2X2 (depth 3): `_Y` went 49 long between points 27 apart, round the left of the cell, because a Vdd wire on the same
layer cut across the middle. The router has a layer hop (switch routing: metal -> li -> metal) but only tried it when the route
was 24+ longer AND 1.8x the straight distance. `_Y` (49 vs 27) just missed it.

Change (`Router.hpp`): hop when cost > ideal + 20 (about 10 per via, two vias per hop). The 1.8x factor is gone.
`SAM_HOP_ADD=n` changes the 20 for experiments.

Threshold sweep, A* / depth 3 / interval (length, bends, vias):
| rule | A* | depth 3 | interval |
|---|---|---|---|
| old: +24 and 1.8x | 5002/251/26 | 5051/249/30 | 5176/234/24 |
| +24 | same | same | 5158/232/24 |
| +20 (chosen) | 4916/245/30 | 4936/236/38 | 5039/224/32 |
| +16 | 4746/223/44 | 4871/228/46 | 4839/211/52 |
| +12 | 4686/218/58 | 4795/221/58 | 4785/196/66 |
Each step down saves length and bends but adds vias: +20 is the point where the saving is still clearly worth the vias.

Results with +20, 38 cells (length / bends / vias, rip-ups, magic errors; connectivity clean in all modes)
| mode | len / bends / vias | rip-ups | magic |
|---|---|---|---|
| A* | 4916 / 245 / 30 | 0 | 0 |
| depth 1 | 4856 / 229 / 38 | 0 (was 9) | 2 |
| depth 2 | 4980 / 237 / 34 | 0 | 0 |
| depth 3 | 4936 / 236 / 38 | 0 | 0 |
| depth 5 | 5013 / 237 / 34 | 0 | 0 |
| interval | 5039 / 224 / 32 | 1 | 0 |
A* without cleanup: 11 magic boxes. ASAN clean (A*, depth 1, depth 3, interval).
Not done: why a hop sometimes cannot place its via stack (would let the hop work in more cases).
