# Batch 10 - Euler re-chaining pre-pass (study only, NOT in the router)

New file: `Tools/euler_reorder.py` (Python prototype, splice style: only the transistor/diffusion/poly-lead-in
shapes of a row are regenerated, everything else is kept). A row is rebuilt only if rebuilding it at its original
positions reproduces the original geometry exactly (round-trip check), so irregular rows are left alone.
Chains are split by real diffusion contiguity (shared node tile), not by equal net labels.

Search: coordinate descent over re-chainings, cost = net x-extents (gate nets x2) + crossing price
+ 500 per gate whose n and p transistor are not in the same column.

Checks: transistor multiset identical in every output; magic DRC 0 errors on all 38 reordered, unrouted cells.

Which cells change (6 of 38): INVX8, ginvx4, INVX4 (inverters), OAI22X1, gffx0, g0n1n2naa_01ox0.

Routing results (default A*):
| cell | before: bends / unrouted | after: bends / unrouted |
|---|---|---|
| INVX8 | 14 / 0 | 6 / 0 (m1 120->105) |
| ginvx4 | 17 / 0 | 6 / 0 (m1 203->155) |
| INVX4 | 10 / 0 | 4 / 0 (m1 98->66) |
| OAI22X1 | 9 / 0 | 9 / 3 |
| gffx0 | 34 / 0 | 10 / 4 |
| g0n1n2naa_01ox0 | 27 / 0 | 32 / 4 |

Finding: the idealised bound (earlier study) does not survive routing. Merging chains removes the gaps the
router uses as channels/ports for poly lead-ins, so the shorter, denser cells fail to route ("pair skipped: no ports").
Not kept. Only the inverter case (pure improvement) is real, and it is small.
Possible follow-up: keep the chain gap (do not compress) and only permute within chains.
