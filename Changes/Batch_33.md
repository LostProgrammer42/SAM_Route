# Batch 33 - last small gripes: fat poly, stub ears, pins far from the gate

## 1. A wire leaves a wide stub from the end that faces the run (`slidePortTowardsRun`, Search.hpp)
- g1n_0x0 net 3: the search only offers the middle of a wide stub as a start. The wire went up from mid-stub, then ran back along the stub to the pad. The pocket between stub, leg and run was filled by the cleanup, which gave the fat block of poly. (Cleanup only fills that pocket; the shape was already a U.)
- Fix: after the path is found, if it leaves the stub, turns, and then runs along the stub's edge, the start slides along the edge towards the run, as far as the stub reaches and the space is free. `SAM_NO_TOWARDS=1` turns it off.
- Other cells that had the same shape got shorter too: gac1x0, gcelem3x0, ggc3n11x0, ggc3n12x0 ...
- Tried first and dropped: extra start points at both ends of every edge. It fixed nothing in g1n_0x0 and made buf_arbiter and MUX2X1 worse.

## 2. Ear when the wire runs under a stub (`trimOverhangAtEnd`, Search.hpp)
- ginvx5 net 3 (and in[0] in the same cell): the wire ran under two stubs and began 1 unit left of the first. The earlier fix needed stubs on both sides of the wire; one side is enough now.

## 3. A pin far from its gate gets a second chance (`routeWithSecondChance`, Options.hpp)
- buf_arbiter__mx nets 4 and 6: the pin pads were made after routing. The li wires had taken the room next to the gates, so the pads went outside the cell and the poly looped around it.
- Now STATS also reports `missing=` and `maxpin=` (the most poly one pin added). If maxpin is more than 40 the cell runs again with the pins planned BEFORE the routing (`SAM_EARLY_PINS=1`), and the better run is kept: unrouted, missing pads/pins, detour, length. Only cells with a long pin bridge run twice (1 of 43). `SAM_NO_RETRY=1` or `SAM_ONE_TRY=1` turn it off.
- buf_arbiter__mx: poly 273 -> 126, detour 213 -> 122.

## Net 8 pad in g1n_0x0 (pad too high)
- The pad is ranked by the cost of the bridge from the stub (a dry-run route), not by a bend price. With the new start it now sits right above the stub (y 37..40 instead of 51..54). Nothing was changed in the site search itself.

## Results (depth 3, your 43 cells)
- length 10884 -> 10465, bends 467 -> 443, detour 1961 -> about 1870, all routed, DRC 43/43, connectivity clean, supplies 86/86, every port has a pin. Mirrored 76 and snn 74: DRC clean.
- Run time about the same (65 s for the 43).
- Not better: MUX2X1 (detour 54 -> 110) and MUX2X1__mx (43 -> 71): the new start point changes which nets hop to met1 there.

## Also fixed: use after free in the wire drawing loop (Router.hpp)
- The loop that draws a path read the attribute and net of the start tile (`src`) after drawing a piece, and drawing can merge and free that tile. Found by the address-sanitizer build on MUX2X1 once the new start points were in. The two values are now read once before the loop. It was latent before; the route shapes of a few cells changed slightly with the fix.
