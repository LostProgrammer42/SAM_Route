# Batch 22: contacts on diffusion and poly, planned before routing; cleanup that knows where it is needed

Before this batch the output had **no contact cuts** (`ndc`, `pdc`, `pc`) on diffusion or poly, so a cell was
not really connected: poly gates and diffusion were only joined on paper. v26 had short, clean routes partly because
that work was missing. This batch writes the cuts and makes the router plan for them. All numbers are the 38 cells
in `Test_Cells`, li first, cleanup on.

## What changed

| Area | Change |
|---|---|
| Diffusion cuts | Every diffusion pad on li gets a cut (`ndc` / `pdc`), centred in the pad, written by `exportRect`. Where the cut goes is chosen by `diffusionPadOrigins` (`Switch_Routing.hpp`): diffusion of the right type all round it (the layout.conf surround), which also keeps it clear of the gate. The diffusion may be the unlabelled `#` strip next to the net's own tile. If no spot qualifies the old spot is used so the net stays connected. |
| Stacked contacts | A hop `mcon` may sit exactly on top of a diffusion cut (magic accepts coincident cuts, 1 unit off is an error). `viaCutClearOfDiffusionCuts` and `viaCutClearOfOtherVias` check every new cut against all cuts already placed (exactly stacked, or the cut spacing). |
| Poly contacts | The poly-to-li via (`pc`) is planned **before any routing**, while the gate stubs are free (`SAM_Route.cpp`, li first). Gate stubs now carry the net name, so they count as anchors (`gateStubsAreNamed`). Anchors are ranked by their best pad site, sites by what the poly bridge would really cost (`sortAnchorsByBestSite`, `sortSitesByBridgeCost`, using a dry run of the router). A pad flush on a stub is the first choice (`flushOnly`, `padCoversStubWidth`). |
| li pad on a poly contact | 3 x 5 (the licon li surround from layout.conf), not 5 x 5 (`topW/topH` in `ViaRule`, `padOnLayer` now takes the layer index). The 5 x 5 pad blocked most sites. |
| Poly pad spacing | Poly pads are also checked against the real poly plane. The bloated plane keeps only one net where two bloats overlap, so a pad could slip in next to another net's stub. |
| Rip-up and failed paths | Wires drawn over a pad took that part of the pad with them when removed. `restoreNetPads` (`RipUp.hpp`) draws a net's pads again. A path whose later piece cannot be drawn is now taken back whole (`takeBackWires`), no more dead-end stubs. |
| Better ends for a long route | When a poly / main-metal route is much longer than the straight distance, other tile pairs of the same shapes are tried (a gate's top stub, middle, bottom stub) and the cheapest kept (`findCheaperEnds`). |
| Cleanup | The edge step only fills where magic really complains: the END of a long thin piece, not the side of a fat pad (`isEndOfRun`). A push that has begun continues (`pushed`). Gaps exactly as wide as the spacing are filled when closed on one side (slots). A gate is no obstacle to its own net (`gateNet`). |
| Search guard | If the came-from links of a search form a loop the route counts as not found (it ran out of memory on one mirrored cell in A*). |

## Results (38 cells)

| | v26 (no contacts) | now |
|---|---|---|
| A* | 4908 length, 0 unrouted, 0 DRC | 6741, 1 unrouted (ggc3n12x0 `out`), 2 DRC |
| depth 3 | 5087 | 6829, 0 unrouted, **0 DRC**, 0 opens |
| interval | 5026 | 6565, 0 unrouted, **0 DRC**, 0 opens |
| depth 1 | 4946 | 6935, 3 unrouted, 0 DRC |

Length is higher than v26 because v26 left poly and diffusion unconnected; the contacts and their bridges are real wire.
Cleanup adds far less metal: li edge cells 1849 -> 401, met1 999 -> 7.

Mirrored + shifted set (76 cells): depth 3 and interval route all 76, 0 DRC, connectivity clean; A* routes 76, 2 DRC
(the same two as on the originals). ASAN clean in A*, depth 3, interval and met1-first.

## Known gaps

- ggc3n12x0 net `out` stays unrouted in A* and depth 1 (and `out` in gac1x0 / ggc3n11x0 at depth 1).
- A* DRC: XNOR2X1 (a 1-unit poly jog at a bridge) and g0n1n2naa_01ox0 (a li wire cannot be widened without breaking spacing to a neighbour pad).
- `SAM_MET1_FIRST=1` still places the poly contacts after met1 and shows connectivity opens. Only li first is trusted.
- Contacts on a diffusion strip too small for a legal cut use the old spot (DRC error visible, net still connected).

## Checking it

`Scripts/Sweep.sh --check --drc` (add `SAM_DEPTH=3` / `SAM_INTERVAL=1`); `Tools/check_connectivity.py` now reports
`netOpens`: a named net whose poly, diffusion, li and met1 (joined through the cuts) form more than one piece.
