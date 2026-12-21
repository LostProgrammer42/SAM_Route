# Batch 5 — via placer follows the poly-contact rule

### Layers.hpp
- `cachePolyCutToNdiff / cachePolyCutToPdiff` (3 and 4), filled by `initTech()` from `layout.conf` (`polysilicon via nspacing / pspacing`).

### Switch_Routing.hpp
- `polyCutClearOfDiffusion(planeRoots, stack, x, y)`: for stacks with a poly cut, the 3x3 cut must keep 3 from n-diffusion/n-transistor and 4 from p-diffusion/p-transistor (measured on the real plane). Explain it as: "is this pad's poly contact far enough from diffusion?".
- `padFreeBloated(..., planeRoots)` calls it first; `findViaSites(..., planeRoots)` passes the real planes through; `placeViaStack` supplies them.
- `ViaOptions::radius` 12 -> 18 (how far from the anchor to look for a site). With the new rule every site near the anchor can be illegal, and at 12 cell `ggc3n12x0` stopped finishing.
  I also tried "search wider only when nothing is found": worse (3990 dead fronts), so it is a plain 18.

### Results, all 38 cells (batch 3 baseline -> now)
| | before | now |
|---|---|---|
| total wire | 7218 | 7537 (+4 %: legal sites are further away) |
| bends | 512 | 538 |
| dead fronts | 367 | 557 |
| cells with an unfinished met1 net | 1 (g0n1n2naa) | 1 (same one) |
| magic DRC: poly contact to diffusion (pc to ndiff/pdiff) | 4 errors | 0 |
| magic DRC: poly to diffusion < 1 | 2 | 0 |
| magic DRC total | 63 in 14 cells | 65 in 14 cells (other kinds, see below) |

### Still failing in magic DRC (wire side, not the via placer)
li spacing<3 (10), met1 spacing<2 (8), li width<3 (6), poly width<2 (5), poly spacing<3 (5), met1 width<2 (3).
Worst cells: see routed_drc6.txt. These come from jogs, stubs and the bridge pieces.

