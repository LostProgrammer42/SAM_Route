# Batch 4 — Step 3: layer names follow layout.conf, at the file boundary only

### What changed
- Rules.hpp: also reads the device layer names (`diff.ntype/ptype/nfet/pfet`).
- Layers.hpp: `fileNameToAttr` / `attrToFileNames` tables, built by `initTech()` from Rules (not typed in):
  li = `m1`, met1 = `m2`, cuts `pc`, `mcon` (the via name comes from layout.conf `vias`), diffusion `ndiffusion/pdiffusion`.
  `fileLayerToAttr(name)` = name in a file -> router layer. `attrToFileLayers(attr)` = router layer -> file lines.
  Old short names `ndiff/pdiff` are still accepted on read. Internal names (L_LI, L_M1, "li", "m1") are unchanged,
  so debug output and the visualizer are unaffected.
- Layout_Files.hpp `loadRectsFromFile`: uses `fileLayerToAttr`; unknown layers (cut layers such as pc) are skipped.
- Layout_Files.hpp `exportRect`: writes `rect <net> <layer> ...` with the layout.conf names. A contact tile writes two lines
  (POLYCON -> polysilicon + pc, LIBRDRCON -> m1 (li), MCON -> m2 (met1) + mcon), so the conductor under a cut is not lost.
  The old inrect/outrect-from-ioMap branch is gone (ioMap only ever held "rect").
- SAM_Route.cpp: the layer list on the command line uses the same names: `./Route cell.rect polysilicon,m2`.
  `m1` (= li) is refused with a message, because li is reached through vias, not routed directly.
- Scripts/*.sh and baseline: `polysilicon,m1` -> `polysilicon,m2`. **Old command lines with `m1` now mean li!**

### Checks run
- All 38 cells: STATS lines identical to the baseline; routed geometry identical after translating the names (0 cells differ).
- Tools/drc_magic.sh (new): runs magic `drc check` with the techgen tech on any .rect. A deliberate poly gap-2 case is flagged.

## Findings from magic DRC on our routed output (38 cells; 24 clean, 14 with errors, 63 errors total)
Rule kinds seen (count of rule types x occurrences): li spacing<3 (10), li width<3 (7), poly spacing<3 (7), met1 spacing<2 (6),
met1 width<2 (4), poly width<2 (3), poly contact to p-diffusion <4 (2), poly contact to n-diffusion <3 (2), poly to diffusion <1 (2).
Worst: ggc3n12x0 (12), gac1x0 (8), gffx0 (7), ggc3n11x0 (6).
1. The poly-contact-to-diffusion rule (3 to ndiff, 4 to pdiff, `polysilicon via nspacing/pspacing`) is read into Rules but the router never uses it.
2. Some wire pieces land at negative coordinates (e.g. y = -3 .. -11 in gffx0 and others), outside the cell. ACT recomputes the outline from shapes, so that would grow the cell.
3. Diffusion terminals are still met1 squares directly on diffusion: no ndc/pdc cut, no li, no mcon. magic does not flag it (nothing is drawn wrong), but it is not a contact.
   The cell is not electrically connected from met1 down to diffusion. (Also no pins on li, no supply pads: your "later" items.)
4. Narrow li / met1 pieces (width 1) at jogs and pads.

