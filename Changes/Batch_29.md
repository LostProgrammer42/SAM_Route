# Batch 29: supply pads and the first quadrant (the power step)

## What it does (after routing, nothing that was routed moves)
1. **Supply pads** (`Header_Files/Power.hpp`, new). Every supply net (names `global_vdd` / `global_gnd` from prs2net.conf, read in
   `Rules.hpp`) gets an li-met1 contact (mcon) with an **8 x 8 met1 pad**, labelled with the net, clear of other met1.
   - If the net already has an mcon (from a layer hop) the met1 around it just grows to 8 x 8. No new cut.
   - Otherwise a 4 x 4 li square is put where it joins the net's li (directly, or by a 3 wide li strip up to 8 units long),
     with the mcon in it and the pad round the mcon. A spot is allowed when: li square / strip keep li spacing (3) from other nets' li,
     the pad keeps met1 spacing (2) from other met1, the mcon stays off every licon and keeps cut spacing (3) from other mcons.
   - Best spot: nearest the top or bottom edge of the cell, on the 8-grid if possible, inside the cell.
   - The via is recorded (`ViaRecord`), so `finalizeVias` cuts the mcon like for any other via.
2. **First quadrant** (`exportRect` in `Layout_Files.hpp`). If any shape reaches below 0 or left of 0, the whole cell is moved right / up by a
   multiple of 8 (li track pitch, 8 x 4 outline grid keep their places). The `bbox` line moves with it and grows (to a multiple of 8 x 4) if shapes stick out.
3. `Tools/power_audit.py` now judges a pad as the union of its tiles (the file splits one pad into several tiles).

Switches: `SAM_NO_POWER=1`, `SAM_PAD=n`, `SAM_NO_SHIFT=1`. The STATS line ends with `pads=placed/asked`; a `shift:` line is printed when the cell moved.

## How you'd explain it
- "After routing, give each supply a small li square with a contact on it and a bigger met1 pad on top, in a free spot, near the cell edge."
- "If anything sticks out to the left or below, slide the whole cell over by whole tracks."

## Results (depth 3, `--check`, magic DRC)
| set | supply nets ready for PWRoute | magic DRC | notes |
|---|---|---|---|
| 43 curated cells | 84 of 86 | 43 of 43 clean | 26 cells shifted (24 by (0,8), 2 by (0,16)), none with negative coordinates after |
| 38 old cells | 74 of 76 | 38 of 38 clean | |
| 76 mirrored old | 151 of 152 | 76 of 76 clean | |
| 74 mirrored snn_v2 | 147 of 148 | 74 of 74 clean | |
Before this step 0 of 76. Routing (length / bends) is identical with and without the step; the `vias` figure in STATS now includes the new mcons.
A* and interval mode on the 43 curated: 39 / 40 cells with both pads, DRC clean except one interval-mode routing error (`XOR2X1__mx`, poly to active spacing, also there with `SAM_NO_POWER=1`, so not caused by this step). ASAN clean.

## Known limits
- A few cells have **no free spot** (AND2X2 GND, var__one__bit_3f_4 Vdd, and two others in the variant sets): the li round the supply is too crowded for a 4 x 4 li square. Fix needs a li rip-up (or reserving the pad before routing), not done.
- Signal pins are not part of this step (102 nets, mostly poly-only gate inputs, still have no metal shape): see `Changes/Power_Plan.md` section 3.
- Not yet run through the real PWRoute flow.
