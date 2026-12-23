# Batch 32 - rip-up and repair for a missing pad / pin, pin check ignores old breaks

## 1. Repair (`Header_Files/Repair.hpp`, called from main after the pad and pin steps)
- When a supply pad or a signal pin is still missing after routing: snapshot, take every li and met1 wire off (pads, vias, diffusion contacts stay), place the pads and pins on the bare layer, route again around them.
- Kept only if fewer pads/pins are missing and no net is stuck. Otherwise the snapshot is put back, so a cell can never get worse.
- Runs only for cells that still miss something (3 cells of 43), so the run time of the others is unchanged. `SAM_NO_REPAIR=1` turns it off.
- var__one__bit_3f_4 now gets its Vdd pad (it was the one PWRoute failure on the base cells).

## 2. Pin poly check ignores breaks that were already there (`polyOfNetIsClean`)
- XNOR2X1__mx pin B: the net's poly already broke the check near (40,40) before any pin was added, so every pin attempt was refused ("no metal").
- Now the check returns the full set of bad cells; a pin is only refused for bad cells that were not there before it.

## 3. Wire does not step sideways inside its stub (`cutJogOffStub`, Search.hpp, poly only)
- var__one__bit_3f_4__mx pin wt: the bridge started on the stub, stepped 1 right (the left side is blocked by the neighbour pin's pad), then ran up. The part of the wire right of the stub sat over the diffusion edge.
- Fix: drop the step and start the wire where it leaves the stub's end. Poly only (on li the thin overlap broke the width rule in gcelem2x0__mx). `SAM_NO_JOG=1` turns it off.

## 4. Pin check: diagonal cells joined by poly are not a notch (`polyOfNetIsClean`)
- The notch test looked at any two own cells up to 3 apart; two cells of one stub+wire shape counted as a notch. Now cells with own poly on the straight line between them count as one shape.

## 5. Ports that block each other (`addSignalPins`)
- With the looser check above, b took a spot that left no room for a in buf_arbiter. When a port is still without a pin after the reorder, the pads that were placed are banned for the next run (up to 6 runs, best run kept).

## Results (depth 3)
- 43 cells: all routed, DRC 43/43, connectivity clean, supplies 86/86 (was 85), ports without pin 1 (was 2). Mirrored 76 and snn 74: DRC clean, same counts as before.
- With 3-5: your 43 cells have 86/86 supply pads and every port has a pin; DRC 43/43, mirrored 76 and snn 74 DRC clean, connectivity clean.
- Still open: AND2X2__sh GND pad (shifted copy in the mirrored/snn sets, 'li does not join' even on the bare layer).
