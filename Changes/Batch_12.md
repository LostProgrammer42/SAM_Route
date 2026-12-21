# Batch 12 - gate stubs become ports (connectivity-safe)

Code
- NEW `Header_Files/Gate_Stubs.hpp`: `giveGateNetToStubs` - before shapes enter the planes, the transistor and the `#` poly
  end-cap on the far side of its labelled lead-in get the gate net. Lead-in + transistor + stub are then ONE connected piece:
  * the stub's far end becomes a port (a second way out of the gate);
  * a stub never routes to its own lead-in / sibling stub (already one piece).
- `Layout_Files.hpp`: loader reads all lines first, calls the pre-pass, then inserts (two passes).
  `exportRect` writes transistors as `#` again (a gate is not a net in the file). Stubs keep the gate net.
- `SAM_NO_GATE_STUBS=1` turns it off (control runs).
- NEW `Tools/check_connectivity.py`: opens (a gate net in >1 piece, joined through poly, gates, cuts) and shorts
  (different nets touching on one layer), plus "no net name lost".

Results, 38 cells (len / bends / vias / unrouted)
| mode | before (v11) | now |
|---|---|---|
| A* | 7433 / 436 / 89 / 0 | 4981 / 262 / 28 / 0 |
| depth 1 | 8555 / 448 / 97 / 0 (4 via rip-up) | 4945 / 237 / 34 / 0 (no rip-up) |
| depth 2 | 8089 / 453 / 93 / 0 | 5013 / 244 / 34 / 0 |
| depth 3 | 7452 / 412 / 96 / 1 | 5010 / 245 / 34 / 0 |
| depth 5 | 7775 / 411 / 92 / 0 | 5062 / 244 / 32 / 0 |
| interval | 7495 / 380 / 88 / 0 | 5151 / 233 / 26 / 0 |
Run time 3 s for the sweep in every mode.

Checks: connectivity checker 0 opens / 0 shorts on all 38 cells in all 6 modes; ASAN clean (A*, depth 1, interval).
Magic DRC (with cleanup): A* 5 -> 9 errors. The 3 old cells (gac1x0, ggc3n11x0, var__one__bit) are now clean; XNOR2X1 (5) and XOR2X1 (4) got worse:
  - a wire passes 2 from a foreign stub (poly bloat is deliberately 1 short, LEGACY_POLY_BLOAT_TRIM; trying 0 leaves 6 cells unrouted),
  - 1-unit staircase jogs where a wire joins a stub off-centre (poly width < 2).
Depth 3 5 errors, depth 1 13, interval 6.
Not done: fix for the two DRC classes above.
