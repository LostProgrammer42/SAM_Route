# Batch 30: ports get a metal pin (the pin step)

## What it does
1. **Ports are remembered.** `inrect` / `outrect` lines of the input are no longer thrown away: the net name and the marker box go into `portHints` (`Layers.hpp`, filled in `Layout_Files.hpp`). The marker box itself is still not routed or copied (ACT only uses it as a placeholder; the output stays plain `rect` lines, which ACT's rect import reads as pins by net name).
2. **Pins after routing** (`addSignalPins`, `Power.hpp`). Runs after the supply pads. For every port net that is not Vdd / GND (those get met1 pads) and has no li / met1 shape yet (a gate input that is poly only): a poly contact with an li pad is built next to a gate stub by the same code that places the other poly vias (`placePolyViaForNet`, now with a `wideSearch` option = look 30 units out, 40 spots, last resort).
3. **Poly check before keeping a pin** (`polyOfNetIsClean`). The new via and its bridge are only kept if the net's poly still obeys: width (every cell in a 2 x 2 block), no side touching diffusion that is not the net's own gate, spacing 3 to other nets' poly / gates and to its own other pieces, no narrow notch or corner notch inside its own poly (the cleanup would fill it with a sliver). If a rule breaks, the pin is taken back with a snapshot, the pad's place is put on a keep-out list and the next spot is tried (16 tries).
4. Switch: `SAM_NO_POWER=1` skips supply pads and pins. STATS line ends `pins=added/asked`; `pin:` lines in the summary.
5. `Tools/power_audit.py --orig <unrouted folder>` now counts only the input's `inrect`/`outrect` nets as "ports without a pin".

## How you'd explain it
- "A port that is only poly gets a small contact and an li pad beside the gate. If the little bit of poly that makes it breaks a poly rule, we undo it and try the next spot."

## Results (depth 3, magic DRC)
| set | ports that had no metal | pins added | no room | magic DRC | supply nets ready |
|---|---|---|---|---|---|
| 43 curated | 102 | 97 | 5 (ggc3n12x0__mx in[2], buf_arbiter b and its __mx, XNOR2X1__mx B, var__one__bit_3f_4__mx wt) | 43 of 43 clean | 84 of 86 |
| 38 old cells | | all but 1 | 1 | 38 of 38 clean | 74 of 76 |
| 76 mirrored old | | 114 | 2 | clean | |
| 74 mirrored snn_v2 | | 132 | 7 | clean | |
A* and interval on the curated set: DRC clean apart from the known interval-mode `XOR2X1__mx` poly-to-active error. ASAN clean (UBSan only shows the known sentinel overflow in Corner_Stitch.hpp).
Order matters: supply pads first, then pins (the other way round a pin took the room of one supply pad).
Pin wires add some poly / li length (a pin can sit a few units away from the gate); the routes made before the pin step are untouched.

## Not done / limits
- The ports still without a pin (about 5 of 102) have no free spot near their gate even with the wide search.
- ACT's own `phydb`, `dali`, `pwroute`, `sproute` commands are not in this sandbox's `interact`: `Tools/run_pnr_check.sh` (from the user's other Claude) and `Tools/pnr_mini/` are ready but untested beyond `ckt:cell-map`.
- The dummy marker box is not reused as the pin position.

## Follow-up (v42)
A rejected pin spot now keeps out only the pad itself (not pad + poly spacing), so the next try is the neighbouring spot (gnor3x0 in[1]: pad a little to the right instead of 15 units up). Curated set unchanged otherwise: 97 pins, DRC 43/43, supplies 84/86.

## Follow-up (v43): PWRoute and the met2 track
First real PWRoute run (27 base cells): 20 passed. Of the 7 failures, 2 were cells with no pad (AND2X2 GND, var__one__bit_3f_4 Vdd), and the other 5 pads all had their left edge at 3 mod 4 (x = 11, 15, 27, 3, 27); every passing pad had 0, 1 or 2. PWRoute puts its own 6 x 6 v1 landing in the pad on a met2 track, so a pad is now only used when such a landing fits (`v1CanLand`, track centre 1 mod 4 in cell coordinates; the tracks are an inference from the pass/fail pattern, not read from PWRoute). Curated set: supplies ready 85 of 86, DRC 43/43. `power_audit.py` flags the same case. buf_arbiter: FATAL in interact, log needed.

## Follow-up (v44): buf_arbiter FATAL
Dali stops with `No physical pins, Macro buf_arbiter, pin b` when a port has no metal. Cause here: the ports are done in alphabetical order and `a` took the room `b` needed. `addSignalPins` now runs again with the failed ports first (everything taken back with a snapshot) and keeps the run with fewer ports without a pin. 43 curated cells: ports without a pin 5 -> 2 (both `__mx` variants), DRC 43/43, ASAN clean.

## Follow-up (v45): second PWRoute round (v44 on the real flow)
Result of the user's v44 run: base 25 of 27 pass, `sh` all pass, `mx` 3 fail. Remaining: (1) `gcelem3x0` GND (Vdd had been fixed by the 3-mod-4 rule); (2) `var__one__bit_3f_4` Vdd (no pad, li too crowded); (3) `XNOR2X1__mx` B and `var__one__bit_3f_4__mx` wt (Dali: "No physical pins", the two ports without a pin).
- gcelem3x0: Vdd pad sat below the GND pad with the two met2 landing columns only 4 apart. Every other base cell with Vdd below GND kept them 8 or more apart. Fits Vdd rail on top / GND rail bottom: the Vdd wire runs up past the GND pad. Rule (`crossClash`, Power.hpp): when Vdd is below GND, the landing columns must be 8 apart; if no pad fits with the rule, the rule is dropped (a pad beats none). The landing column is an inference from pass / fail data, not read from PWRoute.
- A pad may now have the cut nearer one edge of the 8 x 8 (met1 surround 1) when nothing fits with the cut in the middle.
- Results: curated 85 of 86 supplies, DRC 43/43 (A* 43/43; interval 42/43 = the known XOR2X1__mx), 38 old 75 of 76, 76 mirrored 151 of 152 and 74 snn 147 of 148, DRC clean on all; ASAN clean.
