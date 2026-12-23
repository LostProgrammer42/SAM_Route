# Batch 31 - two small fixes (ear at a stub, long pin bridges)

## 1. Wire stops at the stub's edge (`trimOverhangAtEnd`, Search.hpp)
- Problem (INVX8 net 3): a wire joining the gap between two gate stubs started 1 unit left of them, leaving a 1-unit ear.
- Cause: the wire is drawn centred on the path, and its end point sat on the stub's left corner, so half the wire hung out.
- Fix: after the landing steps, if same-net metal lies on both sides of the last run and the wire's end pokes past it, pull the end back to the metal's edge. Shortening never needs a space check. About 25 lines, no extra pass.
- `SAM_NO_TRIM_END=1` turns it off.

## 2. Pins with a long bridge are retried (Power.hpp, `addSignalPins`)
- Problem (gcelem2x0, gcelem3x0): in[0] took the room next to in[1]'s gate stub, so in[1]'s pin was bridged ~120 units around the cell (poly 169 vs 46 without pins).
- Fix: each pin now records how much poly it added (`PinResult::cost`). If a port got no pin, or its bridge is longer than 30, the pin step is run again with those ports first (failed ones, then long ones). The better run is kept: fewer ports without pin first, then less poly added. It only repeats the pin step, not the routing, so run time does not change.

## Results (depth 3)
- Your 43 cells: all routed, DRC 43/43, connectivity clean, supplies 85/86, ports without pin 2 (same as before).
- gcelem2x0 poly 169 -> 58, detour 102 -> 27. gcelem3x0 poly 189 -> 69, detour 97 -> 24. ggc3n11x0__mx poly 71 -> 49.
- Total length 11245 -> 10990. Mirrored 76 and snn 74: DRC clean, same missing pads/pins as before, total detour 2205 -> 2130 and 2364 -> 2215.
- Not fixed: buf_arbiter__mx pin `a` (poly 273). Its li wires already wander round the top of the cell, so there is no li room for a pad near the gate.
