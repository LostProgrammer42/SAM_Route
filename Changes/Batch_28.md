# Batch 28: rip-up no longer eats input pins; last-resort via rip-up

## What was wrong (found on XOR2X1__mx)
1. **Rip-up removed too much** (`RipUp.hpp`, `removeWire`). A wire is drawn a little way into the pin at each end. Taking a net's
   wires out deleted every tile of that net inside the wire's box, so the part of the original pin under the wire went too.
   Net C's two gate lead-ins were trimmed (16-18 became 16-17, 21-23 became 22-23), the gap got longer, the router could no longer
   find a port with room for it, and every rip-up that touched C ended "stuck 1 -> 2 (taken back)".
   Fix: every wire now remembers the parts of its box that were empty before it was drawn (`WireRec::parts`, filled in `Router.hpp`
   with `emptyPartsAsBoxes`), and removal takes out only those. `SAM_OLD_WIRE_REMOVAL=1` gives the old behaviour.
2. **Poly vias could never be moved** (new `ripUpViasAndReroute`, `Router.hpp`). It is the third level, after "find a route" and the
   standard rip-up: take a neighbour's planned poly via and its poly wires out, route the stuck net first, put the via back.
   Two attempts per neighbour: (0) via back after the stuck net is through; (1) via back first, but keeping clear of the room in
   front of the stuck net's gate stubs (`roomInFrontOfStubs`, `viaKeepOut`). Kept only if fewer nets are stuck and the via got back;
   otherwise the snapshot is restored. `SAM_VIA_RIPUP=n` (default 6 attempts per run, 0 = off).
   Needed pieces: `ViaRecord` now remembers the pads it added (`added`) and whether it was `planned` up front; the per-net placement
   is its own function (`placePolyViaForNet`).

## How you'd explain it
- "A wire only owns the metal it added. Taking it out must leave the pin it was joined to."
- "If a neighbour's via is what walls a net in, the via may move: out of the way first, back as close as it now fits."

## Results (all `--check`, DRC with magic)
| set | mode | before | after |
|---|---|---|---|
| 38 old cells | depth 3 / A* / interval | 6261/254/106, 6244/249/107, 6262/241/116 | identical |
| 76 mirrored old | depth 3 / A* | 12554/508/217, 12530/496 | 12554/508/217, 12530/496 (identical) |
| 74 mirrored snn_v2 | depth 3 / A* | 11477/506/207 (1 unrouted), 11432/487 | 11513/506/209, 11432/484 (all routed) |
All routed, connectivity clean, magic DRC clean on the 76 and 74 variants, ASAN clean (also with the via rip-up forced on).

## Notes
- `_0_0syn_0_0XOR2X1__mx` (net A) is now routed by the standard rip-up (B out of the way, A through an li hop) once the pins stay intact.
  The via rip-up did not fire on any test cell after fix 1. Forced on (SAM_OLD_WIRE_REMOVAL=1) it runs and restores cleanly,
  but it has not solved anything yet, so treat it as a safety net.
- Earlier in this batch group (Batch 27) the hop gaps were fixed: poly hop tried when poly has no route at all, and gate stubs
  named for the net count as via anchors.
