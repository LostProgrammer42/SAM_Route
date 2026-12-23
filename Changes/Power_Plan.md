# Power and pin plan

Goal: a routed cell must be usable by the outside tools. PWRoute needs every Vdd / GND to have an **mcon + a met1 pad of at least 8 x 8 lambda**, labelled with the net, clear of other met1 (KB `pdk/sky130l_layout_rules.md` section 8, verified on an inverter with 8 x 8; 6 x 6 failed). The signal router (TritonRoute) needs every pin to be a **metal shape of its net** (LEF pins = all li / met1 shapes of the net, so a net that is only poly has no pin).

## 1. Where we are (Tools/power_audit.py on the 38 routed cells, depth 3; also 76 with mirrored)

| check | result |
|---|---|
| supply nets (Vdd, GND) with mcon + met1 pad >= 8 x 8, clear | **0 of 76** |
| ... no met1 at all | 57 |
| ... mcon present but the met1 shape is smaller than 8 x 8 | 19 |
| signal nets with no li / met1 shape (no LEF pin), e.g. input gates `in[0]`, `A`, `B` | **79** |

Per cell lines: `/tmp/power_baseline.txt` (re-make it with `python3 Tools/power_audit.py <folder of routed .rect>`).
So both jobs are open: supply pads, and a metal pin for every poly-only net.

## 2. What the supply step has to do
1. For each supply net, find one li shape of the net (the li pad of a diffusion contact is the natural one; the net is already connected in li or in the hop that Batch 17 made).
2. Put an li-met1 via (mcon) on it and a met1 pad **8 x 8** around the mcon, labelled with the net.
3. The met1 pad must keep the met1 spacing (2) from every other met1 shape. With li first, met1 is almost empty (about 1400 units over 38 cells), so room is normally there; where it is not, try another li shape of the net or another position, or move the other net's met1 (rip-up).
4. Re-use what exists: `placeViaStack` / `viaRule(VIA_LI_M1)` already place a li-met1 via; the only new thing is the **larger met1 pad (8 x 8 instead of the rule's pad)** for supplies. Do it after routing (met1 is then known) or before (reserve the space so routing keeps clear). First choice: after, with a rip-up fallback.
5. Cell outline: the pad may stick out of the `bbox`; the outline is recomputed from the shapes and snapped to 8 x 4 lambda (KB), so check the outline change with `rect_import 4`.

## 3. What the poly / pin step has to do
- Every net that is a cell port (inputs and outputs) needs a metal shape. Inputs are usually poly only: they need a poly contact (pc) with an li pad on it, placed on a free spot of the net's poly. The machinery exists (`placeInterlayerVias`, VIA_POLY_LI); today it only runs for nets that already have li.
- li pin rules: width >= 3, area >= 10 (a 3 x 4 passes, 3 x 3 does not); the generator uses 4 x 4. TritonRoute reaches pins on li tracks (vertical, 8 lambda pitch), so prefer a pad that touches a track x; several pins may share a track at different heights. A met1 pin (via mcon) is also allowed.
- ACT-generated cells carry dummy pin boxes, e.g. `inrect in[0] m1 8 28 12 32`, `inrect Vdd m1 16 28 20 32`, `outrect out m1 8 4 12 8` (4 x 4 li squares on the 8-lambda tracks, near the top and bottom edge). The router drops them: the routed outputs have no `inrect` / `outrect` lines, so these nets end up with no metal. Using the dummy boxes as the starting point for the pins (same place, same size, connected to the net) is the cheapest fix and keeps the pins on tracks.
- Decision needed (see section 5): which nets are ports? Cells made by ACT have `inrect` / `outrect` hints; the router currently ignores them (`ioMap` only gets "rect"), so it cannot tell a port from an internal net.

## 4. Substrate / well taps
You said the non-supply substrate contacts are fine because they sit where they are. To verify (not done yet): list ndc/pdc and well-tap contacts of every cell and check, against `layout.conf`, the tap-to-diffusion spacing (2) and the maximum distance to a tap (`plug_dist`, marked unknown in the KB). A small audit script can do it the same way as power_audit.py.

## 5. Open decisions for you
1. Supply pad: after routing with rip-up fallback (my suggestion), or reserve first?
2. Pad position: on the diffusion contact's li pad nearest the cell edge (so the supply can drop in from the top / bottom), or anywhere free?
3. Ports: use `inrect` / `outrect` to know the ports, or give every named net a pin? (Giving every net a pin costs li area and routing room.)
4. Pin layer for signals: li only, or li + a met1 stub?
5. Output labels: write the pins as plain `rect` lines (as the shipped cells do) or also as `inrect` / `outrect`?

## 6. Test plan
- `power_audit.py` must report 0 problems on the 38 cells and the 76 variants (the audit is the acceptance test).
- Sweep (`--check --drc`): connectivity clean, 0 magic errors, with the pads added; compare length / bends / vias before and after.
- One cell goes through the real PWRoute flow (KB `handroute/check.sh`) to confirm that the supply connects.
- Switch to turn it off (`SAM_NO_POWER=1`), like the other options, so a regression is easy to find.

## 7. Status (Batch 29)
- **Supply pads: done** (`Header_Files/Power.hpp`, `Changes/Batch_29.md`). After routing, every Vdd / GND gets an mcon and an 8 x 8 met1 pad, labelled, clear of other met1.
  Audit: 84 of 86 supply nets on the 43 curated cells (was 0), 74 of 76 on the 38 old cells, DRC clean everywhere.
  Decisions taken: pad **after** routing (no reservation); position nearest the cell top / bottom edge, on the 8-grid if possible; pad may stick out of the cell.
  Open: 4 supply nets in the whole test material have no free spot (li too crowded): needs a li rip-up or a reserved pad.
- **First quadrant: done**: the finished cell is moved by a multiple of 8 when something is below 0 or left of 0; bbox moves with it.
- **Signal pins: not done** (decisions 3-5 above still open).
- **PWRoute check: not done.**

## 8. Status after Batch 30
- Ports: `inrect`/`outrect` nets are remembered (`portHints`). Supply ports get an 8 x 8 met1 pad + mcon (Batch 29). Other ports stay on li: gate-only ports get a poly contact and li pin (Batch 30), kept only if the poly still passes the poly rules (checked in the router, undone otherwise).
- ACT reads plain `rect` lines of a net as pins (by net name), so the output does not need `inrect`/`outrect` lines. Open choice: write them anyway?
- Numbers: 97 of 102 gate-only ports on the 43 curated cells have a pin (5 no room), supplies 84 of 86, DRC 43/43.
- Not yet run: Dali / PWRoute / SPRoute (not available in the sandbox). `Tools/run_pnr_check.sh` + `Tools/pnr_mini/` are ready for a machine with the full flow.

