# pnr_check: does a routed cell survive the ACT P&R flow?

Location: `SAM_Route/Tools/pnr_check/`. Everything it writes goes to `out/` here.
Flow tested: phyDB -> Dali (placement) -> PWRoute (power) -> SPRoute (global route). No TritonRoute.

| File | What |
|---|---|
| `all_cells.sh` | **start here**: every cell alone, one line PASS/FAIL each + total (`out/summary_<set>.txt`) |
| `test_cells.sh` | one design with all cells, or `ONLY=<cell>` |
| `gen_design.py` | writes the test design: one instance per rect, every pin on its own top-level port |
| `run_pnr_check.sh` | the P&R run + report for any design (also usable on a real design: see its header) |
| `cells.act` | cell:: library of these cells (its unrouted rects = `Test_Cells/`, so names match) |

    bash all_cells.sh                      # base cells in ../../Out_Rects
    bash all_cells.sh ../../Out_Rects mx   # __mx variants
    bash all_cells.sh ../../Out_Rects sh   # __sh variants
    AREA=5 bash test_cells.sh              # all base cells in one design
    rm -rf out                             # clean up

PASS = interact runs to the end, the cell is taken from its rect (no new unrouted rect),
PWRoute fails only on `welltap_svt`, SPRoute writes the guide with final overflow 0.

Notes
- `AREA` = die area / cell area. Default 1.8 is fine for real designs; one-cell designs need
  about 30 (all_cells.sh uses 30), else Dali stops with "non-positive column width".
- `welltap_svt` is ACT's own well-tap cell; it always fails PWRoute until it is routed too.
- `circuitppnp` / `circuitwell` in the report are Dali's well placeholders, not cells.
- `syn::var_one_bit` is not exported by ACT: the test design wraps it in an exported proc.
- Needs `POWV9.dat` / `POST9.dat` in `$ACT_HOME/lib` (copied into each run for SPRoute).

Replaces: `Tools/run_pnr_check.sh`, `Scripts/PNR_check.sh`, `Tools/pnr_cells/`, `Tools/pnr_mini/`
(older copies of the same scripts) - safe to delete once this works for you.
