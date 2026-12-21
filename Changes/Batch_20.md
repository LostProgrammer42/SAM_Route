# Batch 20 - command line, output outline, legacy pad removed

## 1. Command-line options (`Header_Files/Options.hpp`, new)
`./Route -i <cell> [-o <folder|file.rect>] [-c <confdir>] [-T <tech>] [-l <layers>] [-h]`
The old form `./Route cell.rect polysilicon,m2` still works.

How you'd explain it: "parseOptions turns argv into one plain struct (`Options`); main reads only that."

- `-i`: a file, or a bare cell name. A name that is not a file is looked up in
  `rect_outinitdir` of prs2net.conf (where ACT writes unrouted cells), `.rect` added if missing.
- `-i folder`: routes every `.rect` in it, sorted, one run of the program per cell (cells never share state), prints "N of M cells routed" and fails if any cell failed. `-o` must then be a folder.
- `-p`: also draws `<cell>.pdf` next to the routed `.rect` (runs `Visualize_Tiles.py out.pdf`; it now accepts a `.pdf` path). Works in folder mode, so `Scripts/Test_All.sh` is now a 2-line wrapper around `./Route -i Test_Cells -p`.
- `-o`: a folder (file = `<cell>.rect`) or a name ending in `.rect`. Default folder `Output_Rects/`.
  Created if missing. We never write to ACT's `rect_inpath` unless the user passes it.
- `-c`: folder with layout.conf / prs2net.conf. Order: `-c`, current folder, `$ACT_HOME/conf/<tech>/`.
  A `-c` folder without layout.conf is an error (no silent fallback).
- `-T`: tech name for the `$ACT_HOME` lookup (default sky130l).
- `-l`: layers to route (names from layout.conf).
- `SAM_Files/` is created when missing; a failed output write now prints an error.
- `Sweep.sh` now makes ONE call, `./Route -i Test_Cells -o <tmp>`, instead of a loop (same numbers).
- Scripts (`Sweep.sh`, `Test_All.sh`, `Run_Flow.sh`) and README use the new form; README has an options table.
Tested: help, old form, -o folder/file, missing value, unknown option, no input, -c without ACT_HOME,
no conf anywhere, cell name lookup, bad -c.

## 2. Output outline (bug for the ACT flow)
The routed file always started with `bbox 0 0 60 60`, even for an 88 x 48 cell. Now it repeats the input's
`bbox` line; if the input has none it writes the box around all shapes. Infinite-bound clamp widened to +-100.

## 3. `LEGACY_POLY_PAD_EXTRA_H` removed
Poly stacks used a pad 2 taller than layout.conf gives. Not used with gate stubs (0 poly contacts).
Removed so every size comes from layout.conf. Default results unchanged. Only the debug mode
`SAM_NO_GATE_STUBS=1` is slightly worse (magic 7 -> 11, length 7083 -> 7151); accepted, that mode is not used.

## Results (38 cells, --check --drc, ASAN clean on all 38)
A* 4902/223/30 magic 0; depth 3 4925/218/38 magic 0; interval 5033/212/32 magic 0. Same as v18.
