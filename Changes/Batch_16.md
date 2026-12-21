# Batch 16 - Scripts/Sweep.sh (one command to try any option over all cells)

New: `Scripts/Sweep.sh [--drc] [--check] [SAM_OPTION=value ...]` - compiles, routes all 38 cells, prints one line
(time, total length, bends, vias, rip-ups, unrouted nets), plus magic errors (`--drc`) and open/short check (`--check`).
Magic errors are counted per marked box, so a cell can count slightly higher than magic's own "Total" line (A* without cleanup: 10 boxes, 7 by magic's total).
Router code unchanged from v15.
