#!/bin/bash
# test_cells.sh: P&R check (phyDB -> Dali -> PWRoute -> SPRoute) of routed cells.
# Builds a design with one instance of each cell (gen_design.py) and runs run_pnr_check.sh on it.
#
# usage: bash test_cells.sh [rect_dir] [variant]
#   rect_dir  default: ../../Out_Rects (when this folder is SAM_Route/Tools/pnr_check)
#   variant   optional: mx or sh -> test the <name>__<variant>.rect files (copied as <name>.rect)
#   ONLY=name1,name2   test only these cells (rect name without .rect, or ACT name like cell::gac1x0)
#   AREA=30            die size factor; needed for small designs (see run_pnr_check.sh)
#   OUT=dir            output root (default: out/ next to this script)
# Every cell one at a time with a pass/fail summary: all_cells.sh
# cells.act here belongs to these cells: the unrouted rects it produces are identical to
# Test_Cells/ (checked 2026-12-22), so the cell:: names match. syn:: and std:: cells are ACT's.
# Output: out/cells_<base|variant>[_<cell>]/  (design in src/, P&R run in out_pnr_check_cell_test/)
set -u
H=$(cd "$(dirname "$0")" && pwd)
RD=$(cd "${1:-$H/../../Out_Rects}" && pwd); V=${2:-}
T=${OUT:-$H/out}/cells_${V:-base}${ONLY:+_$(echo "$ONLY" | tr ",:<>" "____" | cut -c1-60)}; rm -rf $T; mkdir -p $T/rects $T/src; cd $T
if [ -n "$V" ]; then
  for f in "$RD"/*__$V.rect; do cp "$f" rects/$(basename "$f" | sed "s/__$V\.rect$/.rect/"); done
else
  for f in "$RD"/*.rect; do [[ $(basename "$f") =~ __[a-z]{2}\.rect$ ]] || cp "$f" rects/; done
fi
python3 $H/gen_design.py rects $H/cells.act src/design.act ${ONLY:+--only $ONLY} || exit 1
cp $H/cells.act src/; echo 'namespace nothing { export defproc nothing () { } }' > empty.act
SDT=1 bash $H/run_pnr_check.sh rects empty.act src/design.act cell_test
