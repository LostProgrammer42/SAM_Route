#!/bin/bash
# all_cells.sh: run test_cells.sh on every cell, one at a time, and print a pass/fail summary.
# usage: bash all_cells.sh [rect_dir] [variant]      (AREA defaults to 30 here)
# A cell PASSES when: interact exits 0, the cell is used as "routed", no new unrouted rect is
# written, PWRoute fails only on welltap_svt (ACT's well tap, not one of yours), SPRoute writes
# the guide and the final overflow is 0. Summary: out/summary_<base|variant>.txt
set -u
H=$(cd "$(dirname "$0")" && pwd)
RD=$(cd "${1:-$H/../../Out_Rects}" && pwd); V=${2:-}
export AREA=${AREA:-30}
OUTD=${OUT:-$H/out}; mkdir -p $OUTD; S=$OUTD/summary_${V:-base}.txt; : > $S
if [ -n "$V" ]; then L=$(ls "$RD" | grep "__$V\.rect$" | sed "s/__$V\.rect$//" | grep "_0_0")
else L=$(ls "$RD" | grep "\.rect$" | grep -Ev "__[a-z]{2}\.rect$" | sed 's/\.rect$//' | grep "_0_0"); fi
np=0; nf=0
for n in $L; do
  ONLY=$n bash $H/test_cells.sh "$RD" $V > /dev/null 2>&1
  D=$OUTD/cells_${V:-base}_$n/out_pnr_check_cell_test; G=$D/log_interact.txt; why=""
  [ -f $G ] || why="no log"
  if [ -z "$why" ]; then
    grep -q "^=== done" $G || why="interact stopped early ($(grep -m1 -i 'fatal\|error\|unknown\|abort' $G | head -c 80))"
    [ -f $D/rects/$n.rect ] && grep -q "^MACRO $n\$" $D/design.lef 2>/dev/null || why="${why:+$why; }cell not used from its rect"
    [ "$(ls $D/rect_new 2>/dev/null | wc -l)" = 0 ] || why="${why:+$why; }new unrouted rects written"
    bad=$(sed -n '/Cells with failed power/,/Please review/p' $G | grep "POWER\|GROUND" | awk '{print $1 $2 $3 $4 $5}')
    [ -z "$bad" ] || why="${why:+$why; }PWRoute fails: $bad"
    [ -s $D/design.guide ] || why="${why:+$why; }no SPRoute guide"
    ov=$(grep "Final Overflow" $G | tail -1 | awk '{print $NF}'); [ "${ov:-x}" = 0 ] || why="${why:+$why; }overflow ${ov:-?}"
  fi
  if [ -z "$why" ]; then r="PASS"; np=$((np+1)); else r="FAIL  $why"; nf=$((nf+1)); fi
  printf "%-45s %s\n" "$n" "$r" | tee -a $S
done
echo "=== ${V:-base}: $np passed, $nf failed (of $((np+nf))), AREA=$AREA  -> $S" | tee -a $S
