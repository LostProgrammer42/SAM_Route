#!/bin/bash
# P&R acceptance check for routed cells: phyDB -> Dali -> PWRoute -> SPRoute (no TritonRoute).
# Same idea as the inverter check (handroute/check.sh), for any design and any folder of .rect files.
#
# usage: bash run_pnr_check.sh <rect_dir> <cells.act> <design.act> <proc> [-- run in place of chp2prs: give an sdt file]
#   rect_dir   folder with your routed .rect files (used as lefdef.rect_inpath)
#   cells.act  the cell library those rects belong to (merged, so cell names match the rect names)
#   design.act CHP source, synthesized with chp2prs -b -o abc   (or an existing sdt .act: set SDT=1)
#   proc       top process (non-template, e.g. arbiter_w8 from synth_tops.act)
# options (env): AREA=x     die area = x * cell area (default 1.8; one-cell designs need ~30, else Dali "non-positive column width")
#                FIXVIA=1   rename layer v1 -> mcon in copies of the rects (mag2rect quirk)
#                SDT=1      design.act is already chp2prs output; proc is then the sdt_ name
#                SKIPSP=1   stop after PWRoute
# Everything goes to out_pnr_check_<proc>/ ; your rect folder and $ACT_CELLS are not touched.
set -u
[ $# -ge 4 ] || { sed -n 2,14p "$0"; exit 1; }
RECT=$(cd "$1" && pwd); CELLS=$(readlink -f "$2"); DES=$(readlink -f "$3"); P=$4
SRC=$(dirname "$DES")
O=$PWD/out_pnr_check_$P; rm -rf $O; mkdir -p $O/rect_new $O/rects; cd $O
cp "$RECT"/*.rect rects/ 2>/dev/null; echo "rects given: $(ls rects | wc -l)  ($RECT)"
if [ "${FIXVIA:-0}" = 1 ]; then sed -i -E 's/^(rect [^ ]+) v1 /\1 mcon /' rects/*.rect; echo "FIXVIA: v1 -> mcon in the copies"; fi
cp "$CELLS" cells_in.act
for f in POWV9.dat POST9.dat; do [ -f $ACT_HOME/lib/$f ] && cp $ACT_HOME/lib/$f . || echo "NOTE: $f not found (SPRoute needs it here)"; done

# 1) synthesis
if [ "${SDT:-0}" = 1 ]; then cp "$SRC"/*.act .; IN=$(basename "$DES"); TOP=$P
else
  cp "$SRC"/*.act . 2>/dev/null; [ -f "$SRC/synth.conf" ] && cp "$SRC/synth.conf" .
  chp2prs -Tsky130l -b -o abc -e expr.act $(basename "$DES") $P sdt.act > log_chp2prs.txt 2>&1
  grep -q "ERROR\|FATAL" log_chp2prs.txt && { echo "chp2prs failed: see $O/log_chp2prs.txt"; exit 1; }
  IN=sdt.act; TOP=$(grep -o "defproc sdt_${P}[^ ]* <: ${P}(" sdt.act | tail -1 | awk '{print $2}')
fi
echo "top: $TOP"

# 2) interact
cat > pnr.scm <<EOT
conf:set_int "lefdef.rect_import" 1
conf:set_string "lefdef.rect_inpath" "$O/rects"
conf:set_string "lefdef.rect_outinitdir" "rect_new"
act:read "$IN"
act:merge "cells_in.act"
act:expand
act:top $TOP
ckt:cell-map
ckt:cell-save "cells_out.act"
ckt:map
load-scm "phydb.scm"
phydb:create ${AREA:-1.8} 1 "design.lef"
echo "=== Dali"
dali:init 1
dali:place-design 0.6
dali:place-io "met1"
dali:export-phydb
dali:close
phydb:write-aux-rect "design"
phydb:update-lef "design"
phydb:write-def "design_placed.def"
echo "=== PWRoute"
pwroute:init 1
pwroute:set_reinforcement 0
pwroute:run
pwroute:export-phydb
pwroute:close
phydb:write-def "design_power.def"
EOT
if [ "${SKIPSP:-0}" != 1 ]; then cat >> pnr.scm <<'EOT'
echo "=== SPRoute"
sproute:init 1
sproute:run
sproute:close
phydb:write-guide "design.guide"
phydb:write-def "design_groute.def"
EOT
fi
echo 'echo "=== done"' >> pnr.scm
s=$(date +%s); interact -ref=1 -Tsky130l pnr.scm > log_interact.txt 2>&1; echo "interact exit $? after $(( $(date +%s) - s )) s"

# 3) report
echo "--- errors / warnings (first 15)"
grep -i "error\|fatal\|abort\|assert\|unknown command\|inconsistent\|missing" log_interact.txt | grep -v "UNABLE TO PATTERN" | sort | uniq -c | sort -rn | head -15
echo "--- cells used vs routed rects"
MAC=$(grep "^MACRO" design.lef 2>/dev/null | awk '{print $2}' | sort -u)
nr=0; nu=0
for m in $MAC; do
  if [ -f rects/$m.rect ]; then st="routed"; nr=$((nr+1)); else st="NO ROUTED RECT"; nu=$((nu+1)); fi
  f=$(grep "$m" log_interact.txt | grep -c "POWER [0-9]")
  printf "  %-45s %-15s PWRoute fail lines: %s\n" $m "$st" $f
done
echo "  routed $nr / unrouted $nu macros;  new unrouted rects written: $(ls rect_new | wc -l) (names not in your cells.act -> rect_new/)"
echo "--- PWRoute"; grep -i "completes/fails" log_interact.txt || echo "  (no completes/fails line)"
[ -s design_power.def ] && echo "  $(grep -m1 '^SPECIALNETS' design_power.def)" || echo "  design_power.def missing"
if [ "${SKIPSP:-0}" != 1 ]; then
  echo "--- SPRoute"
  [ -s design.guide ] && echo "  guide: $(grep -c '^(' design.guide) net blocks" || echo "  design.guide missing"
  grep -i "overflow" log_interact.txt | tail -3
fi
for f in design.lef design_placed.def design_power.def design.guide design_groute.def; do
  [ -s $f ] && printf "  %-20s %8s bytes\n" $f $(wc -c < $f) || echo "  $f: missing"; done
echo "full log: $O/log_interact.txt"
