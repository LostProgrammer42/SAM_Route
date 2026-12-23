#!/bin/bash
# Route every cell in Test_Cells with the given options and print ONE summary line.
#   ./Scripts/Sweep.sh [--drc] [--check] [OPTION=value ...]
#   --drc    also run magic's DRC on every routed cell (needs ACT_HOME set and magic installed, see Tools/drc_magic.sh)
#   --pdf DIR  keep every routed cell in DIR and draw a PDF of each one there (adds -p to ./Route)
#   --check  also run Tools/check_connectivity.py (open gate nets, shorts) on every routed cell
# Options are the SAM_* environment variables, for example:
#   ./Scripts/Sweep.sh                              default (look-ahead search, 3 moves ahead)
#   ./Scripts/Sweep.sh SAM_DEPTH=5                  look-ahead, 5 moves ahead (we recommend 3 or more)
#   ./Scripts/Sweep.sh SAM_DEPTH=0                  plain A*
#   ./Scripts/Sweep.sh SAM_RIPUP=0                  rip-up off (default 12 attempts)
#   ./Scripts/Sweep.sh SAM_NO_CLEANUP=1             skip the cleanup pass
#   ./Scripts/Sweep.sh SAM_NO_GATE_STUBS=1          do not use gate stubs as ports
#   ./Scripts/Sweep.sh --drc --check SAM_DEPTH=5    everything, one mode
# Run from the folder containing SAM_Route.cpp.
drc=0; check=0; pdf=""; opts=()
while [ $# -gt 0 ]; do
  a="$1"; shift
  case "$a" in --drc) drc=1;; --check) check=1;; --pdf) pdf="$1"; shift;; *=*) opts+=("$a");; *) echo "unknown argument $a"; exit 1;; esac
done
g++ -std=c++17 -O2 SAM_Route.cpp -o Route || exit 1
work=$(mktemp -d); start=$(date +%s); : > $work/stats
# one run over the whole folder; every routed cell lands in $work/out
env "${opts[@]}" SAM_DEBUG=summary ./Route -i Test_Cells -o ${pdf:-$work/out} ${pdf:+-p} -l polysilicon,m2 2>&1 | grep -E "^STATS" | sed "s/^STATS cell=//" >> $work/stats
for f in Test_Cells/*.rect; do
  n=$(basename $f .rect); out_rect=${pdf:-$work/out}/$n.rect
  if [ $check = 1 ]; then
    r=$(python3 Tools/check_connectivity.py $out_rect $f); case "$r" in "opens=0 shorts=0 missingNets=0 netOpens=0"*) ;; *) echo "$n $r" >> $work/conn;; esac
  fi
  if [ $drc = 1 ]; then
    out=$(Tools/drc_magic.sh $out_rect 2>&1)
    if echo "$out" | grep -qiE "not found|rror:"; then echo "magic did not run (is ACT_HOME set and magic installed?)"; exit 1; fi
    e=$(echo "$out" | grep -o "WHY .*  x[0-9]* AT" | grep -o "x[0-9]* AT" | grep -o "[0-9]*" | paste -sd+ | bc)   # one error per box listed
    [ "${e:-0}" != 0 ] && echo "$n:$e" >> $work/drc; echo "${e:-0}" >> $work/drctotal
  fi
done
secs=$(( $(date +%s) - start ))
python3 - "$secs" "${opts[*]}" $work <<'PY'
import re, sys, os
secs, opts, work = sys.argv[1], sys.argv[2], sys.argv[3]
L = b = v = d = r = u = n = 0; bad = []; lp = ll = lm = cm = 0
for l in open(work + '/stats'):
    m = re.match(r'(\S+) len\(poly/li/m1\)=(-?\d+)/(-?\d+)/(-?\d+) bends=(\d+) vias\(poly-li/li-m1/stack\)=(\d+)/(\d+)/(\d+) deadFronts=(\d+) ripups=(\d+) unrouted=(\d+)', l)
    if not m: continue
    g = m.groups(); n += 1; L += sum(map(int, g[1:4])); lp += int(g[1]); ll += int(g[2]); lm += int(g[3]); cm += int(g[3]) > 0; b += int(g[4]); v += sum(map(int, g[5:8])); d += int(g[8]); r += int(g[9]); u += int(g[10])
    if int(g[10]): bad.append('%s(%s)' % (g[0], g[10]))
line = '[%s] %ss  cells=%d  length=%d (poly %d, li %d, met1 %d; %d cells use met1)  bends=%d  vias=%d  ripups=%d  unrouted_nets=%d' % (opts or 'default', secs, n, L, lp, ll, lm, cm, b, v, r, u)
if bad: line += '  UNROUTED: ' + ' '.join(bad)
def lines(name):
    p = work + '/' + name
    return open(p).read().split('\n')[:-1] if os.path.exists(p) else []
if os.path.exists(work + '/drctotal'):
    tot = sum(int(x) for x in lines('drctotal')); line += '  magic_errors=%d' % tot
    if lines('drc'): line += ' (' + ', '.join(lines('drc')) + ')'
if lines('conn'): line += '  CONNECTIVITY PROBLEMS: ' + '; '.join(lines('conn'))
print(line)
PY
rm -rf $work
