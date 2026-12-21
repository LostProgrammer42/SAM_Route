#!/bin/bash
# drc_magic.sh: run magic's own DRC (with the ACT techgen tech, lambda units) on .rect files.
#   usage: Tools/drc_magic.sh [-T tech] file.rect [more.rect ...]      (default tech: sky130l)
# Needs $ACT_HOME/bin (techgen, mag.pl) on PATH and magic installed. Prints one block per cell:
#   "<cell>: Total DRC errors found: N" and, per violated rule, "WHY <rule text>  x<count> AT {llx lly urx ury} ..."
# Work files go to ./drc_work/ (the techgen tech is made once there).
tech=sky130l; if [ "$1" = "-T" ]; then tech=$2; shift 2; fi
mkdir -p drc_work; t=drc_work/$tech.tech
if [ ! -f $t ]; then
  techgen -T$tech > $t 2> drc_work/techgen.log
  # magic 8.3 refuses a tech without cifoutput/cifinput; techgen leaves them out (no GDS layer map)
  python3 - $t <<'PY'
import sys
p=sys.argv[1]; s=open(p).read()
if '\ncifoutput' not in s:
    add="cifoutput\nstyle lambda\n scalefactor 75 nanometers\nend\n\ncifinput\nstyle lambda\n scalefactor 75 nanometers\nend\n\n"
    i=s.index('\ndrc\n'); open(p,'w').write(s[:i+1]+add+s[i+1:])
PY
fi
for f in "$@"; do
  n=$(basename $f .rect); cp $f drc_work/$n.rect
  (cd drc_work && mag.pl $n.rect > $n.tcl && cat > $n.run.tcl <<EOT
source $n.tcl
select top cell
drc on
drc check
drc catchup
set w [drc listall why]
foreach {why boxes} \$w { puts "WHY \$why  x[llength \$boxes] AT \$boxes" }
quit -noprompt
EOT
  magic -dnull -noconsole -T ./$tech.tech $n.run.tcl 2>&1 | grep -E "Total DRC|WHY|rror" | sed "s/^/$n: /")
done
