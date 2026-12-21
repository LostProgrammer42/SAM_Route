source var__one__bit_3f_4.tcl
select top cell
drc on
drc check
drc catchup
set w [drc listall why]
foreach {why boxes} $w { puts "WHY $why  x[llength $boxes] AT $boxes" }
quit -noprompt
