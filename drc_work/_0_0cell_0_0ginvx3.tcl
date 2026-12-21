xload _0_0cell_0_0ginvx3
box 13 2 15 4
paint polysilicon
box 14 3 14 3
label "in(0)" right polysilicon
box 13 4 15 24
paint ntransistor
box 15 4 20 24
paint ndiffusion
box 16 5 16 5
label "out" right ndiffusion
box 8 4 13 24
paint ndiffusion
box 9 5 9 5
label "GND" right ndiffusion
box 13 24 15 31
paint polysilicon
box 14 25 14 25
label "in(0)" right polysilicon
box 13 31 15 61
paint ptransistor
box 15 31 20 61
paint pdiffusion
box 16 32 16 32
label "out" right pdiffusion
box 8 31 13 61
paint pdiffusion
box 9 32 9 32
label "Vdd" right pdiffusion
box 13 61 15 63
paint polysilicon
box 14 62 14 62
label "in(0)" right polysilicon
box 16 5 19 60
paint m1
box 17 6 17 6
label "out" right m1
box 9 5 12 10
paint m1
box 10 6 10 6
label "GND" right m1
box 9 55 12 60
paint m1
box 10 56 10 56
label "Vdd" right m1
box 9 56 12 59
paint pdc
box 10 57 10 57
label "Vdd" right pdc
box 9 6 12 9
paint ndc
box 10 7 10 7
label "GND" right ndc
box 16 6 19 9
paint ndc
box 17 7 17 7
label "out" right ndc
box 16 56 19 59
paint pdc
box 17 57 17 57
label "out" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
