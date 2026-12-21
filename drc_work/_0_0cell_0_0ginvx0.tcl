xload _0_0cell_0_0ginvx0
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "in(0)" right polysilicon
box 13 6 15 12
paint ntransistor
box 15 6 20 12
paint ndiffusion
box 16 7 16 7
label "out" right ndiffusion
box 8 6 13 12
paint ndiffusion
box 9 7 9 7
label "GND" right ndiffusion
box 13 12 15 19
paint polysilicon
box 14 13 14 13
label "in(0)" right polysilicon
box 13 19 15 25
paint ptransistor
box 15 19 20 25
paint pdiffusion
box 16 20 16 20
label "out" right pdiffusion
box 8 19 13 25
paint pdiffusion
box 9 20 9 20
label "Vdd" right pdiffusion
box 13 25 15 27
paint polysilicon
box 14 26 14 26
label "in(0)" right polysilicon
box 16 7 19 24
paint m1
box 17 8 17 8
label "out" right m1
box 9 7 12 12
paint m1
box 10 8 10 8
label "GND" right m1
box 9 19 12 24
paint m1
box 10 20 10 20
label "Vdd" right m1
box 9 20 12 23
paint pdc
box 10 21 10 21
label "Vdd" right pdc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "GND" right ndc
box 16 8 19 11
paint ndc
box 17 9 17 9
label "out" right ndc
box 16 20 19 23
paint pdc
box 17 21 17 21
label "out" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
