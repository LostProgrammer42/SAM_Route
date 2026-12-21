xload _0_0cell_0_0ginvx2
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "in(0)" right polysilicon
box 13 6 15 16
paint ntransistor
box 15 6 20 16
paint ndiffusion
box 16 7 16 7
label "out" right ndiffusion
box 8 6 13 16
paint ndiffusion
box 9 7 9 7
label "GND" right ndiffusion
box 13 16 15 23
paint polysilicon
box 14 17 14 17
label "in(0)" right polysilicon
box 13 23 15 38
paint ptransistor
box 15 23 20 38
paint pdiffusion
box 16 24 16 24
label "out" right pdiffusion
box 8 23 13 38
paint pdiffusion
box 9 24 9 24
label "Vdd" right pdiffusion
box 13 38 15 40
paint polysilicon
box 14 39 14 39
label "in(0)" right polysilicon
box 16 7 19 37
paint m1
box 17 8 17 8
label "out" right m1
box 9 7 12 12
paint m1
box 10 8 10 8
label "GND" right m1
box 9 32 12 37
paint m1
box 10 33 10 33
label "Vdd" right m1
box 9 33 12 36
paint pdc
box 10 34 10 34
label "Vdd" right pdc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "GND" right ndc
box 16 8 19 11
paint ndc
box 17 9 17 9
label "out" right ndc
box 16 33 19 36
paint pdc
box 17 34 17 34
label "out" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
