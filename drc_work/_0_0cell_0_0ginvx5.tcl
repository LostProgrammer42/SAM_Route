xload _0_0cell_0_0ginvx5
box 13 3 15 5
paint polysilicon
box 14 4 14 4
label "in(0)" right polysilicon
box 13 5 15 20
paint ntransistor
box 15 5 20 20
paint ndiffusion
box 16 6 16 6
label "out" right ndiffusion
box 8 5 13 20
paint ndiffusion
box 9 6 9 6
label "GND" right ndiffusion
box 13 20 15 27
paint polysilicon
box 14 21 14 21
label "in(0)" right polysilicon
box 13 27 15 50
paint ptransistor
box 15 27 20 50
paint pdiffusion
box 16 28 16 28
label "out" right pdiffusion
box 8 27 13 50
paint pdiffusion
box 9 28 9 28
label "Vdd" right pdiffusion
box 13 50 15 52
paint polysilicon
box 14 51 14 51
label "in(0)" right polysilicon
box 16 6 19 49
paint m1
box 17 7 17 7
label "out" right m1
box 9 6 12 11
paint m1
box 10 7 10 7
label "GND" right m1
box 9 44 12 49
paint m1
box 10 45 10 45
label "Vdd" right m1
box 9 45 12 48
paint pdc
box 10 46 10 46
label "Vdd" right pdc
box 9 7 12 10
paint ndc
box 10 8 10 8
label "GND" right ndc
box 16 7 19 10
paint ndc
box 17 8 17 8
label "out" right ndc
box 16 45 19 48
paint pdc
box 17 46 17 46
label "out" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
