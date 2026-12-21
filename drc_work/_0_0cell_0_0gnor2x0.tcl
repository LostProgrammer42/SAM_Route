xload _0_0cell_0_0gnor2x0
box 20 4 22 6
paint polysilicon
box 21 5 21 5
label "in(1)" right polysilicon
box 20 6 22 12
paint ntransistor
box 22 6 27 12
paint ndiffusion
box 23 7 23 7
label "GND" right ndiffusion
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "in(0)" right polysilicon
box 15 6 20 12
paint ndiffusion
box 16 7 16 7
label "out" right ndiffusion
box 20 12 22 19
paint polysilicon
box 21 13 21 13
label "in(1)" right polysilicon
box 13 6 15 12
paint ntransistor
box 20 19 22 31
paint ptransistor
box 22 19 27 31
paint pdiffusion
box 23 20 23 20
label "out" right pdiffusion
box 8 6 13 12
paint ndiffusion
box 9 7 9 7
label "GND" right ndiffusion
box 13 12 15 19
paint polysilicon
box 14 13 14 13
label "in(0)" right polysilicon
box 15 19 20 31
paint pdiffusion
box 20 31 22 33
paint polysilicon
box 21 32 21 32
label "in(1)" right polysilicon
box 13 19 15 31
paint ptransistor
box 8 19 13 31
paint pdiffusion
box 9 20 9 20
label "Vdd" right pdiffusion
box 13 31 15 33
paint polysilicon
box 14 32 14 32
label "in(0)" right polysilicon
box 9 1 26 4
paint m1
box 10 2 10 2
label "GND" right m1
box 23 4 26 12
paint m1
box 24 5 24 5
label "GND" right m1
box 16 7 19 15
paint m1
box 17 8 17 8
label "out" right m1
box 9 4 12 12
paint m1
box 10 5 10 5
label "GND" right m1
box 16 15 26 18
paint m1
box 17 16 17 16
label "out" right m1
box 23 18 26 30
paint m1
box 24 19 24 19
label "out" right m1
box 9 25 12 30
paint m1
box 10 26 10 26
label "Vdd" right m1
box 9 26 12 29
paint pdc
box 10 27 10 27
label "Vdd" right pdc
box 16 8 19 11
paint ndc
box 17 9 17 9
label "out" right ndc
box 23 26 26 29
paint pdc
box 24 27 24 27
label "out" right pdc
box 23 8 26 11
paint ndc
box 24 9 24 9
label "GND" right ndc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "GND" right ndc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
