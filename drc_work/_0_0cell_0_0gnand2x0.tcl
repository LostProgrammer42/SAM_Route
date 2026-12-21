xload _0_0cell_0_0gnand2x0
box 20 4 22 6
paint polysilicon
box 21 5 21 5
label "in(1)" right polysilicon
box 20 6 22 16
paint ntransistor
box 22 6 27 16
paint ndiffusion
box 23 7 23 7
label "out" right ndiffusion
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "in(0)" right polysilicon
box 15 6 20 16
paint ndiffusion
box 20 16 22 23
paint polysilicon
box 21 17 21 17
label "in(1)" right polysilicon
box 13 6 15 16
paint ntransistor
box 20 23 22 29
paint ptransistor
box 22 23 27 29
paint pdiffusion
box 23 24 23 24
label "Vdd" right pdiffusion
box 8 6 13 16
paint ndiffusion
box 9 7 9 7
label "GND" right ndiffusion
box 13 16 15 23
paint polysilicon
box 14 17 14 17
label "in(0)" right polysilicon
box 15 23 20 29
paint pdiffusion
box 16 24 16 24
label "out" right pdiffusion
box 20 29 22 31
paint polysilicon
box 21 30 21 30
label "in(1)" right polysilicon
box 13 23 15 29
paint ptransistor
box 8 23 13 29
paint pdiffusion
box 9 24 9 24
label "Vdd" right pdiffusion
box 13 29 15 31
paint polysilicon
box 14 30 14 30
label "in(0)" right polysilicon
box 23 7 26 9
paint m1
box 24 8 24 8
label "out" right m1
box 23 9 32 12
paint m1
box 24 10 24 10
label "out" right m1
box 9 7 12 12
paint m1
box 10 8 10 8
label "GND" right m1
box 29 12 32 31
paint m1
box 30 13 30 13
label "out" right m1
box 16 31 32 34
paint m1
box 17 32 17 32
label "out" right m1
box 9 17 26 20
paint m1
box 10 18 10 18
label "Vdd" right m1
box 16 23 19 31
paint m1
box 17 24 17 24
label "out" right m1
box 9 20 12 28
paint m1
box 10 21 10 21
label "Vdd" right m1
box 23 20 26 28
paint m1
box 24 21 24 21
label "Vdd" right m1
box 23 24 26 27
paint pdc
box 24 25 24 25
label "Vdd" right pdc
box 9 24 12 27
paint pdc
box 10 25 10 25
label "Vdd" right pdc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "GND" right ndc
box 23 8 26 11
paint ndc
box 24 9 24 9
label "out" right ndc
box 16 24 19 27
paint pdc
box 17 25 17 25
label "out" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
