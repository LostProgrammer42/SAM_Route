xload _0_0cell_0_0gnand3x0
box 27 3 29 5
paint polysilicon
box 28 4 28 4
label "in(2)" right polysilicon
box 27 5 29 20
paint ntransistor
box 29 5 34 20
paint ndiffusion
box 30 6 30 6
label "out" right ndiffusion
box 20 3 22 5
paint polysilicon
box 21 4 21 4
label "in(1)" right polysilicon
box 22 5 27 20
paint ndiffusion
box 27 20 29 27
paint polysilicon
box 28 21 28 21
label "in(2)" right polysilicon
box 20 5 22 20
paint ntransistor
box 27 27 29 33
paint ptransistor
box 29 27 34 33
paint pdiffusion
box 30 28 30 28
label "out" right pdiffusion
box 13 3 15 5
paint polysilicon
box 14 4 14 4
label "in(0)" right polysilicon
box 15 5 20 20
paint ndiffusion
box 20 20 22 27
paint polysilicon
box 21 21 21 21
label "in(1)" right polysilicon
box 22 27 27 33
paint pdiffusion
box 23 28 23 28
label "Vdd" right pdiffusion
box 27 33 29 35
paint polysilicon
box 28 34 28 34
label "in(2)" right polysilicon
box 13 5 15 20
paint ntransistor
box 20 27 22 33
paint ptransistor
box 8 5 13 20
paint ndiffusion
box 9 6 9 6
label "GND" right ndiffusion
box 13 20 15 27
paint polysilicon
box 14 21 14 21
label "in(0)" right polysilicon
box 15 27 20 33
paint pdiffusion
box 16 28 16 28
label "out" right pdiffusion
box 20 33 22 35
paint polysilicon
box 21 34 21 34
label "in(1)" right polysilicon
box 13 33 15 35
paint polysilicon
box 14 34 14 34
label "in(0)" right polysilicon
box 13 27 15 33
paint ptransistor
box 8 27 13 33
paint pdiffusion
box 9 28 9 28
label "Vdd" right pdiffusion
box 30 6 33 35
paint m1
box 31 7 31 7
label "out" right m1
box 16 35 33 38
paint m1
box 17 36 17 36
label "out" right m1
box 9 6 12 11
paint m1
box 10 7 10 7
label "GND" right m1
box 16 27 19 35
paint m1
box 17 28 17 28
label "out" right m1
box 9 24 12 32
paint m1
box 10 25 10 25
label "Vdd" right m1
box 9 21 26 24
paint m1
box 10 22 10 22
label "Vdd" right m1
box 23 24 26 32
paint m1
box 24 25 24 25
label "Vdd" right m1
box 23 28 26 31
paint pdc
box 24 29 24 29
label "Vdd" right pdc
box 9 28 12 31
paint pdc
box 10 29 10 29
label "Vdd" right pdc
box 9 7 12 10
paint ndc
box 10 8 10 8
label "GND" right ndc
box 30 7 33 10
paint ndc
box 31 8 31 8
label "out" right ndc
box 30 28 33 31
paint pdc
box 31 29 31 29
label "out" right pdc
box 16 28 19 31
paint pdc
box 17 29 17 29
label "out" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
