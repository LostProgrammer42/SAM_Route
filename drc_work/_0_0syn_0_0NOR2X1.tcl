xload _0_0syn_0_0NOR2X1
box 20 4 22 6
paint polysilicon
box 21 5 21 5
label "B" right polysilicon
box 20 6 22 12
paint ntransistor
box 22 6 27 12
paint ndiffusion
box 23 7 23 7
label "GND" right ndiffusion
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "A" right polysilicon
box 15 6 20 12
paint ndiffusion
box 16 7 16 7
label "Y" right ndiffusion
box 20 12 22 19
paint polysilicon
box 21 13 21 13
label "B" right polysilicon
box 13 6 15 12
paint ntransistor
box 20 19 22 34
paint ptransistor
box 22 19 27 34
paint pdiffusion
box 23 20 23 20
label "Y" right pdiffusion
box 8 6 13 12
paint ndiffusion
box 9 7 9 7
label "GND" right ndiffusion
box 13 12 15 19
paint polysilicon
box 14 13 14 13
label "A" right polysilicon
box 15 19 20 34
paint pdiffusion
box 20 34 22 36
paint polysilicon
box 21 35 21 35
label "B" right polysilicon
box 13 19 15 34
paint ptransistor
box 8 19 13 34
paint pdiffusion
box 9 20 9 20
label "Vdd" right pdiffusion
box 13 34 15 36
paint polysilicon
box 14 35 14 35
label "A" right polysilicon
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
label "Y" right m1
box 9 4 12 12
paint m1
box 10 5 10 5
label "GND" right m1
box 16 15 26 18
paint m1
box 17 16 17 16
label "Y" right m1
box 23 18 26 33
paint m1
box 24 19 24 19
label "Y" right m1
box 9 28 12 33
paint m1
box 10 29 10 29
label "Vdd" right m1
box 9 29 12 32
paint pdc
box 10 30 10 30
label "Vdd" right pdc
box 16 8 19 11
paint ndc
box 17 9 17 9
label "Y" right ndc
box 23 29 26 32
paint pdc
box 24 30 24 30
label "Y" right pdc
box 23 8 26 11
paint ndc
box 24 9 24 9
label "GND" right ndc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "GND" right ndc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
