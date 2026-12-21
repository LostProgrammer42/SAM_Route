xload _0_0syn_0_0NOR3X1
box 27 4 29 6
paint polysilicon
box 28 5 28 5
label "C" right polysilicon
box 27 6 29 12
paint ntransistor
box 29 6 34 12
paint ndiffusion
box 30 7 30 7
label "Y" right ndiffusion
box 20 4 22 6
paint polysilicon
box 21 5 21 5
label "B" right polysilicon
box 22 6 27 12
paint ndiffusion
box 23 7 23 7
label "GND" right ndiffusion
box 27 12 29 19
paint polysilicon
box 28 13 28 13
label "C" right polysilicon
box 20 6 22 12
paint ntransistor
box 27 19 29 42
paint ptransistor
box 29 19 34 42
paint pdiffusion
box 30 20 30 20
label "Y" right pdiffusion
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
box 22 19 27 42
paint pdiffusion
box 27 42 29 44
paint polysilicon
box 28 43 28 43
label "C" right polysilicon
box 13 6 15 12
paint ntransistor
box 20 19 22 42
paint ptransistor
box 8 6 13 12
paint ndiffusion
box 9 7 9 7
label "GND" right ndiffusion
box 13 12 15 19
paint polysilicon
box 14 13 14 13
label "A" right polysilicon
box 15 19 20 42
paint pdiffusion
box 20 42 22 44
paint polysilicon
box 21 43 21 43
label "B" right polysilicon
box 13 42 15 44
paint polysilicon
box 14 43 14 43
label "A" right polysilicon
box 13 19 15 42
paint ptransistor
box 8 19 13 42
paint pdiffusion
box 9 20 9 20
label "Vdd" right pdiffusion
box 9 1 26 4
paint m1
box 10 2 10 2
label "GND" right m1
box 23 4 26 12
paint m1
box 24 5 24 5
label "GND" right m1
box 30 7 33 19
paint m1
box 31 8 31 8
label "Y" right m1
box 9 4 12 12
paint m1
box 10 5 10 5
label "GND" right m1
box 16 19 33 22
paint m1
box 17 20 17 20
label "Y" right m1
box 16 7 19 19
paint m1
box 17 8 17 8
label "Y" right m1
box 30 22 33 41
paint m1
box 31 23 31 23
label "Y" right m1
box 9 36 12 41
paint m1
box 10 37 10 37
label "Vdd" right m1
box 9 37 12 40
paint pdc
box 10 38 10 38
label "Vdd" right pdc
box 23 8 26 11
paint ndc
box 24 9 24 9
label "GND" right ndc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "GND" right ndc
box 30 8 33 11
paint ndc
box 31 9 31 9
label "Y" right ndc
box 16 8 19 11
paint ndc
box 17 9 17 9
label "Y" right ndc
box 30 37 33 40
paint pdc
box 31 38 31 38
label "Y" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
