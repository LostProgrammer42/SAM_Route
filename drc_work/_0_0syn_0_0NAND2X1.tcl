xload _0_0syn_0_0NAND2X1
box 20 4 22 6
paint polysilicon
box 21 5 21 5
label "B" right polysilicon
box 20 6 22 16
paint ntransistor
box 22 6 27 16
paint ndiffusion
box 23 7 23 7
label "Y" right ndiffusion
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "A" right polysilicon
box 15 6 20 16
paint ndiffusion
box 20 16 22 23
paint polysilicon
box 21 17 21 17
label "B" right polysilicon
box 13 6 15 16
paint ntransistor
box 20 23 22 31
paint ptransistor
box 22 23 27 31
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
label "A" right polysilicon
box 15 23 20 31
paint pdiffusion
box 16 24 16 24
label "Y" right pdiffusion
box 20 31 22 33
paint polysilicon
box 21 32 21 32
label "B" right polysilicon
box 13 23 15 31
paint ptransistor
box 8 23 13 31
paint pdiffusion
box 9 24 9 24
label "Vdd" right pdiffusion
box 13 31 15 33
paint polysilicon
box 14 32 14 32
label "A" right polysilicon
box 23 7 26 13
paint m1
box 24 8 24 8
label "Y" right m1
box 23 13 32 16
paint m1
box 24 14 24 14
label "Y" right m1
box 9 7 12 12
paint m1
box 10 8 10 8
label "GND" right m1
box 29 16 32 33
paint m1
box 30 17 30 17
label "Y" right m1
box 16 33 32 36
paint m1
box 17 34 17 34
label "Y" right m1
box 16 25 19 33
paint m1
box 17 26 17 26
label "Y" right m1
box 9 22 12 30
paint m1
box 10 23 10 23
label "Vdd" right m1
box 9 19 26 22
paint m1
box 10 20 10 20
label "Vdd" right m1
box 23 22 26 30
paint m1
box 24 23 24 23
label "Vdd" right m1
box 23 26 26 29
paint pdc
box 24 27 24 27
label "Vdd" right pdc
box 9 26 12 29
paint pdc
box 10 27 10 27
label "Vdd" right pdc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "GND" right ndc
box 23 8 26 11
paint ndc
box 24 9 24 9
label "Y" right ndc
box 16 26 19 29
paint pdc
box 17 27 17 27
label "Y" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
