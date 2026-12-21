xload _0_0syn_0_0NAND3X1
box 27 3 29 5
paint polysilicon
box 28 4 28 4
label "C" right polysilicon
box 27 5 29 20
paint ntransistor
box 29 5 34 20
paint ndiffusion
box 30 6 30 6
label "Y" right ndiffusion
box 20 3 22 5
paint polysilicon
box 21 4 21 4
label "B" right polysilicon
box 22 5 27 20
paint ndiffusion
box 27 20 29 27
paint polysilicon
box 28 21 28 21
label "C" right polysilicon
box 20 5 22 20
paint ntransistor
box 27 27 29 35
paint ptransistor
box 29 27 34 35
paint pdiffusion
box 30 28 30 28
label "Y" right pdiffusion
box 13 3 15 5
paint polysilicon
box 14 4 14 4
label "A" right polysilicon
box 15 5 20 20
paint ndiffusion
box 20 20 22 27
paint polysilicon
box 21 21 21 21
label "B" right polysilicon
box 22 27 27 35
paint pdiffusion
box 23 28 23 28
label "Vdd" right pdiffusion
box 27 35 29 37
paint polysilicon
box 28 36 28 36
label "C" right polysilicon
box 13 5 15 20
paint ntransistor
box 20 27 22 35
paint ptransistor
box 8 5 13 20
paint ndiffusion
box 9 6 9 6
label "GND" right ndiffusion
box 13 20 15 27
paint polysilicon
box 14 21 14 21
label "A" right polysilicon
box 15 27 20 35
paint pdiffusion
box 16 28 16 28
label "Y" right pdiffusion
box 20 35 22 37
paint polysilicon
box 21 36 21 36
label "B" right polysilicon
box 13 35 15 37
paint polysilicon
box 14 36 14 36
label "A" right polysilicon
box 13 27 15 35
paint ptransistor
box 8 27 13 35
paint pdiffusion
box 9 28 9 28
label "Vdd" right pdiffusion
box 30 6 33 37
paint m1
box 31 7 31 7
label "Y" right m1
box 16 37 33 40
paint m1
box 17 38 17 38
label "Y" right m1
box 9 6 12 11
paint m1
box 10 7 10 7
label "GND" right m1
box 16 29 19 37
paint m1
box 17 30 17 30
label "Y" right m1
box 9 26 12 34
paint m1
box 10 27 10 27
label "Vdd" right m1
box 9 23 26 26
paint m1
box 10 24 10 24
label "Vdd" right m1
box 23 26 26 34
paint m1
box 24 27 24 27
label "Vdd" right m1
box 23 30 26 33
paint pdc
box 24 31 24 31
label "Vdd" right pdc
box 9 30 12 33
paint pdc
box 10 31 10 31
label "Vdd" right pdc
box 9 7 12 10
paint ndc
box 10 8 10 8
label "GND" right ndc
box 30 7 33 10
paint ndc
box 31 8 31 8
label "Y" right ndc
box 30 30 33 33
paint pdc
box 31 31 31 31
label "Y" right pdc
box 16 30 19 33
paint pdc
box 17 31 17 31
label "Y" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
