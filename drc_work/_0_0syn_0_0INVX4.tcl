xload _0_0syn_0_0INVX4
box 13 2 22 4
paint polysilicon
box 14 3 14 3
label "A" right polysilicon
box 20 4 22 6
paint polysilicon
box 21 5 21 5
label "A" right polysilicon
box 22 6 27 16
paint ndiffusion
box 23 7 23 7
label "Y" right ndiffusion
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "A" right polysilicon
box 8 6 13 16
paint ndiffusion
box 9 7 9 7
label "Y" right ndiffusion
box 20 6 22 16
paint ntransistor
box 20 16 22 23
paint polysilicon
box 21 17 21 17
label "A" right polysilicon
box 13 6 15 16
paint ntransistor
box 15 6 20 16
paint ndiffusion
box 16 7 16 7
label "GND" right ndiffusion
box 20 23 22 38
paint ptransistor
box 22 23 27 38
paint pdiffusion
box 23 24 23 24
label "Vdd" right pdiffusion
box 13 16 15 23
paint polysilicon
box 14 17 14 17
label "A" right polysilicon
box 8 23 13 38
paint pdiffusion
box 9 24 9 24
label "Vdd" right pdiffusion
box 15 23 20 38
paint pdiffusion
box 16 24 16 24
label "Y" right pdiffusion
box 20 38 22 40
paint polysilicon
box 21 39 21 39
label "A" right polysilicon
box 13 23 15 38
paint ptransistor
box 13 38 15 40
paint polysilicon
box 14 39 14 39
label "A" right polysilicon
box 9 1 26 4
paint m1
box 10 2 10 2
label "Y" right m1
box 23 4 26 15
paint m1
box 24 5 24 5
label "Y" right m1
box 23 15 32 18
paint m1
box 24 16 24 16
label "Y" right m1
box 9 4 12 12
paint m1
box 10 5 10 5
label "Y" right m1
box 29 18 32 40
paint m1
box 30 19 30 19
label "Y" right m1
box 16 40 32 43
paint m1
box 17 41 17 41
label "Y" right m1
box 16 7 19 12
paint m1
box 17 8 17 8
label "GND" right m1
box 16 32 19 40
paint m1
box 17 33 17 33
label "Y" right m1
box 9 29 12 37
paint m1
box 10 30 10 30
label "Vdd" right m1
box 9 26 26 29
paint m1
box 10 27 10 27
label "Vdd" right m1
box 23 29 26 37
paint m1
box 24 30 24 30
label "Vdd" right m1
box 23 33 26 36
paint pdc
box 24 34 24 34
label "Vdd" right pdc
box 9 33 12 36
paint pdc
box 10 34 10 34
label "Vdd" right pdc
box 16 8 19 11
paint ndc
box 17 9 17 9
label "GND" right ndc
box 23 8 26 11
paint ndc
box 24 9 24 9
label "Y" right ndc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "Y" right ndc
box 16 33 19 36
paint pdc
box 17 34 17 34
label "Y" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
