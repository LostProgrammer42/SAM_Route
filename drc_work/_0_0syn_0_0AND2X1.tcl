xload _0_0syn_0_0AND2X1
box 27 2 33 3
paint polysilicon
box 28 3 28 3
label "_Y" right polysilicon
box 32 3 33 6
paint polysilicon
box 33 4 33 4
label "_Y" right polysilicon
box 27 7 29 10
paint polysilicon
box 28 8 28 8
label "_Y" right polysilicon
box 27 6 33 7
paint polysilicon
box 28 7 28 7
label "_Y" right polysilicon
box 27 3 29 6
paint polysilicon
box 28 4 28 4
label "_Y" right polysilicon
box 29 3 32 6
paint polysilicon
box 30 4 30 4
label "_Y" right polysilicon
box 29 3 32 6
paint pc
box 30 4 30 4
label "_Y" right pc
box 27 10 29 16
paint ntransistor
box 29 10 34 16
paint ndiffusion
box 30 11 30 11
label "Y" right ndiffusion
box 20 4 22 6
paint polysilicon
box 21 5 21 5
label "A" right polysilicon
box 22 6 26 16
paint ndiffusion
box 23 7 23 7
label "GND" right ndiffusion
box 26 10 27 16
paint ndiffusion
box 27 16 29 23
paint polysilicon
box 28 17 28 17
label "_Y" right polysilicon
box 20 6 22 16
paint ntransistor
box 27 23 29 31
paint ptransistor
box 29 23 34 31
paint pdiffusion
box 30 24 30 24
label "Y" right pdiffusion
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "B" right polysilicon
box 15 6 20 16
paint ndiffusion
box 20 16 22 23
paint polysilicon
box 21 17 21 17
label "A" right polysilicon
box 22 23 27 31
paint pdiffusion
box 23 24 23 24
label "Vdd" right pdiffusion
box 27 31 29 33
paint polysilicon
box 28 32 28 32
label "_Y" right polysilicon
box 13 6 15 16
paint ntransistor
box 20 23 22 31
paint ptransistor
box 8 6 13 16
paint ndiffusion
box 9 7 9 7
label "_Y" right ndiffusion
box 13 16 15 23
paint polysilicon
box 14 17 14 17
label "B" right polysilicon
box 15 23 20 31
paint pdiffusion
box 16 24 16 24
label "_Y" right pdiffusion
box 20 31 22 33
paint polysilicon
box 21 32 21 32
label "A" right polysilicon
box 13 31 15 33
paint polysilicon
box 14 32 14 32
label "B" right polysilicon
box 13 23 15 31
paint ptransistor
box 8 23 13 31
paint pdiffusion
box 9 24 9 24
label "Vdd" right pdiffusion
box 29 2 32 3
paint m1
box 30 3 30 3
label "_Y" right m1
box 29 3 32 6
paint m1
box 30 4 30 4
label "_Y" right m1
box 9 7 12 8
paint m1
box 10 8 10 8
label "_Y" right m1
box 9 6 32 7
paint m1
box 10 7 10 7
label "_Y" right m1
box 9 4 29 6
paint m1
box 10 5 10 5
label "_Y" right m1
box 3 8 12 12
paint m1
box 4 9 4 9
label "_Y" right m1
box 23 10 26 15
paint m1
box 24 11 24 11
label "GND" right m1
box 30 11 33 30
paint m1
box 31 12 31 12
label "Y" right m1
box 3 33 19 36
paint m1
box 4 34 4 34
label "_Y" right m1
box 3 12 6 33
paint m1
box 4 13 4 13
label "_Y" right m1
box 16 25 19 33
paint m1
box 17 26 17 26
label "_Y" right m1
box 9 19 26 22
paint m1
box 10 20 10 20
label "Vdd" right m1
box 23 22 26 30
paint m1
box 24 23 24 23
label "Vdd" right m1
box 9 22 12 30
paint m1
box 10 23 10 23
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
label "_Y" right ndc
box 16 26 19 29
paint pdc
box 17 27 17 27
label "_Y" right pdc
box 23 11 26 14
paint ndc
box 24 12 24 12
label "GND" right ndc
box 30 12 33 15
paint ndc
box 31 13 31 13
label "Y" right ndc
box 30 26 33 29
paint pdc
box 31 27 31 27
label "Y" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
