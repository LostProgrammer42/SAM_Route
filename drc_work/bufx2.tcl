xload bufx2
box 13 -1 18 0
paint polysilicon
box 14 0 14 0
label "_Y" right polysilicon
box 17 0 18 3
paint polysilicon
box 18 1 18 1
label "_Y" right polysilicon
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "_Y" right polysilicon
box 13 3 18 4
paint polysilicon
box 14 4 14 4
label "_Y" right polysilicon
box 8 6 13 16
paint ndiffusion
box 9 7 9 7
label "Y" right ndiffusion
box 14 0 17 3
paint polysilicon
box 15 1 15 1
label "_Y" right polysilicon
box 14 0 17 3
paint pc
box 15 1 15 1
label "_Y" right pc
box 13 6 15 16
paint ntransistor
box 13 0 14 3
paint polysilicon
box 14 1 14 1
label "_Y" right polysilicon
box 15 6 19 16
paint ndiffusion
box 16 7 16 7
label "GND" right ndiffusion
box 13 16 15 23
paint polysilicon
box 14 17 14 17
label "_Y" right polysilicon
box 19 10 20 16
paint ndiffusion
box 20 8 22 10
paint polysilicon
box 21 9 21 9
label "A" right polysilicon
box 8 23 13 38
paint pdiffusion
box 9 24 9 24
label "Y" right pdiffusion
box 13 23 15 38
paint ptransistor
box 20 10 22 16
paint ntransistor
box 20 16 22 23
paint polysilicon
box 21 17 21 17
label "A" right polysilicon
box 19 23 20 31
paint pdiffusion
box 22 10 27 16
paint ndiffusion
box 23 11 23 11
label "_Y" right ndiffusion
box 15 23 19 38
paint pdiffusion
box 16 24 16 24
label "Vdd" right pdiffusion
box 13 38 15 40
paint polysilicon
box 14 39 14 39
label "_Y" right polysilicon
box 20 23 22 31
paint ptransistor
box 22 23 27 31
paint pdiffusion
box 23 24 23 24
label "_Y" right pdiffusion
box 20 31 22 33
paint polysilicon
box 21 32 21 32
label "A" right polysilicon
box 14 -1 17 0
paint m1
box 15 0 15 0
label "_Y" right m1
box 14 0 17 3
paint m1
box 15 1 15 1
label "_Y" right m1
box 17 0 26 3
paint m1
box 18 1 18 1
label "_Y" right m1
box 14 3 17 4
paint m1
box 15 4 15 4
label "_Y" right m1
box 22 3 26 30
paint m1
box 23 4 23 4
label "_Y" right m1
box 9 7 12 37
paint m1
box 10 8 10 8
label "Y" right m1
box 16 24 19 29
paint m1
box 17 25 17 25
label "Vdd" right m1
box 16 10 19 15
paint m1
box 17 11 17 11
label "GND" right m1
box 16 25 19 28
paint pdc
box 17 26 17 26
label "Vdd" right pdc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "Y" right ndc
box 9 33 12 36
paint pdc
box 10 34 10 34
label "Y" right pdc
box 16 11 19 14
paint ndc
box 17 12 17 12
label "GND" right ndc
box 23 12 26 15
paint ndc
box 24 13 24 13
label "_Y" right ndc
box 23 26 26 29
paint pdc
box 24 27 24 27
label "_Y" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
