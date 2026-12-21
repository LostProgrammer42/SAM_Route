xload _0_0cell_0_0ginvx6
box 20 -1 29 0
paint polysilicon
box 21 0 21 0
label "in(0)" right polysilicon
box 13 0 29 1
paint polysilicon
box 14 1 14 1
label "in(0)" right polysilicon
box 29 4 34 24
paint ndiffusion
box 30 5 30 5
label "out" right ndiffusion
box 27 1 29 4
paint polysilicon
box 28 2 28 2
label "in(0)" right polysilicon
box 27 4 29 24
paint ntransistor
box 27 24 29 31
paint polysilicon
box 28 25 28 25
label "in(0)" right polysilicon
box 13 2 15 4
paint polysilicon
box 14 3 14 3
label "in(0)" right polysilicon
box 8 4 13 24
paint ndiffusion
box 9 5 9 5
label "GND" right ndiffusion
box 22 4 27 24
paint ndiffusion
box 23 5 23 5
label "GND" right ndiffusion
box 27 31 29 61
paint ptransistor
box 29 31 34 61
paint pdiffusion
box 30 32 30 32
label "out" right pdiffusion
box 13 1 22 2
paint polysilicon
box 14 2 14 2
label "in(0)" right polysilicon
box 13 4 15 24
paint ntransistor
box 20 4 22 24
paint ntransistor
box 20 24 22 31
paint polysilicon
box 21 25 21 25
label "in(0)" right polysilicon
box 22 31 27 61
paint pdiffusion
box 23 32 23 32
label "Vdd" right pdiffusion
box 27 61 29 63
paint polysilicon
box 28 62 28 62
label "in(0)" right polysilicon
box 20 2 22 4
paint polysilicon
box 21 3 21 3
label "in(0)" right polysilicon
box 15 4 20 24
paint ndiffusion
box 16 5 16 5
label "out" right ndiffusion
box 13 24 15 31
paint polysilicon
box 14 25 14 25
label "in(0)" right polysilicon
box 8 31 13 61
paint pdiffusion
box 9 32 9 32
label "Vdd" right pdiffusion
box 20 31 22 61
paint ptransistor
box 13 31 15 61
paint ptransistor
box 15 31 20 61
paint pdiffusion
box 16 32 16 32
label "out" right pdiffusion
box 20 61 22 63
paint polysilicon
box 21 62 21 62
label "in(0)" right polysilicon
box 13 61 15 63
paint polysilicon
box 14 62 14 62
label "in(0)" right polysilicon
box 9 -1 26 2
paint m1
box 10 0 10 0
label "GND" right m1
box 23 2 26 10
paint m1
box 24 3 24 3
label "GND" right m1
box 30 5 33 31
paint m1
box 31 6 31 6
label "out" right m1
box 9 2 12 10
paint m1
box 10 3 10 3
label "GND" right m1
box 16 31 33 34
paint m1
box 17 32 17 32
label "out" right m1
box 23 55 26 63
paint m1
box 24 56 24 56
label "Vdd" right m1
box 16 34 19 60
paint m1
box 17 35 17 35
label "out" right m1
box 16 5 19 31
paint m1
box 17 6 17 6
label "out" right m1
box 30 34 33 60
paint m1
box 31 35 31 35
label "out" right m1
box 9 63 26 66
paint m1
box 10 64 10 64
label "Vdd" right m1
box 9 55 12 63
paint m1
box 10 56 10 56
label "Vdd" right m1
box 23 56 26 59
paint pdc
box 24 57 24 57
label "Vdd" right pdc
box 9 56 12 59
paint pdc
box 10 57 10 57
label "Vdd" right pdc
box 23 6 26 9
paint ndc
box 24 7 24 7
label "GND" right ndc
box 9 6 12 9
paint ndc
box 10 7 10 7
label "GND" right ndc
box 30 6 33 9
paint ndc
box 31 7 31 7
label "out" right ndc
box 16 6 19 9
paint ndc
box 17 7 17 7
label "out" right ndc
box 30 56 33 59
paint pdc
box 31 57 31 57
label "out" right pdc
box 16 56 19 59
paint pdc
box 17 57 17 57
label "out" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
