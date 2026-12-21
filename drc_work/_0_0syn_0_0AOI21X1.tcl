xload _0_0syn_0_0AOI21X1
box 20 4 22 6
paint polysilicon
box 21 5 21 5
label "B" right polysilicon
box 20 6 22 16
paint ntransistor
box 22 6 26 16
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
box 26 10 27 16
paint ndiffusion
box 27 8 29 10
paint polysilicon
box 28 9 28 9
label "C" right polysilicon
box 13 6 15 16
paint ntransistor
box 20 23 22 38
paint ptransistor
box 27 10 29 16
paint ntransistor
box 27 16 29 23
paint polysilicon
box 28 17 28 17
label "C" right polysilicon
box 22 23 27 38
paint pdiffusion
box 23 24 23 24
label "#7" right pdiffusion
box 29 10 34 16
paint ndiffusion
box 30 11 30 11
label "GND" right ndiffusion
box 8 6 13 16
paint ndiffusion
box 9 7 9 7
label "GND" right ndiffusion
box 13 16 15 23
paint polysilicon
box 14 17 14 17
label "A" right polysilicon
box 15 23 20 38
paint pdiffusion
box 16 24 16 24
label "Vdd" right pdiffusion
box 20 38 22 40
paint polysilicon
box 21 39 21 39
label "B" right polysilicon
box 27 23 29 38
paint ptransistor
box 13 23 15 38
paint ptransistor
box 29 23 34 38
paint pdiffusion
box 30 24 30 24
label "Y" right pdiffusion
box 27 38 29 40
paint polysilicon
box 28 39 28 39
label "C" right polysilicon
box 8 23 13 38
paint pdiffusion
box 9 24 9 24
label "#7" right pdiffusion
box 13 38 15 40
paint polysilicon
box 14 39 14 39
label "A" right polysilicon
box 15 4 33 7
paint m1
box 16 5 16 5
label "GND" right m1
box 30 7 33 16
paint m1
box 31 8 31 8
label "GND" right m1
box 23 10 26 19
paint m1
box 24 11 24 11
label "Y" right m1
box 9 7 18 11
paint m1
box 10 8 10 8
label "GND" right m1
box 23 19 33 22
paint m1
box 24 20 24 20
label "Y" right m1
box 30 22 33 37
paint m1
box 31 23 31 23
label "Y" right m1
box 9 11 12 12
paint m1
box 10 12 10 12
label "GND" right m1
box 9 29 12 37
paint m1
box 10 30 10 30
label "#7" right m1
box 9 26 26 29
paint m1
box 10 27 10 27
label "#7" right m1
box 16 32 19 37
paint m1
box 17 33 17 33
label "Vdd" right m1
box 23 29 26 37
paint m1
box 24 30 24 30
label "#7" right m1
box 16 33 19 36
paint pdc
box 17 34 17 34
label "Vdd" right pdc
box 23 33 26 36
paint pdc
box 24 34 24 34
label "#7" right pdc
box 9 33 12 36
paint pdc
box 10 34 10 34
label "#7" right pdc
box 23 11 26 14
paint ndc
box 24 12 24 12
label "Y" right ndc
box 30 33 33 36
paint pdc
box 31 34 31 34
label "Y" right pdc
box 30 12 33 15
paint ndc
box 31 13 31 13
label "GND" right ndc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "GND" right ndc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
