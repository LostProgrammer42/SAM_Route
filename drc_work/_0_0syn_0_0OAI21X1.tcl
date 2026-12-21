xload _0_0syn_0_0OAI21X1
box 29 4 31 6
paint polysilicon
box 30 5 30 5
label "A" right polysilicon
box 29 6 31 16
paint ntransistor
box 31 6 36 16
paint ndiffusion
box 32 7 32 7
label "#3" right ndiffusion
box 22 4 24 6
paint polysilicon
box 23 5 23 5
label "B" right polysilicon
box 24 6 29 16
paint ndiffusion
box 25 7 25 7
label "GND" right ndiffusion
box 29 16 31 23
paint polysilicon
box 30 17 30 17
label "A" right polysilicon
box 22 6 24 16
paint ntransistor
box 29 23 31 38
paint ptransistor
box 31 23 36 38
paint pdiffusion
box 32 24 32 24
label "Vdd" right pdiffusion
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "C" right polysilicon
box 15 6 22 16
paint ndiffusion
box 16 7 16 7
label "#3" right ndiffusion
box 22 16 24 23
paint polysilicon
box 23 17 23 17
label "B" right polysilicon
box 24 23 29 38
paint pdiffusion
box 29 38 31 40
paint polysilicon
box 30 39 30 39
label "A" right polysilicon
box 13 6 15 16
paint ntransistor
box 22 23 24 38
paint ptransistor
box 8 6 13 16
paint ndiffusion
box 9 7 9 7
label "Y" right ndiffusion
box 13 16 15 23
paint polysilicon
box 14 17 14 17
label "C" right polysilicon
box 18 23 22 38
paint pdiffusion
box 22 38 24 40
paint polysilicon
box 23 39 23 39
label "B" right polysilicon
box 13 23 15 31
paint ptransistor
box 15 23 18 31
paint pdiffusion
box 16 24 16 24
label "Y" right pdiffusion
box 8 23 13 31
paint pdiffusion
box 9 24 9 24
label "Vdd" right pdiffusion
box 13 31 15 33
paint polysilicon
box 14 32 14 32
label "C" right polysilicon
box 17 1 35 4
paint m1
box 18 2 18 2
label "#3" right m1
box 32 4 35 12
paint m1
box 33 5 33 5
label "#3" right m1
box 17 4 20 13
paint m1
box 18 5 18 5
label "#3" right m1
box 25 7 28 12
paint m1
box 26 8 26 8
label "GND" right m1
box 9 7 12 16
paint m1
box 10 8 10 8
label "Y" right m1
box 9 16 20 19
paint m1
box 10 17 10 17
label "Y" right m1
box 17 19 20 29
paint m1
box 18 20 18 20
label "Y" right m1
box 9 25 12 32
paint m1
box 10 26 10 26
label "Vdd" right m1
box 9 32 35 35
paint m1
box 10 33 10 33
label "Vdd" right m1
box 32 35 35 37
paint m1
box 33 36 33 36
label "Vdd" right m1
box 32 33 35 36
paint pdc
box 33 34 33 34
label "Vdd" right pdc
box 9 26 12 29
paint pdc
box 10 27 10 27
label "Vdd" right pdc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "Y" right ndc
box 17 25 20 28
paint pdc
box 18 26 18 26
label "Y" right pdc
box 25 8 28 11
paint ndc
box 26 9 26 9
label "GND" right ndc
box 32 8 35 11
paint ndc
box 33 9 33 9
label "#3" right ndc
box 17 9 20 12
paint ndc
box 18 10 18 10
label "#3" right ndc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
