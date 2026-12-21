xload _0_0syn_0_0OAI22X1
box 34 4 36 6
paint polysilicon
box 35 5 35 5
label "A" right polysilicon
box 34 6 36 16
paint ntransistor
box 36 6 41 16
paint ndiffusion
box 37 7 37 7
label "#3" right ndiffusion
box 27 4 29 6
paint polysilicon
box 28 5 28 5
label "B" right polysilicon
box 29 6 34 16
paint ndiffusion
box 30 7 30 7
label "GND" right ndiffusion
box 34 16 36 23
paint polysilicon
box 35 17 35 17
label "A" right polysilicon
box 27 6 29 16
paint ntransistor
box 34 23 36 38
paint ptransistor
box 36 23 41 38
paint pdiffusion
box 37 24 37 24
label "Vdd" right pdiffusion
box 20 4 22 6
paint polysilicon
box 21 5 21 5
label "D" right polysilicon
box 22 6 27 16
paint ndiffusion
box 23 7 23 7
label "#3" right ndiffusion
box 27 16 29 23
paint polysilicon
box 28 17 28 17
label "B" right polysilicon
box 29 23 34 38
paint pdiffusion
box 34 38 36 40
paint polysilicon
box 35 39 35 39
label "A" right polysilicon
box 20 6 22 16
paint ntransistor
box 27 23 29 38
paint ptransistor
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "C" right polysilicon
box 15 6 20 16
paint ndiffusion
box 16 7 16 7
label "Y" right ndiffusion
box 20 16 22 23
paint polysilicon
box 21 17 21 17
label "D" right polysilicon
box 22 23 27 38
paint pdiffusion
box 23 24 23 24
label "Y" right pdiffusion
box 27 38 29 40
paint polysilicon
box 28 39 28 39
label "B" right polysilicon
box 13 38 15 40
paint polysilicon
box 14 39 14 39
label "C" right polysilicon
box 13 6 15 16
paint ntransistor
box 20 23 22 38
paint ptransistor
box 13 23 15 38
paint ptransistor
box 8 23 13 38
paint pdiffusion
box 9 24 9 24
label "Vdd" right pdiffusion
box 8 6 13 16
paint ndiffusion
box 9 7 9 7
label "#3" right ndiffusion
box 13 16 15 23
paint polysilicon
box 14 17 14 17
label "C" right polysilicon
box 15 23 20 38
paint pdiffusion
box 20 38 22 40
paint polysilicon
box 21 39 21 39
label "D" right polysilicon
box 9 1 40 4
paint m1
box 10 2 10 2
label "#3" right m1
box 37 4 40 12
paint m1
box 38 5 38 5
label "#3" right m1
box 16 7 19 15
paint m1
box 17 8 17 8
label "Y" right m1
box 9 4 12 12
paint m1
box 10 5 10 5
label "#3" right m1
box 16 15 26 18
paint m1
box 17 16 17 16
label "Y" right m1
box 23 4 26 12
paint m1
box 24 5 24 5
label "#3" right m1
box 23 18 26 37
paint m1
box 24 19 24 19
label "Y" right m1
box 37 32 40 33
paint m1
box 38 33 38 33
label "Vdd" right m1
box 30 7 33 12
paint m1
box 31 8 31 8
label "GND" right m1
box 31 33 40 37
paint m1
box 32 34 32 34
label "Vdd" right m1
box 31 37 34 40
paint m1
box 32 38 32 38
label "Vdd" right m1
box 9 32 12 33
paint m1
box 10 33 10 33
label "Vdd" right m1
box 15 37 18 40
paint m1
box 16 38 16 38
label "Vdd" right m1
box 15 40 34 43
paint m1
box 16 41 16 41
label "Vdd" right m1
box 9 33 18 37
paint m1
box 10 34 10 34
label "Vdd" right m1
box 37 33 40 36
paint pdc
box 38 34 38 34
label "Vdd" right pdc
box 9 33 12 36
paint pdc
box 10 34 10 34
label "Vdd" right pdc
box 16 8 19 11
paint ndc
box 17 9 17 9
label "Y" right ndc
box 23 33 26 36
paint pdc
box 24 34 24 34
label "Y" right pdc
box 30 8 33 11
paint ndc
box 31 9 31 9
label "GND" right ndc
box 37 8 40 11
paint ndc
box 38 9 38 9
label "#3" right ndc
box 23 8 26 11
paint ndc
box 24 9 24 9
label "#3" right ndc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "#3" right ndc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
