xload INVX8
box 34 4 36 6
paint polysilicon
box 35 5 35 5
label "A" right polysilicon
box 34 6 36 16
paint ntransistor
box 36 6 41 16
paint ndiffusion
box 37 7 37 7
label "Y" right ndiffusion
box 27 4 29 6
paint polysilicon
box 28 5 28 5
label "A" right polysilicon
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
label "A" right polysilicon
box 22 6 27 16
paint ndiffusion
box 23 7 23 7
label "Y" right ndiffusion
box 27 16 29 18
paint polysilicon
box 28 17 28 17
label "A" right polysilicon
box 29 23 34 38
paint pdiffusion
box 30 24 30 24
label "Y" right pdiffusion
box 34 38 36 40
paint polysilicon
box 35 39 35 39
label "A" right polysilicon
box 20 6 22 16
paint ntransistor
box 20 18 29 20
paint polysilicon
box 21 19 21 19
label "A" right polysilicon
box 27 23 29 38
paint ptransistor
box 27 40 36 42
paint polysilicon
box 28 41 28 41
label "A" right polysilicon
box 13 4 15 6
paint polysilicon
box 14 5 14 5
label "A" right polysilicon
box 15 6 20 16
paint ndiffusion
box 16 7 16 7
label "GND" right ndiffusion
box 20 16 22 18
paint polysilicon
box 21 17 21 17
label "A" right polysilicon
box 27 20 29 23
paint polysilicon
box 28 21 28 21
label "A" right polysilicon
box 22 23 27 38
paint pdiffusion
box 23 24 23 24
label "Vdd" right pdiffusion
box 27 38 29 40
paint polysilicon
box 28 39 28 39
label "A" right polysilicon
box 13 40 22 42
paint polysilicon
box 14 41 14 41
label "A" right polysilicon
box 13 6 15 16
paint ntransistor
box 13 16 15 23
paint polysilicon
box 14 17 14 17
label "A" right polysilicon
box 20 20 22 23
paint polysilicon
box 21 21 21 21
label "A" right polysilicon
box 15 23 20 38
paint pdiffusion
box 16 24 16 24
label "Y" right pdiffusion
box 20 23 22 38
paint ptransistor
box 20 38 22 40
paint polysilicon
box 21 39 21 39
label "A" right polysilicon
box 13 38 15 40
paint polysilicon
box 14 39 14 39
label "A" right polysilicon
box 8 23 13 38
paint pdiffusion
box 9 24 9 24
label "Vdd" right pdiffusion
box 8 6 13 16
paint ndiffusion
box 9 7 9 7
label "Y" right ndiffusion
box 13 23 15 38
paint ptransistor
box 16 1 33 4
paint m1
box 17 2 17 2
label "GND" right m1
box 30 4 33 12
paint m1
box 31 5 31 5
label "GND" right m1
box 37 7 40 15
paint m1
box 38 8 38 8
label "Y" right m1
box 16 4 19 12
paint m1
box 17 5 17 5
label "GND" right m1
box 3 15 40 18
paint m1
box 4 16 4 16
label "Y" right m1
box 3 18 6 40
paint m1
box 4 19 4 19
label "Y" right m1
box 9 7 12 15
paint m1
box 10 8 10 8
label "Y" right m1
box 23 7 26 15
paint m1
box 24 8 24 8
label "Y" right m1
box 3 40 33 43
paint m1
box 4 41 4 41
label "Y" right m1
box 9 26 40 29
paint m1
box 10 27 10 27
label "Vdd" right m1
box 16 32 19 40
paint m1
box 17 33 17 33
label "Y" right m1
box 37 29 40 37
paint m1
box 38 30 38 30
label "Vdd" right m1
box 30 32 33 40
paint m1
box 31 33 31 33
label "Y" right m1
box 9 29 12 37
paint m1
box 10 30 10 30
label "Vdd" right m1
box 23 29 26 37
paint m1
box 24 30 24 30
label "Vdd" right m1
box 37 33 40 36
paint pdc
box 38 34 38 34
label "Vdd" right pdc
box 23 33 26 36
paint pdc
box 24 34 24 34
label "Vdd" right pdc
box 9 33 12 36
paint pdc
box 10 34 10 34
label "Vdd" right pdc
box 30 8 33 11
paint ndc
box 31 9 31 9
label "GND" right ndc
box 16 8 19 11
paint ndc
box 17 9 17 9
label "GND" right ndc
box 37 8 40 11
paint ndc
box 38 9 38 9
label "Y" right ndc
box 23 8 26 11
paint ndc
box 24 9 24 9
label "Y" right ndc
box 9 8 12 11
paint ndc
box 10 9 10 9
label "Y" right ndc
box 30 33 33 36
paint pdc
box 31 34 31 34
label "Y" right pdc
box 16 33 19 36
paint pdc
box 17 34 17 34
label "Y" right pdc
proc lcell { x } { load "_0_0cell_0_0g${x}x0" }
