# Mechanical design

The platform uses a fixed base, six rotary servo arms, six fixed-length links and a moving plate. Two rod ends per link allow the joints to pivot as the plate moves.

| CAD ID | Role | What to check |
| --- | --- | --- |
| 001 | Overall assembly | Both A and B exports still contain the SER0037 body and 59935K11 reference joints. |
| 003 / 004 | Spacer and joint assembly / M3 nut and washer assembly | Confirm actual thread engagement and side clearance. |
| 101 / 102 | Moving plate / lower platform | Measure the assembled joint coordinates and shaft axes from one base datum. |
| 103 | Original single-arm horn | Check spline fit and distance to the ball center before printing. |
| 105 / 106 | Spacer / washer | Verify joint-center length and axial play after assembly. |
| 901 / 906 | Earlier motor / Nano ESP32 models | Superseded for this build. |
| 907 / 909 | GY-521 model / Uno model | The motion controller uses the Uno. The IMU is optional. |

## Why the model differs from the prototype

The [original simulation](../analysis/Matlab%20SIM/stewart_platform_IK.m) uses assembly A, exported December 23. Its zero pose includes a −0.4683° pitch. During assembly the motor bodies were rotated 180° to route the cables outward. Both old STEP assemblies contain earlier motor geometry. The V7 model estimates the shaft displacement from that geometry.

A nominal 20 mm mounting hole and a modeled 22 mm effective radius refer to different points. Measure from the shaft axis to the assembled joint center. Verify each link's 110.5 mm nominal center spacing independently. Software trim cannot repair a dimensional error.

The original horn adapter trials have inconsistent revision labels. The B file identifies itself internally as A_7mm and the C file as B. Confirm the printed part before choosing a revision. There is no verified as-built CAD release.

## Files to open

| Export | Intended use |
| --- | --- |
| [Assembly A](step/001_6dof-platform_A.STEP.zip) · [Assembly B](step/001_6dof-platform_B.STEP.zip) | Inspect the early layout and joint stack. A is the original MATLAB reference. |
| [Assembly mesh](stl/001_6dof-platform_A.STL.zip) | Quick visual review of the original assembly |
| [Upper plate](step/Printing%20A/101%20-%20platform_A.STEP) · [Base](step/Printing%20A/102%20-%20lower%20platform_A.STEP) | Individual printed structures |
| [Spacer](step/Printing%20A/105%20spacer_A.STEP) · [Spacer mesh](stl/105%20spacer5s.STL) | Compare the spacer exports with the installed link |
| [Print trials](step/Printing%20A/) | Original horn and multiple adapter iterations |
| [Nano ESP32 references](step/arduino/) | Earlier board choice. See the [included hardware license](step/arduino/License.txt). |

I printed the structure, link spacers and horn adapters in PLA. The fasteners follow the CAD, and the actual joints are the ordered LUISAS SA3T/K M3 units. The installed horn adapter suffix was not recorded. Use the [bench photo](../docs/images/bench.jpg) to compare the physical layout with the original model.

The public mechanical files use STEP and STL. Extract each assembly ZIP before opening the model. The STL ZIP uses LZMA compression and can be opened with 7-Zip. The source assemblies remain local because native part history and linked file paths may identify the workstation.
