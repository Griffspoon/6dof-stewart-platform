# Six-axis rotary Stewart platform

I built a Stewart platform with six hobby servos, an Arduino Uno R3 and a set of PLA parts I designed in SOLIDWORKS. The goal was to take a mechanism from CAD to a working prototype and see how closely I could get the real hardware to follow my MATLAB model.

[![The assembled platform next to the live MATLAB display](docs/images/platform.jpg)](docs/images/platform-demo.mp4)

[Watch the 25-second demo](docs/images/platform-demo.mp4) · [Run the software](analysis/README.md) · [Explore the CAD](cad/README.md) · [View the BOM](bom/bom.csv)

**December 2026 · Working prototype · V7**

Each servo rotates a horn connected to the top plate by a fixed-length link. To translate or tilt the plate, the Arduino calculates all six horn angles together. MATLAB displays the commands the Uno has applied. The platform runs open loop, so I still need independent measurements to quantify how closely it follows those commands.

## What I changed to get to V7

| What I wanted | What I changed |
| --- | --- |
| See how each horn affects the plate before building it | I added a second set of sliders to the MATLAB model. I could move the plate in six axes and solve for the horns, or move a horn and see the corresponding plate motion. |
| Test the motors before installing the gyro | I separated servo testing from the IMU checkout. That let me check one channel at a time and then run all six together with the links removed. |
| Get all six horns moving in the intended direction | I rotated the motors 180° so their cables could exit outward. Half the servos moved the wrong way in the first test. I corrected the alternating channel directions and updated the model to account for the new shaft locations. All six then moved correctly. |
| Demonstrate each axis without taking the servos to their limits | I added a short routine that moved one axis at a time, combined all six, then returned to neutral. The first ±1 mm and ±0.5° sequence worked, but the movement was hard to see. I added larger demo levels and a path check that scales down the motion when necessary. |
| Make the motion faster and smoother | I added two continuous show speeds. The sequence blends an XY orbit, vertical motion, tilt, yaw and a combined six-axis motion. |
| Watch the model and hardware move together | In V5 I connected MATLAB to the Uno over USB serial. MATLAB draws the latest commanded pose and displays each servo pulse as the show runs. |
| Center the plate without adjusting six servos individually | V6 let me save individual servo trims. In V7 I replaced those controls with X, Y, Z, Rx, Ry and Rz sliders. Once I center the plate, **Set as neutral** saves the pose in EEPROM. The next show moves relative to that reference and returns to it. |

V7 includes the controls I wanted for the demonstration. The remaining work is mechanical. The first assembled platform sat off center and had noticeable play. Saving a new zero makes the controls easier to use, but the model still needs measured shaft locations, horn radii and link lengths.

## Hardware

| Component | Prototype |
| --- | --- |
| Controller | Arduino Uno Rev3, USB serial at 115200 baud |
| Actuators | Six DFRobot SER0046 positional servos |
| Linkage | Six printed spacers, twelve LUISAS SA3T/K M3 rod ends and six printed horn adapters |
| Printed parts | PLA upper plate, base, spacers and adapters |
| Servo power | Desktop bench supply |
| Optional electronics | GY-521 and SparkFun converter purchased and left disconnected |

The Uno, servos and rod-end pack cost **$88.38** before taxes, freight and tariffs. This subtotal excludes filament, fasteners, wiring and bench equipment. [BOM details](bom/README.md)

## Where to start

- **Simulation** — Open [stewart_platform_IK.m](analysis/Matlab%20SIM/stewart_platform_IK.m) for the original offline geometry. The physical build uses the reversed motor orientation.
- **Hardware** — Read the [software guide](analysis/README.md) before connecting servo power. V7 quick modes can energize all six channels from OFF.
- **Design** — Review [mechanical changes](DESIGN_DECISIONS.md), [CAD exports](cad/README.md), [electrical notes](docs/README.md) and [linkage details](docs/connections/linkage-hardware.md).
- **Validation** — See the [test record](data/README.md) and [version history](CHANGELOG.md). Payload, repeatability and physical pose error remain unmeasured.

## Getting the files

The repository includes the demo and individual parts directly. Download and extract the [assembly archives](cad/README.md) for the two STEP snapshots and the STL mesh. The STL archive uses LZMA compression, which 7-Zip supports.
