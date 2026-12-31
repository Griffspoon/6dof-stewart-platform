# Platform software

Start with the [offline model](Matlab%20SIM/stewart_platform_IK.m) to explore linkage motion without hardware. The other MATLAB file is a serial controller. It can energize the platform through the Uno.

## What changed in the control software

The first model had no serial link. I wanted to see the actual Arduino command stream while the physical platform moved, so V5 added live synchronization. V6 stored individual motor trims. In V7 I moved adjustment to the plate coordinates so I could center the mechanism by eye and save that pose as zero. [Development history](../CHANGELOG.md)

The early direction test used a separate flipped-mount sketch. The archived uniform-pulse test below cannot reproduce that direction correction. V7 includes the alternating signs and the estimated shaft shift.

## Which file does what?

| Program | Purpose | Important limit |
| --- | --- | --- |
| [stewart_platform_IK.m](Matlab%20SIM/stewart_platform_IK.m) | Original MATLAB model. Six pose sliders solve for horn angles. Six horn sliders use a numerical forward solve to recover a nearby plate pose. Reset restores the exported pose. | The original motor orientation predates the build. Unreachable inputs keep the last solution. Servo commands need measured calibration. |
| [Uno_Bench_Check.ino](Uno_Bench_Check/Uno_Bench_Check.ino) | Electrical checkout of an MPU-6050 and one or more unloaded servos. Reports accelerations in g and angular rates in degrees per second. | Expects I²C address and identity 0x68. Failed initialization or polling disables outputs. Skip this sketch when the IMU is absent. |
| [Six_Servo_Unloaded_Demo.ino](Six_Servo_Unloaded_Demo/Six_Servo_Unloaded_Demo.ino) | Centers all six channels sequentially. One cycle sends 1500 → 1560 → 1440 → 1500 µs to every channel. | Remove all linkages. Same pulse on every channel. No mirrored direction correction or plate kinematics. |
| [Stewart_Platform_Cartesian_Neutral_V7.ino](Stewart_Platform_Cartesian_Neutral_V7/Stewart_Platform_Cartesian_Neutral_V7.ino) | Uno firmware for inverse kinematics, pulse generation, Cartesian trim, scripted motion and serial telemetry. | Uses provisional geometry. Quick modes can attach six servos from OFF without measured calibration. |
| [Stewart_Platform_Cartesian_Neutral_V7.m](Stewart_Platform_Cartesian_Neutral_V7.m) | MATLAB interface for the V7 sketch. Draws the last commanded pose, shows pulses and provides six neutral sliders and two show speeds. | No measured platform pose. The on-screen motion can look correct while the linkage binds or the plate sits off center. |

## Hardware and serial setup

The three sketches target the Uno R3. Each is a separate program and uploading one replaces the previous sketch. Use the Arduino AVR Boards core and Servo library. V7 also uses EEPROM. The bench sketch uses Wire with timeout support.

| Channel | S1 | S2 | S3 | S4 | S5 | S6 |
| --- | --- | --- | --- | --- | --- | --- |
| Uno digital pin | D9 | D3 | D5 | D11 | D6 | D10 |
| V7 quick-mode slope sign | + | − | + | − | + | − |

1. Support the plate. Disconnect servo power for wiring and uploads. Remove rods for bench tests. Use a separate servo supply and common signal ground. Verify voltage, peak current capacity, distribution and clearances before enabling power. See [Arduino servo power guidance](https://docs.arduino.cc/learn/electronics/servo-motors/).
2. For the bench sketch, wait for `IMU OK`. Select a channel with `1` through `6`. Each `+` or `-` jog changes the pulse by 40 µs for 800 ms. `C` centers all and `X` stops pulses.
3. For the unloaded demo, use 115200 baud and Newline. Send `CENTER`, wait for `READY`, then `DEMO` for one cycle. `OFF` detaches the outputs. This test cannot establish the direction of a connected platform.
4. For V7, open the matching sketch folder in the Arduino IDE. With servo power disconnected, use `MODEL`, `STATUS` and `PREVIEW 0 0 0 0 0 0` at 115200 baud to inspect the model. A missing pulse preview is expected without calibration. Close Serial Monitor before opening the port in MATLAB.

## Which demonstration to use

| Mode | What moves | Purpose |
| --- | --- | --- |
| Unloaded sketch | All six shafts receive identical pulses | Check the disconnected actuators. |
| V7 `DEMO 1` through `DEMO 5` | Each axis separately, then combined poses | Inspect direction and coordinated travel. The default is level 4. Level 1 requests ±1 mm and ±0.5° before scaling. |
| V7 `SHOW 1` and `SHOW 2` | Continuous, blended plate movement | Smooth and fast versions of the sequence in the [prototype video](../docs/images/platform-demo.mp4). |

The show uses a nominal 25 ms frame interval and periods of 100 or 80 frames. Both modes return to the saved neutral. The firmware can reduce amplitude to satisfy its modeled limits. The upper software bounds of ±7, ±7, ±6 mm and ±4, ±4, ±5.3° do not establish physical travel.

## V7 coordinates and operating modes

Pose order is **X, Y, Z, Rx, Ry, Rz** in millimeters and degrees. Positive Z points up. The rotation matrix is Rz · Ry · Rx. For each leg, the solver rotates the upper attachment with the plate and finds the horn angle that keeps the distance between joint centers equal to the rod length.

| Parameter | V7 starting value | Interpretation |
| --- | ---: | --- |
| Shaft shift | 10.2 mm | Estimate for the 180° motor reversal, derived from the older motor model |
| Horn radius | 22 mm | Modeled shaft to ball center. The nominal mounting hole is at 20 mm. |
| Rod length | 110.5 mm | Joint center to joint center, including both ends |
| Neutral Z | 115.552 mm | Modeled top origin in the base frame |

**Quick modes.** `TRIM BEGIN`, `DEMO` and `SHOW` can enable outputs immediately. These modes use nominal alternating slopes of ±2000/270 µs per degree and a 1375–1625 µs pulse window. The firmware checks modeled paths and may reduce motion amplitude. These checks cannot detect contact, joint travel limits, backlash or stalled servos.

**Calibrated mode.** With outputs off, `GEOM` sets the four geometry values in table order and clears calibration. `CAL` sets each channel's center, signed slope and pulse bounds. After physical verification, `CONFIRM` and `ARM` enable the calibrated `POSE` path. Zero default slopes block this path. Geometry and calibration live in RAM. A stored pose offset can still affect the starting position after power cycling or changing geometry.

**MATLAB connection.** Run the V7 MATLAB script, choose the actual serial port (`COM4` is a default), then connect. The firmware returns geometry (`G`), baseline pulses (`N`), saved pose (`B`) and `SYNC READY V3`. V3 is the handshake string in both V7 files. A `T` frame contains the motion type, frame number, six commanded offsets in thousandths of mm or degrees and six pulse widths in µs.

**Neutral trim.** Begin trim commands the saved reference. The XYZ sliders span ±5 mm and the rotation sliders ±3°. Commands are relative to the saved reference and may be rejected. After motion settles, **Set as neutral** adds the accepted offsets to the reference, writes it to EEPROM and zeros the sliders. **Cancel** commands a return to the saved pose. **Reset** requires outputs off and clears the Cartesian reference. It does not correct shaft locations, linkage lengths or free play.

**Motion and stopping.** `DEMO` exercises individual axes and combined poses. `SHOW` blends an XY orbit, heave, coning tilt, yaw and a combined motion. `STOP` holds the last command. `OFF` stops pulses and the plate may drop. Neither disconnects power. The 2.5 s heartbeat timeout applies during synchronized motion and requests a hold. Preflight runs synchronously, so a stop command can wait for that calculation. Keep independent power cutoff accessible.
