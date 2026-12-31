# Electronics

The Uno R3 receives commands over USB serial and drives six SER0046 signal inputs. The [software guide](../analysis/README.md) maps channels to pins. V7 computes commands without reading a platform sensor or the servos' analog feedback outputs.

Use a dedicated supply for the six servo loads, with a common ground reference to the Uno. USB powers the controller in this arrangement. Size the supply, conductors and distribution for simultaneous load and startup current. The prototype has no documented full-load current test. See [Arduino's servo guidance](https://docs.arduino.cc/learn/electronics/servo-motors/) and [DFRobot's SER0046 specifications](https://www.dfrobot.com/product-1970.html).

## Optional inertial sensing

The GY-521 carries an MPU-6050 accelerometer and gyroscope. Only the dedicated bench sketch polls it. The proposed I²C interface uses SDA on A4 and SCL on A5 with bidirectional level conversion. Verify the actual breakout's supply and pull-ups before wiring. No closed-loop stabilization or ball tracking is implemented.

See [linkage hardware](connections/linkage-hardware.md) for the mechanical interface and [BOM](../bom/bom.csv) for component references.

## Prototype and references

I powered the servos from my desktop bench supply. Its display reads 5.00 V in the [prototype video](images/platform-demo.mp4). I left the GY-521 and SparkFun converter disconnected. The sensor branches in the diagrams show the proposed interface.

[![Wiring and printed links before fitting the top plate](images/bench.jpg)](images/bench.jpg)

| File | Use |
| --- | --- |
| [Uno electronics](6DOF_Platform_Uno_Electronics.pdf) | Earlier controller and power design |
| [Uno wiring and process flow](Uno_R3_Wiring_and_PFD.pdf) | Proposed wiring including the optional sensor |
| [GY-521 schematic](ACCEL.GYRO%20SCHEMATIC.jpg) | Sensor circuit reference |
| [Nano ESP32 datasheet](arduino/ABX00083-datasheet.pdf) | Original controller option |
| [SER0037 datasheet](servo%20docs/SER0037_Web.pdf) | Historical continuous-rotation unit |
| [SER0037 vendor sketch](servo%20docs/full_rotation_servo_test/full_rotation_servo_test.ino) | Historical single-servo example. Automatically cycles D10 through speed and stop commands. Do not run it on the assembled platform or use it for SER0046 positioning. |
