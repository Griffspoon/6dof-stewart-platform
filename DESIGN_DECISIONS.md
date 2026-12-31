# Design decisions

## Servo selection

The controller needs each horn to hold a commanded angle. The first order was for DigiKey 1738-1247-ND. The [historical SER0037 datasheet](https://media.digikey.com/pdf/Data%20Sheets/DFRobot%20PDFs/SER0037_Web.pdf) describes a continuous-rotation unit whose input controls speed and direction. That version cannot hold the angle required by the linkage. The [current SER0037 page](https://www.dfrobot.com/product-1106.html) describes different behavior under the same SKU. The original order is excluded from the build.

The prototype uses six [SER0046 positional servos](https://www.dfrobot.com/product-1970.html). Their 270° nominal command range describes the servo by itself. Joint articulation, interference and the controller's travel limits constrain assembled motion.

## One controller

The original concept used a Nano ESP32. The working design uses an Uno R3 for all six servo channels and USB serial communication. MATLAB sends requests and displays commanded motion. The Uno runs the inverse kinematics and generates the pulses. The motion software does not require the optional accelerometer and gyroscope.

## Motor orientation and links

Reversing the servo bodies routed the cables outward and increased spacing between neighboring horns. Reversing a software direction sign cannot correct a shaft that has moved. The V7 model shifts alternate shafts tangentially by an estimated 10.2 mm. Measure the actual six positions before relying on that approximation.

Printed spline detail was unreliable with both 0.4 mm and 0.2 mm nozzles. I printed and installed PLA adapters to use the supplied horn interface. Threading rod ends directly into printed spacers simplified assembly. The prototype still has play, and the source of that play needs to be isolated at each interface.

## Neutral and feedback

V7 lets the operator move the plate in all six coordinates and save the accepted offset as a new zero. The commanded offsets are added component by component in the original coordinate system. This is a practical trim method for the prototype. It cannot identify actual leg lengths or measure plate motion.

The [rotary Stewart platform derivation](https://raw.org/research/inverse-kinematics-of-a-stewart-platform/) informed the joint layout and kinematic model.
