# Prototype history

## December 31, 2026 · V7 — Cartesian neutral

I wanted to level and center the whole plate without deciding which six pulse widths would get it there. I added six Cartesian trim controls, a preview of the applied offsets and a saved reference in EEPROM. Saving redefines zero at the current command. Cancel returns to the previous reference. Reset clears the saved pose when the outputs are off.

## V6 — Persistent servo trim

I added individual pulse adjustment and retained the neutral settings across restarts. This solved the persistence problem, but centering the plate still meant adjusting several channels together.

## V5 — Live MATLAB display

I synchronized MATLAB with the Uno over USB. The controller reports geometry, pulse widths and commanded motion. The display follows the latest reported command. A heartbeat timeout requests a hold during synchronized motion.

## Earlier motion tests

- After rotating the motors for cable clearance, I corrected the mirrored directions and confirmed all six moved as intended.
- I started with an unloaded six-servo test, then ran the connected mechanism through individual axes and combined moves.
- The first small demo worked. I increased the range in stages, added motion scaling and blended the moves into a continuous show with two speeds.

## Initial build · December 2026

I modeled the plates, horns and links in SOLIDWORKS, then built an offline MATLAB model. I switched from the proposed Nano ESP32 to an Uno R3 and replaced the original continuous-rotation servos with SER0046 positional units. I printed the prototype in PLA and used a bench supply for the servos.

The A and B labels on CAD exports identify mechanical snapshots. The V numbers identify software iterations. Earlier software versions are described here for context. The runnable files are listed in [analysis](analysis/README.md).
