# INKY.md

Instructions for Inky on this project. Inky reads this file at the start of every message, so write here what you would otherwise repeat.

## User requirements
- Ultrasonic acoustic camera array; external controller provides clock and captures PDM; no onboard MCU requested.
- Two layers, 90 mm circular board, 1.6 mm thickness; centred 32 mm lens cutout.
- Sixteen SPH0641LU4H-1 or ICS-41350 microphones at radius 35 mm, evenly spaced 22.5 degrees; adjacent pairs share eight data lines with alternate SELECT grounded/powered.
- Four M2.5 non-plated mounting holes at radius 40 mm and diagonal angles.
- External 3.3 V power; sixteen 100 nF 0402 local capacitors and one 10 uF 0805 bulk capacitor.
- 4.8 MHz common PDM clock, 33 ohm source resistor, requested 50 ohm routing and continuous ground; ground pours both faces and stitching.
- Bottom centred 2x10 2.54 mm boxed IDC header outside microphone circle. Exact pin assignment is in user brief; preserve it.
- Physical microphone acoustic ports must match manufacturer land drawing.
- User requests complete PCB now, with reasonable implementation choices made autonomously.
