# Salbotics robot kit manual (draft, CP-8 / CP-P10, D-021 / D-023)

Product name not final. **Draft: nobody has built a robot from it yet.** The first
build (CP-9) times every step and checks every expected reading; this manual is corrected after that.

| Chapter | You build or prove | Ends with |
|---|---|---|
| [1. Build the body](01_build_the_body.md) | brackets, motors, wheels | a rolling chassis that sits flat and weighs about 1.45 kg |
| [2. Electronics, wiring and first power-up](02_power_up.md) | bottom-plate parts, deck, carrier PCB, cables, FYP Pro sensors, firmware | the console reads the battery within 0.2 V of a multimeter |
| [3. Motor and encoder test](03_motor_encoder_test.md) | encoders, counts per turn, self-test, first drive | `SELF-TEST PASS: 10 of 10` and a measured 2 s drive |
| [4. Line follower pack](04_line_follower.md) | sensor bracket, I2C converter, calibration, PID tuning | 3 clean laps of the [test track](track_oval_a4.pdf) and your own gains |
| [5. Forklift pack](05_forklift.md) (draft) | mast, lead-screw lift, limit loop, steering bogie, servo trim, the phone's Forklift card | `Forklift steering found`, a straight bogie and a measured rear axle load |
| [6. Forklift modes](06_forklift_modes.md) (draft) | the operator's rules, your own step chain, the Auto job and taking it over, service mode | `Job: job finished: box set down` and a box moved by itself |
| [7. Off-road pack](07_offroad.md) (draft) | off-road plate, pivoting axle cradle, 100 mm tyres, 70 mm deck, cover, the chassis setting, tilt and slip | all four wheels on the ground over a 15 mm block, and a 20 deg ramp climbed |

Each chapter has the same parts: **why** (the idea behind the step), the parts, the steps with pictures, a
**test** with expected readings, and **fault cards** (what you see, the likely cause, the fix).

**How to read "Expected":** numbers come from the CAD or from a calculation shown next to them (Calculated).
Numbers marked **Assumption** come from seller listings or typical values and are checked on the first prototype.

**Two rules for every chapter:**
1. Battery switch off while you wire. Robot on its stand (wheels off the table) whenever the battery is on and you
   are not driving it.
2. Press Enter on an empty line in the console to stop the motors.

## Where the content comes from

- Pictures: drawn from the CAD by `cad/rover/render_steps.py` (run it after any CAD change):
  ```
  "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_rover.py
  "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/render_steps.py dump
  python cad/rover/render_steps.py draw
  ```
- Parts per step and the assembly order: [`HARDWARE.md`](../HARDWARE.md) (CP-R3 / CP-P5, from the CAD joints).
- Wiring: [`WIRING.md`](../WIRING.md) (CP-P10): power path, carrier plug map, the pre-made cable set wire by wire,
  checks and the optional crimping lesson; made by `product/rover/wiring.py` from the PCB and the CAD.
- Pins, console commands, safety stops and self-test ranges: [`FIRMWARE.md`](../FIRMWARE.md) and
  `firmware/lib/rover_core/` and the `SalboticsRobot` library (CP-7 to CP-P8).
- `base_station/tests/test_rover_manual.py` checks the chapters against those sources: parts per step against
  the CAD, the pin table against the firmware, the test ranges against the self-test, the commands against the
  console, and that every picture exists. `test_rover_wiring.py` checks the cables against the PCB.
