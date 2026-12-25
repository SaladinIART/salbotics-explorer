# One wheel on the bench, with a Raspberry Pi Pico

One motor, one MDD3A driver and one Pico, before the drive board or the frame is ordered. It answers the questions that
everything else depends on: real torque, real current, heat, and counts a turn. It covers the motor rows of stage 2 in
[BENCH_2A_STAGES.md](BENCH_2A_STAGES.md); the pass limits are there.

**Status (2026-12-25): the program builds and its logic is tested against a simulated motor. It has never run on real
hardware.** Buying parts still waits for the hardware hold (D-040) to lift.

The motor is run by the robot's own control code (`drive_core.h`), so the results carry over to the drive board.

## Parts

| Part | Qty | Note |
|---|---|---|
| Pololu 37D motor, 12 V, 70:1, with 64 CPR encoder | 1 | the robot's wheel motor, and later one of its six |
| Cytron MDD3A driver | 1 | 4 to 16 V; 3 A continuous. More than 16 V destroys it |
| Raspberry Pi Pico (RP2040) with header pins | 1 | plain Pico, not a Pico 2 |
| Resistors: 10k x5, 15k x2, 47k x1; capacitor 100 nF x1 | | 1/4 W is enough |
| Breadboard, jumper wires, USB **data** cable | | |
| Your bench supply, clamp meter (DC), kitchen scale, torque arm, luggage scale, IR thermometer | | [E6_BENCH_KIT.md](E6_BENCH_KIT.md) |

## Wiring

Do all of this with the supply off and the USB cable out. **The four thick wires (supply to driver, driver to motor) go
straight into the driver's screw terminals, never through the breadboard.**

| From | To | Through |
|---|---|---|
| Supply + | MDD3A power + | thick wire |
| Supply - | MDD3A power - | thick wire |
| MDD3A M1A, M1B outputs | motor red, motor black | thick wire |
| MDD3A input GND | Pico GND (pin 18) | |
| Pico GPIO 14 (pin 19) | MDD3A input M1A | and 10k from this wire to GND |
| Pico GPIO 15 (pin 20) | MDD3A input M1B | and 10k from this wire to GND |
| Encoder supply (blue) | Pico VBUS, 5 V (pin 40) | |
| Encoder ground (green) | Pico GND (pin 38) | |
| Encoder A (yellow) | Pico GPIO 2 (pin 4) | 10k in series, then 15k from the Pico pin to GND |
| Encoder B (white) | Pico GPIO 3 (pin 5) | 10k in series, then 15k from the Pico pin to GND |
| Supply + | Pico GPIO 26 (pin 31) | 47k in series, then 10k and 100 nF from the Pico pin to GND |

- The wire colours are an Assumption: check them against the drawing for your motor before you connect anything.
- **Why the 10k from each PWM wire to GND:** when the USB cable comes out, the Pico loses its power. These two resistors then
  hold the driver's inputs low, and the motor stops. Without them the pull-out stop is not certain.
- **Why the dividers:** the encoder gives 5 V and the supply 12 V. A Pico pin stands 3.3 V.
- The supply's minus is joined to the laptop through USB. Use a floating output (nothing linked to its earth socket).

## Before the motor turns

1. Clamp the motor. Nothing on the shaft yet. Safety glasses on, loose sleeves and hair away.
2. Load the program: hold the Pico's BOOTSEL button, plug in the USB cable, copy `one_wheel.uf2` to the RPI-RP2 drive.
   The Pico's LED then blinks once a second.
3. Measure both PWM wires to GND: 0 V. Pull the USB cable out and measure again: still 0 V. Plug it back in.
4. Set the supply to **12.0 V with the meter, output off**, and its limit to 0.3 A. Connect it and switch on. The limit light
   stays off. Then set the limit to **3.5 A**.
5. Know your two stops: **any key** on the laptop, and the supply's **output switch**. Keep a hand near the switch.

Build the program and start the laptop side (Windows):

```powershell
.venv\Scripts\python firmware\tools\build_one_wheel.py
.venv\Scripts\python firmware\tools\one_wheel.py
```

## Commands

| Command | What it does |
|---|---|
| `speed 20` | 20 rpm for 5 seconds; `speed -20` runs backward |
| `speed 20 60` | 20 rpm for 60 seconds. The most is 150 rpm and 330 seconds |
| `stall` or `stall -1` | asks for `yes`, then pushes a held shaft for 2 seconds at up to 3 A, then refuses to run for 30 seconds |
| `zero`, `turns 10` | set the count to 0; after ten turns by hand, show the counts a turn |
| `gains 0.2 2` | the speed loop's kp and ki, until the Pico restarts |
| `status` | count, supply voltage, rest time left |

Each run is saved in `Documents\Explorer 6 one wheel`: one file with the numbers, and one line in `runs.csv` with the meter
readings you type in.

**The program's current is an estimate** from the motor's data sheet. The clamp meter is the truth, and it goes around **one
motor wire**. The supply wire shows less: about 1.6 A while the motor gets 3 A (Calculated).

## It stops by itself when

- the time is up, or you press a key;
- the laptop program closes, or the USB cable comes out;
- the wheel is blocked for 0.5 seconds (except in `stall`), or turns against the command;
- the supply leaves 9 to 14 V. It also refuses to start outside 11 to 13 V;
- the shaft moves more than 30 degrees in `stall`: the arm is not holding it;
- the Pico's own watchdog finds the program hung.

## Steps

Stop at the first row that fails. The rows are those of stage 2.

| Row | Do | Expect |
|---|---|---|
| S2.1 | supply off, motor wires off the driver: measure the motor pair and the encoder's supply pair | motor about 2.2 ohm; the encoder pair not a short |
| S2.2 | `speed 20`: watch the shaft, then `status` | the count goes up, and the direction is the one you call forward |
| S2.3 | supply **off**, USB in: mark the shaft, `zero`, ten turns by hand, `turns 10` | 4480, within 2 % |
| S2.4 | not with this program: motor straight on the supply at 6 V, as stage 2 says | 2.75 A |
| S2.5 | `speed 150 10`, clamp meter | about 0.2 A, under 0.4 A |
| Speed step | `speed 60 3`, then `speed 75 3` | 90 % within 0.3 s, under 10 % overshoot, within 2 rpm after 0.5 s |
| S2.6, S2.7 | torque arm on the shaft, its bolt on the kitchen scale, clamp meter on: `stall`, `yes` | 2.4 to 3.5 A; about 0.72 kg on the scale (14.3 kg.cm) |
| S2.8, S2.9 | wheel on, strap over it, luggage scale at 0.87 kg: `speed 20 300`, then both temperatures at once | about 1.31 A; motor under 60 C, driver chip under 70 C |

- **S2.2, "the count runs against the command":** swap the encoder's yellow and white wires. Then, if forward is the wrong way
  round for you, swap the motor's two wires **and** yellow and white again.
- **S2.6:** the arm swings if it slips. Stand to the side, and try `stall` or `stall -1` so that it presses **down** on the scale.
- **S2.8:** look at the motor every minute. Too hot to touch, a smell or smoke: supply off.

## Afterwards

Copy the results into the bench results as stage 2 says. If the torque or the current is more than 25 % away from the table, do
not order the other five motors: the sizing sums need another look first.
