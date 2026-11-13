# Chapter 2: Electronics, wiring and first power-up

**What you will have at the end:** a finished robot with the carrier PCB, all cables plugged, the firmware loaded,
and the console showing the battery voltage.
**Time:** about 60 minutes (Assumption: the cables come pre-made).
**Tools:** chapter 1 tools, a multimeter, a small flat screwdriver (screw terminals and the regulator's adjuster),
a USB data cable. Full wiring reference: [`WIRING.md`](../WIRING.md) (power path, plug map, every wire).

## 2.1 Why the power path looks like this

The robot has **two identical battery packs** (D-025): the **motor pack** drives the wheels, the **control pack**
runs the ESP32 and the sensors. Follow the energy from the cells, the way a fault current would travel:

```
MOTOR PACK
2 x 18650 -> protection board -> [BAT] -> carrier: 10 A fuse -> [SW] motor switch -> shunt R11 -> motor bus (VMOT)
                                                     |-> J3 [PWR-L] -> MDD3A #1 (left motors)
                                                     |-> J4 [PWR-R] -> MDD3A #2 (right motors)
                                   INA219 (U3) reads the shunt and the bus: motor pack volts and amps over I2C
CONTROL PACK
2 x 18650 -> protection board -> [CTRL] -> control switch -> [CTRL] -> carrier J20 -> 1.1 A fuse -> control bus
                                                     |-> 5 V regulator -> diode -> ESP32-S3 "5V" pin
                                                     |-> 100k / 33k divider -> GPIO 1 (control pack voltage)
```

The names in brackets are the cable tags. The carrier PCB makes every other joint in copper.

- **Protection board (BMS):** protects the *cells*. It cuts off if a cell is over-charged, drained below about
  2.5-3 V, or shorted. A drained lithium cell can be damaged for good.
- **Fuse:** protects the *wires*. If something shorts after the protection board, the fuse melts before the wires
  get hot. It is sized at 10 A: above the 8.2 A that flows if all 4 motors stall at once (Calculated, sizing CP-1),
  below what 18 AWG wire carries safely. It sits in the holder on the carrier.
- **Switches:** each cuts everything after it. Both sit in the rear flange, where your hand finds them without
  reaching over the wheels: the **motor switch** on the right (`SW` cable to J2), the **control switch** on the left
  (in the `CTRL` cable). Control switch on and motor switch off is the safe way to program and test on the desk:
  the robot is awake but cannot move.
- **Why two packs:** when all 4 motors stall, they pull about 8 A, and a pack's own resistance makes its voltage dip
  by more than 1 V. On one shared pack that dip can starve the 5 V regulator and restart the ESP32 in the last
  fifth to third of the charge (Calculated, `sim/power_split.py`). In a machine, this is why the PLC has its own
  24 V supply. With its own pack the controller never sees the dip.
- **5 V regulator:** the control pack gives 6.4-8.4 V, but the ESP32-S3 board wants 5 V. The LM2596 is a switching
  regulator: it wastes little power as heat.
- **Diode (1N5819):** when the USB cable is plugged in *and* the battery is on (you will do this for the
  self-test), two 5 V supplies meet at the board. The diode lets the regulator feed the board but stops the USB
  port from feeding back into the regulator. We have not confirmed whether the board blocks this itself
  (Assumption), so the diode makes it safe either way.
- **Wide copper for the motors:** the drivers' supply crosses the carrier on 6 mm wide copper, and the ground
  returns through a solid copper layer. Motor current never flows through the thin signal tracks, which would make
  the encoder and battery readings jump.
- **Divider:** the ESP32-S3 can only measure up to about 3.1 V. 100k and 33k turn the control pack's 8.4 V into
  8.4 x 33 / 133 = 2.08 V.
- **Motor pack monitor:** every amp of the motor pack flows through a 0.01 ohm resistor (the shunt); the INA219
  measures the tiny voltage across it (8 A makes 80 mV) and the pack voltage, and sends both over I2C. The robot
  knows when the motor switch is off, and you can log how much current the motors draw.
- **Encoders and sensors on 3.3 V:** the ESP32-S3's pins are damaged by 5 V. Powered from 3.3 V, the encoder and
  sensor outputs can never go above 3.3 V.

## 2.2 Step 4: power parts and the IMU on the bottom plate

![Step 4](img/step4_boards.png)

<!-- parts stage=4 -->
| Step 4 part | Qty |
|---|---:|
| 2 x 18650 holder | 2 |
| 2S protection board (BMS) | 2 |
| Rocker switch | 2 |
| GY-521 IMU (FYP Pro) | 1 |
| M3 brass standoff 5 mm | 2 |
| M3 hex bolt x 8 mm | 4 |
| M3 hex nut | 4 |
| M3 flat washer | 6 |
| M3 spring washer | 6 |

1. **IMU** (2 standoffs, FYP Pro): one standoff in the grid hole 40 mm behind and 20 mm left of the centre (under
   where the carrier will sit), the other in the small slot beside it. Underneath: flat washer, spring washer, nut. Set the IMU on top, chip up, and bolt it down with
   flat washer, spring washer, M3 x 8 mm. The slot lets the second hole land wherever your board's hole is
   (Assumption: GY-521 holes about 15 mm apart).
2. **Battery holders** (2 bolts each): bolt up from under the plate, with the nut inside the holder between the
   cells (Assumption: holder hole positions not checked yet). The **motor pack** holder lies across the plate on the
   right of the centre; the **control pack** holder lies lengthwise in front of it, on the left. Write MOTOR and
   CONTROL on them with a marker.
3. **Protection boards:** double-sided foam tape on the plate: the motor pack's beside its holder at the rear, the
   control pack's in the rear-left corner. Tie their wires to a grid hole.
4. **Switches:** each snaps into a 19 x 13 mm cut-out in the rear flange: the **motor switch** in the right one
   (red rocker), the **control switch** in the left one (black rocker).

**Do not put cells in the holder yet.**

## 2.3 Cables from below

The cable set is pre-made: each cable carries its tag at both ends, and the carrier has the same name printed next
to its plug. Every wire, colour and pin: [`WIRING.md`](../WIRING.md).

| Tag | From | To |
|---|---|---|
| `BAT` | protection board P+ / P- | carrier J1 (XT30) |
| `SW` | rocker switch | carrier J2 (screw terminal) |
| `CTRL` | control pack's protection board P+ (through the control switch) and P- | carrier J20 (screw terminal) |
| `MOT-FL`, `MOT-RL`, `MOT-FR`, `MOT-RR` | each motor's 6-pin plug | encoder wires to J9-J12; 2 motor wires to the MDD3A terminals |
| `IMU` | IMU header (FYP Pro) | carrier J13 |
| `PWR-L`, `PWR-R` | carrier J3, J4 | MDD3A #1, #2 VB+ / VB- |
| `SIG-L`, `SIG-R` | carrier J5, J6 | MDD3A #1, #2 input pins (red tag on M1A) |
| `LAS-FL`, `LAS-F`, `LAS-FR` | carrier J15, J17, J16 | laser sensors (FYP Pro) |
| `PACK` | carrier J18 | a pack (chapter 4) |

Now, before the deck goes on: plug `MOT-FL`, `MOT-RL`, `MOT-FR` and `MOT-RR` into the motors, `IMU` into the IMU,
`BAT` onto the motor pack's protection board, `SW` onto the motor switch, and `CTRL` onto the control pack's
protection board and the control switch. Bring every free end to the centre of the bottom plate
and hold the bundle with a cable tie: it goes up through the deck's cable hole in step 5.

## 2.4 Steps 5 to 8: columns, deck and the carrier PCB

![Step 5](img/step5_deck.png)

<!-- parts stage=5 -->
| Step 5 part | Qty |
|---|---:|
| Top deck | 1 |
| M3 brass standoff 40 mm | 6 |
| M3 hex bolt x 8 mm | 6 |
| M3 hex nut | 6 |
| M3 flat washer | 12 |
| M3 spring washer | 12 |

Each column: stud down through the bottom plate, flat washer, spring washer and nut underneath. Thread the cable
bundle up through the deck's centre hole, then lower the deck onto the 6 columns; on top, flat washer, spring washer
and an M3 x 8 mm bolt into each column. A 5 mm spanner holds the standoff while you tighten. The bolt goes
about 4.7 mm into the column's 6 mm thread (CAD check: at least 4 mm).

![Column joint, pulled apart](img/joint_column.png)

**Step 6, on the bench:** the 8 standoffs that will carry the two MDD3A drivers go on the carrier PCB before the
carrier goes on the robot (afterwards their nuts are out of reach under the board).

![Step 6](img/step6_carrier_bench.png)

<!-- parts stage=6 -->
| Step 6 part | Qty |
|---|---:|
| Carrier PCB rev 1 | 1 |
| M3 brass standoff 10 mm | 8 |
| M3 hex bolt x 8 mm | 8 |
| M3 hex nut | 8 |
| M3 flat washer | 16 |
| M3 spring washer | 16 |

Each standoff: stud down through the carrier's hole, flat washer, spring washer and nut underneath. Keep the 8 bolts
and their washers for step 8.

**Step 7:** the carrier PCB on the deck's rear half, on 4 x 6 mm standoffs in the deck grid holes. Thread the cable
bundle through the carrier's round hole as you lower it. Its USB end faces the robot's left.

![Step 7](img/step7_carrier.png)

<!-- parts stage=7 -->
| Step 7 part | Qty |
|---|---:|
| M3 brass standoff 6 mm | 4 |
| M3 hex bolt x 8 mm | 4 |
| M3 hex nut | 4 |
| M3 flat washer | 8 |
| M3 spring washer | 8 |

Two of the 4 carrier bolts sit under the left MDD3A: tighten them now.

**Step 8:** the plug-in boards and the plugs. The ESP32-S3 board pushes into its two sockets (USB to the robot's
left). Each MDD3A sits on its 4 standoffs, terminal block towards the front, and is held by the 4 bolts kept from
step 6. The 5 V regulator comes soldered to the carrier.

![Step 8](img/step6_controller.png)

<!-- parts stage=8 -->
| Step 8 part | Qty |
|---|---:|
| ESP32-S3-DevKitC-1 board | 1 |
| Cytron MDD3A motor driver | 2 |
| LM2596 5 V regulator | 1 |

Then plug, matching every tag to the name on the carrier:

1. `MOT-FL`, `MOT-RL`, `MOT-FR`, `MOT-RR` encoder plugs into J9, J10, J11, J12.
2. Their motor wires into the MDD3A terminals: FL to MDD3A #1 M1A / M1B, RL to #1 M2A / M2B, FR to MDD3A #2
   M1A / M1B, RR to #2 M2A / M2B. If a wheel later turns the wrong way, the self-test says which pair to swap.
3. `PWR-L` from J3 and `PWR-R` from J4 to the MDD3As' VB+ / VB- terminals. Red is +.
4. `SIG-L` from J5 and `SIG-R` from J6 to the MDD3As' input pins, red tag on M1A.
5. `IMU` into J13, `BAT` into J1, `SW` ferrules into J2, `CTRL` ferrules into J20 (red to VIN, black to GND).

**FYP Pro: laser sensor bracket.** The steel bracket bolts to 3 deck grid holes at the front; the 3 laser sensors
face front, front-left and front-right. Plug `LAS-FL` into J15, `LAS-F` into J17, `LAS-FR` into J16. With the
forklift pack fitted, the front sensor moves onto the fork carriage (the mast blocks it on the bracket) and uses the
pack's longer `LAS-F` lead.

![Laser sensor bracket](img/laser_pack.png)

<!-- parts stage=9 -->
| FYP Pro part | Qty |
|---|---:|
| Laser sensor bracket (2 mm steel) | 1 |
| VL53L0X laser sensor | 3 |
| M3 hex bolt x 10 mm | 9 |
| M3 hex nut | 9 |
| M3 flat washer | 12 |
| M3 spring washer | 12 |

Finally tie the bundle so nothing touches a wheel, and do the 5 checks in [`WIRING.md`](../WIRING.md) section 5
(cables against plug names, no short, fuse in place, grounds, `SIG` cables the right way round).

## 2.5 Which ESP32 pin does what

The carrier wires all of these; you do not connect them yourself. The tables are here so you know which pin to
read in your own code and which plug a fault points to.

### Motors

| Motor | Driver channel | Encoder A, B to ESP32 GPIO |
|---|---|---|
| front-left (FL) | MDD3A #1 M1A, M1B | 8, 9 |
| rear-left (RL) | MDD3A #1 M2A, M2B | 10, 11 |
| front-right (FR) | MDD3A #2 M1A, M1B | 12, 13 |
| rear-right (RR) | MDD3A #2 M2A, M2B | 14, 21 |

### Control signals

<!-- pins -->
| Signal | ESP32-S3 GPIO |
|---|---|
| MDD3A #1 M1A, M1B (front-left) | 4, 5 |
| MDD3A #1 M2A, M2B (rear-left) | 6, 7 |
| MDD3A #2 M1A, M1B (front-right) | 15, 16 |
| MDD3A #2 M2A, M2B (rear-right) | 17, 18 |
| Encoder front-left A, B | 8, 9 |
| Encoder rear-left A, B | 10, 11 |
| Encoder front-right A, B | 12, 13 |
| Encoder rear-right A, B | 14, 21 |
| Battery divider middle (100k to VBAT, 33k to GND) | 1 |
| Buzzer (through a transistor on the carrier) | 2 |

Also on the carrier: I2C (SDA 39, SCL 40) to every sensor plug and the pack header; pack pins 41, 42, 47; laser
sensor switch-off lines on GPIO 0 and 3. GPIO 0 and 3 are start-up pins: the carrier's pull-up resistors hold them
high so the board starts normally, and the firmware only ever pulls them low or lets go. The pins avoid the rest of
the ESP32-S3's start-up pins (45, 46), its USB pins (19, 20), the memory pins (35-37), the console port (43, 44)
and the RGB LED (38, 48).

## 2.6 First power-up: one check at a time

Do these in order. Each one checks something that could damage the next part if it were wrong.

| # | Do | Measure | Expected | If not |
|---:|---|---|---|---|
| 1 | No cells in, both switches off | resistance J3 VB+ to VB-, then J20 VIN to GND | each climbs above 1 kΩ within a few seconds (capacitors charging) | a short: find it before going on |
| 2 | Put the charged cells in both packs, both switches **off** | each cell; then P+ to P- on each protection board | 3.6-4.2 V each; 7.2-8.4 V across P+ and P- | cell backwards (check the holder marks) or flat; BMS wiring |
| 3 | ESP32 board **out** of its sockets, **control** switch on, motor switch off | the regulator's OUT+ to OUT- pads | turn the regulator's adjuster screw until it reads **5.2 V** (5.1-5.3 V) | no output: F4, the `CTRL` cable, the control switch |
| 4 | Control switch off, push the ESP32 board into its sockets, control switch on | ESP32 5V pin to GND | 4.8-4.9 V (5.2 V minus about 0.3-0.4 V across the diode); the board's power LED is on | board in the sockets the wrong way (USB must face the robot's left) |
| 5 | Same | ESP32 3V3 pin to GND | 3.2-3.4 V | board fault |
| 6 | Same | GPIO 1 to GND | control pack voltage x 0.248 (for example, 8.0 V reads 1.98 V) | divider fault on the carrier |
| 7 | **Motor** switch on too | J3 VB+ to VB- | the motor pack's voltage, within 0.1 V of its P+ to P- | no voltage: F1, the `SW` cable, the `BAT` plug |

Both switches off after step 7.

## 2.7 Load the firmware

1. USB data cable into the board's port marked **COM** (or UART), not the one marked USB. Some cables only charge
   and carry no data: if the PC sees no new port, try another cable.
2. Arduino IDE: install the SalboticsRobot library (its README), open File > Examples > SalboticsRobot >
   Dashboard and upload. PlatformIO, in this repo: `pio run -d firmware -e rover -t upload`, then
   `pio device monitor -d firmware -e rover`.
3. Expected on the screen (115200 baud), with both switches **off**:
   ```
   Salbotics robot, SalboticsRobot library 0.1.0. Type help.
   Motor pack monitor found (INA219 at 0x41, carrier socket U3).
   Control pack: no battery (USB power only) (0.xx V)
   ```
   The buzzer beeps once at start. FYP Pro: it also reports the IMU and the 3 laser sensors.
4. Type `help` and press Enter: the list of commands appears.
5. Switch the battery **on** (both switches with two packs, D-025). Expected: `Control pack: ok (8.xx V)` and
   `Motor pack: ok (8.xx V)`.
6. Type `status`: it starts `control 8.xx V (ok) | motors 8.xx V 0.0x A (ok)`. Compare each pack's volts with your
   multimeter across that pack's P+ and P-: they should agree within 0.2 V (Assumption: we measure the real error at
   CP-9). With the motor switch off, `motors` reads 0 V `(off (motor switch))` and every move is refused.

**Safety rule from now on: the robot sits on its stand (wheels off the table) whenever the battery is on and you
are not driving it.** The firmware never moves a motor by itself, but a wrong command can.

## 2.8 Test: is the base right?

| Check | Expected |
|---|---|
| Mass of the finished base, cells in | about 2.51 kg (CAD 2,508 g with both packs; 2.30 to 2.70 kg) |
| Deck flat and level | the 6 column bolts all tight; deck does not rock |
| Console, switches off | `Control pack: no battery (USB power only)`, `Motor pack: off (motor switch)` |
| Console, switches on | `Control pack: ok`, `Motor pack: ok`; `status` volts within 0.2 V of the multimeter on each pack |
| Encoder power | 3.2-3.4 V between the GND and 3V3 pins of each encoder plug J9-J12 |
| Every cable | its tag matches the name next to its plug |

## 2.9 Fault cards

| You see | Likely cause | Fix |
|---|---|---|
| Nothing on P+ / P- with charged cells | protection board in "sleep" after first connection | some boards wake only when a charger is touched to P+ / P- once (Assumption: depends on the board); check the B- / BM / B+ wiring |
| Fuse blows at switch-on | short on the battery bus, or `PWR-L` / `PWR-R` red and black swapped at an MDD3A | switch off, measure step 1 again, check every VB+ / VB- |
| Regulator output does not change when you turn the screw | wrong adjuster turned, or input missing | it is a multi-turn trimmer: up to 20 turns; check the fuse and the `SW` cable |
| ESP32 power LED off | board in its sockets the wrong way round or shifted by one pin | USB to the robot's left; every pin in a socket hole |
| MDD3A gets hot with the motors off | `SIG` cable turned round: the MDD3A's 5 V output is on ground | switch off at once; red tag on M1A |
| PC shows no port | charge-only cable, wrong USB port on the board, missing USB-serial driver | data cable, port marked COM, install the CH343/CP210x driver for your board |
| Console shows `no battery` with the switch on | fuse, switch, `SW` cable | measure GPIO 1 (step 6) and the regulator input |
| Battery reads far from the multimeter | divider fault on the carrier | measure GPIO 1 against the expected x 0.248 |
| Board resets when a motor starts | 5 V drops: regulator set too low | regulator to 5.2 V (step 3) |
| Encoder plug reads 5 V | wrong part on the carrier (assembly fault) | do not plug the encoders in: return the carrier for a check |

Next: [Chapter 3: Motor and encoder test](03_motor_encoder_test.md).
