# Chapter 2: Wiring and first power-up

**What you will have at the end:** a finished base with all boards fitted, the firmware loaded, and the console
showing the battery voltage.
**Time:** about 90 minutes (Assumption).
**Tools:** chapter 1 tools, a multimeter, wire strippers, a small flat screwdriver (screw terminals and the
regulator's adjuster), a soldering iron for the divider, a USB data cable.

## 2.1 Why the power path looks like this

Follow the energy from the cells to the motors, the way a fault current would travel:

```
2 x 18650 -> protection board -> 10 A fuse -> switch -> battery bus (VBAT, 7.2 V)
                                                         |-> motor driver #1 (left motors)
                                                         |-> motor driver #2 (right motors)
                                                         |-> 5 V regulator -> diode -> ESP32-S3 "5V" pin
                                                         |-> 100k / 33k divider -> GPIO 1 (battery voltage)
```

- **Protection board (BMS):** protects the *cells*. It cuts off if a cell is over-charged, drained below about
  2.5-3 V, or shorted. A drained lithium cell can be damaged for good.
- **Fuse:** protects the *wires*. If something shorts after the protection board, the fuse melts before the wires
  get hot. It is sized at 10 A: above the 8.2 A that flows if all 4 motors stall at once (Calculated, sizing CP-1),
  below what 18 AWG wire carries safely.
- **Switch:** cuts everything after it. Put it in the rear flange, where your hand finds it without reaching over
  the wheels.
- **5 V regulator:** the cells give 6.4-8.4 V, but the ESP32-S3 board wants 5 V. The LM2596 is a switching
  regulator: it wastes little power as heat.
- **Diode (1N5819):** when the USB cable is plugged in *and* the battery is on (you will do this for the
  self-test), two 5 V supplies meet at the board. The diode lets the regulator feed the board but stops the USB
  port from feeding back into the regulator. We have not confirmed whether the board blocks this itself
  (Assumption), so the diode makes it safe either way.
- **One ground point:** every GND wire goes back to the protection board's P- terminal. Motor current then never
  flows through the thin signal ground wires, which would make the encoder and battery readings jump.
- **Divider:** the ESP32-S3 can only measure up to about 3.1 V. 100k and 33k turn 8.4 V into
  8.4 x 33 / 133 = 2.08 V.
- **Encoders on 3.3 V:** the ESP32-S3's pins are damaged by 5 V. Powered from 3.3 V, the encoder outputs can never
  go above 3.3 V.

## 2.2 Step 4: power parts and motor drivers

![Step 4](img/step4_boards.png)

<!-- parts stage=4 -->
| Step 4 part | Qty |
|---|---:|
| Cytron MDD3A motor driver | 2 |
| 2 x 18650 holder | 1 |
| 2S protection board (BMS) | 1 |
| LM2596 5 V regulator | 1 |
| Rocker switch | 1 |
| M3 brass standoff 6 mm | 10 |
| M3 hex bolt x 8 mm | 12 |
| M3 hex nut | 12 |
| M3 flat washer | 22 |
| M3 spring washer | 22 |

1. **Motor drivers** (8 standoffs): push each standoff's stud down through the plate. Underneath: flat washer,
   spring washer, nut. Set the board on top, then bolt it down with flat washer, spring washer, M3 x 8 mm. The
   driver for the **left** motors is #1, the right is #2. Mark them with a pen.
2. **5 V regulator** (2 standoffs on two diagonal holes, same way). If its holes do not land on the 20 mm grid,
   use double-sided foam tape instead (Assumption: hole positions not checked yet).
3. **Battery holder** (2 bolts): bolt up from under the plate, with the nut inside the holder between the cells
   (Assumption: holder hole positions not checked yet).
4. **Protection board:** double-sided foam tape on the plate; tie its wires to a grid hole.
5. **Switch:** snaps into the 19 x 13 mm cut-out in the rear flange.

**Do not put cells in the holder yet.**

## 2.3 Wiring

Wire colours are a suggestion; the terminal names are printed on each board. Power wires 18 AWG, signal wires
24 AWG. Every screw terminal: strip 6 mm, twist, push in fully, tighten, tug the wire.

### Power (18 AWG)

| From | To |
|---|---|
| holder + and - | protection board B+ and B-; the middle tap to BM (see the protection board's label) |
| protection board P+ | fuse holder, then the switch |
| switch | battery bus + (VBAT) |
| protection board P- | ground point (all GND returns here) |
| VBAT and ground | MDD3A #1 VB+ and VB-; MDD3A #2 VB+ and VB- |
| VBAT and ground | LM2596 IN+ and IN- |
| LM2596 OUT+ | 1N5819 diode, striped end towards the ESP32; then the ESP32 **5V** pin. Fit it only in 2.5 step 4 |
| LM2596 OUT- | ESP32 GND |

### Motors

The 6 wires from each motor: 2 motor wires (often red and white) and 4 encoder wires: power, ground, A and B.
**Read the label on your motor's encoder board**; colours differ between sellers (Assumption).

| Motor | Motor wires to | Encoder A, B to ESP32 GPIO |
|---|---|---|
| front-left (FL) | MDD3A #1 M1A, M1B | 8, 9 |
| rear-left (RL) | MDD3A #1 M2A, M2B | 10, 11 |
| front-right (FR) | MDD3A #2 M1A, M1B | 12, 13 |
| rear-right (RR) | MDD3A #2 M2A, M2B | 14, 21 |

Every encoder's power wire goes to the ESP32 **3V3** pin, never 5V. Every encoder ground goes to ESP32 GND.

### Control signals (24 AWG)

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
| Buzzer + (buzzer - to GND) | 2 |

Each MDD3A's GND input pin also goes to an ESP32 GND, so both boards agree on what 0 V is. Leave any 5V pin on the
driver's input header unconnected.

The pins avoid the ESP32-S3's start-up pins (0, 3, 45, 46), its USB pins (19, 20), the memory pins (35-37), the
console port (43, 44) and the RGB LED (38, 48).

## 2.4 Step 5 and step 6: columns, deck and controller

Fit the deck **after** the wiring: once the deck is on, you can no longer reach the driver screw terminals easily.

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

Each column: stud down through the bottom plate, flat washer, spring washer and nut underneath. The deck sits on
the 6 columns; on top, flat washer, spring washer and an M3 x 8 mm bolt into each column. A 5 mm spanner holds the
standoff while you tighten. The bolt goes about 4.7 mm into the column's 6 mm thread (CAD check: at least 4 mm).

![Column joint, pulled apart](img/joint_column.png)

![Step 6](img/step6_controller.png)

<!-- parts stage=6 -->
| Step 6 part | Qty |
|---|---:|
| ESP32-S3-DevKitC-1 board | 1 |
| M3 brass standoff 6 mm | 2 |
| M3 hex bolt x 8 mm | 2 |
| M3 hex nut | 2 |
| M3 flat washer | 4 |
| M3 spring washer | 4 |

The DevKitC-1 board has no mounting holes (Assumption from the CAD), so the 2 standoffs hold a small carrier or
clamp the board's edge. Place it with its USB ports towards the **rear**, so the cable does not cross the pack holes
at the front. Run the signal wires up between the columns.

## 2.5 First power-up: one check at a time

Do these in order. Each one checks something that could damage the next part if it were wrong.

| # | Do | Measure | Expected | If not |
|---:|---|---|---|---|
| 1 | No cells in, switch off | resistance VBAT to ground | climbs above 1 kΩ within a few seconds (capacitors charging) | a short: find it before going on |
| 2 | Put the charged cells in, switch **off** | each cell; then P+ to P- | 3.6-4.2 V each; 7.2-8.4 V across P+ and P- | cell backwards (check the holder marks) or flat; BMS wiring |
| 3 | ESP32 5V wire **unplugged**, switch **on** | LM2596 OUT+ to OUT- | turn the regulator's adjuster screw until it reads **5.2 V** (5.1-5.3 V) | no output: fuse, switch or IN wiring |
| 4 | Switch off, connect the diode and the ESP32 5V wire, switch on | ESP32 5V pin to GND | 4.8-4.9 V (5.2 V minus about 0.3-0.4 V across the diode); the board's power LED is on | diode backwards (the stripe goes towards the ESP32) |
| 5 | Same | ESP32 3V3 pin to GND | 3.2-3.4 V | board fault |
| 6 | Same | GPIO 1 to GND | battery voltage x 0.248 (for example, 8.0 V reads 1.98 V) | divider resistors swapped or wrong value |

Switch off after step 6.

## 2.6 Load the firmware

1. USB data cable into the board's port marked **COM** (or UART), not the one marked USB. Some cables only charge
   and carry no data: if the PC sees no new port, try another cable.
2. On the PC, in this repo: `pio run -d firmware -e rover -t upload`, then
   `pio device monitor -d firmware -e rover`.
3. Expected on the screen, with the battery switch **off**:
   ```
   Salbotics rover base, firmware CP-7. Type help.
   Battery: no battery (USB power only) (0.xx V)
   ```
   The buzzer beeps once at start.
4. Type `help` and press Enter: the list of commands appears.
5. Switch the battery **on**. Expected: `Battery: ok (8.xx V)`.
6. Type `status`. Compare the battery volts with your multimeter across P+ and P-: they should agree within 0.2 V
   (Assumption: we measure the real error at CP-9).

**Safety rule from now on: the robot sits on its stand (wheels off the table) whenever the battery is on and you
are not driving it.** The firmware never moves a motor by itself, but a wrong command can.

## 2.7 Test: is the base right?

| Check | Expected |
|---|---|
| Mass of the finished base, cells in | about 2.29 kg (CAD 2,288 g; 2.10 to 2.45 kg) |
| Deck flat and level | the 6 column bolts all tight; deck does not rock |
| Console, switch off | `Battery: no battery (USB power only)` |
| Console, switch on | `Battery: ok`; `status` volts within 0.2 V of the multimeter |
| Encoder power | 3.2-3.4 V on each encoder's power wire at the motor |

## 2.8 Fault cards

| You see | Likely cause | Fix |
|---|---|---|
| Nothing on P+ / P- with charged cells | protection board in "sleep" after first connection | some boards wake only when a charger is touched to P+ / P- once (Assumption: depends on the board); check the B- / BM / B+ wiring |
| Fuse blows at switch-on | short on the battery bus, or a driver wired backwards (VB+ / VB-) | switch off, measure step 1 again, check every VB+ / VB- |
| Regulator output does not change when you turn the screw | wrong adjuster turned, or input missing | it is a multi-turn trimmer: up to 20 turns; check IN+ is at battery voltage |
| ESP32 power LED off | diode backwards, 5V and GND swapped | stripe towards the ESP32; check the pins |
| PC shows no port | charge-only cable, wrong USB port on the board, missing USB-serial driver | data cable, port marked COM, install the CH343/CP210x driver for your board |
| Console shows `no battery` with the switch on | fuse, switch, divider not connected to GPIO 1 | measure GPIO 1 (step 6) |
| Battery reads far from the multimeter | resistor values swapped (reads far too high or too low) | 100k from VBAT to GPIO 1, 33k from GPIO 1 to GND |
| Board resets when a motor starts | 5 V drops: thin or long ground wire, regulator set too low | ground back to P-; regulator to 5.2 V |
| Encoder wire reads 5 V | encoder powered from 5V by mistake | move it to 3V3 now, before the ESP32 pin is damaged |

Next: [Chapter 3: Motor and encoder test](03_motor_encoder_test.md).
