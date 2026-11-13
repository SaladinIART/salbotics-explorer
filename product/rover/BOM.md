# Rover base prototype: parts, power and wiring (CP-4, hardware updated CP-R3)

Parts list with sellers and prices: [`bom.csv`](bom.csv) (prices seen 9 Nov 2026 on Cytron, Shopee and Lazada).
Requirement from `sim/rover_sizing.py`: each motor at least **5.1 kg·cm stall** and **210 rpm no-load at 7.2 V**.
Update 2026-11-13 (CP-S3, D-024): the forklift now steers with a rear bogie and no longer scrubs in turns, so the
hardest case is the line follower's skid point turn: **4.42 kg·cm** (it was 5.97 for the skid-steer forklift). The
6 V 170 rpm motor below gives about 8.3 kg·cm, 1.9x.
Update 2026-11-14 (CP-B1, D-025): the second (control) pack adds 132 g, so the line follower's point turn now
needs **4.65 kg·cm**: the motor gives 1.8x.

## Budget (D-021 cap [removed] cash)

| Group | RM |
|---|---:|
| Motors (4 + 1 comparison), wheels, couplers | 184.88 |
| Controller, drivers, power parts, switch, fuse | 129.66 |
| Brass standoffs, M3 bolt/nut/washer set, wire, connectors, small parts | 114.19 |
| Cells and charger (prototype only) | 48.50 |
| Line follower pack: 4 IR modules + ADS1115 (CP-10) | 27.10 |
| Shipping (about 7 sellers) | 35.00 |
| Steel plate + deck + 4 L-brackets (+ sensor bracket, CP-10), 1 set (placeholder until the quotes) | 250.00 |
| **Total** | **789.33** |

Headroom [removed]: the steel set (with the sensor bracket) can cost up to about [removed] and the prototype still
fits the cap.
[removed] of the total is Assumption-priced (no live per-item price seen): mostly the steel placeholder, the
standoffs (budgeted at the listing's top price), wire and shipping.

Fasteners per joint, spares and the assembly order: [`HARDWARE.md`](HARDWARE.md) (CP-R3, generated from the CAD).

## Motor choice

No datasheet with torque figures was found for the JGA25-370 (9 Nov). The listing gives: 6/12/24 V windings,
16-1,360 rpm, 3 W, 93 g, 4 mm D-shaft, 100 mA no-load. Estimate, treating 3 W as the motor's peak output at its
rated voltage (Assumption): stall torque = 4 x power / no-load speed; voltage scales both.

| Variant | Stall at 7.2 V (kg·cm) | No-load at 7.2 V (rpm) | Against the need (5.1 kg·cm, 210 rpm) |
|---|---:|---:|---|
| 6 V 170 rpm | about 8.3 | 204 | Torque 1.6x; top speed 0.49 m/s instead of 0.5 (accepted) |
| 6 V 280 rpm | about 5.0 | 336 | Fast, but torque just under the need |
| 12 V 280 rpm | about 2.5 | 168 | Too weak and too slow at 7.2 V |

**Choice: 6 V 170 rpm**, plus one 6 V 280 rpm to compare on the bench at CP-9. A 6 V motor on 2S sees up to
8.4 V on a full battery, so the firmware (CP-7) caps the average motor voltage at 7.2 V using the measured battery
voltage. Stall torque and stall current are measured at CP-9 with the wheel, a lever and a kitchen scale; the sizing
is re-run then.

**Mounting:** the screw spacing and boss size were not confirmed from a datasheet, so the L-brackets have 6 mm
slots (screw spacing 17 ± 2.8 mm fits) and a 9 mm boss hole. The steel can be ordered before the motors arrive.

## Power path

```mermaid
flowchart LR
    C["2 x 18650 in holder<br/>7.2 V nominal, 8.4 V full"] --> BMS["2S protection board<br/>15 A"]
    BMS --> F["10 A blade fuse"]
    F --> SW["Rocker switch<br/>(rear wall)"]
    SW --> BUS["Battery bus VBAT"]
    BUS --> D1["MDD3A #1<br/>left motors"]
    BUS --> D2["MDD3A #2<br/>right motors"]
    BUS --> BUCK["LM2596 buck<br/>set to 5.2 V"]
    BUS --> DIV["100k / 33k divider<br/>to GPIO1"]
    BUS --> PACKV["Pack header VBAT<br/>(packs bring their own regulator)"]
    BUCK --> DIO["1N5819 diode<br/>(USB cannot back-feed)"]
    DIO --> ESP["ESP32-S3 DevKitC-1<br/>5V pin"]
    ESP --> V33["3.3 V to encoders<br/>(ESP32 pins are not 5 V tolerant)"]
```

- Cells are charged outside the robot in the USB charger. No charging circuit in the robot.
- One ground point at the protection board's P- terminal; motor drivers and logic return there separately.
- Encoders run on 3.3 V so their outputs are safe for the ESP32-S3.
- Battery bus at full charge 8.4 V: MDD3A (4-16 V) and LM2596 inputs are within range.
- Battery sense: 8.4 V x 33 / 133 = 2.08 V at GPIO1, inside the ADC range at 11 dB attenuation.

## Pin map (ESP32-S3-DevKitC-1 N16R8, proposed; CP-7 confirms)

Avoided: strapping pins 45, 46; USB 19, 20; octal PSRAM 35-37; UART0 43, 44; RGB LED 38 and 48. Strapping pins
0 and 3 are used only as open-drain laser-sensor XSHUT lines with pull-ups (D-023 CP-P3 amendment; carrier PCB:
`pcb/CARRIER.md`).

| Function | GPIO |
|---|---|
| Front-left motor (MDD3A #1 M1A, M1B) | 4, 5 |
| Rear-left motor (MDD3A #1 M2A, M2B) | 6, 7 |
| Front-right motor (MDD3A #2 M1A, M1B) | 15, 16 |
| Rear-right motor (MDD3A #2 M2A, M2B) | 17, 18 |
| Encoders FL A/B, RL A/B | 8, 9, 10, 11 |
| Encoders FR A/B, RR A/B | 12, 13, 14, 21 |
| Battery voltage (ADC1) | 1 |
| Buzzer | 2 |
| Pack bus I2C SDA, SCL | 39, 40 |
| Pack spare pins | 41, 42, 47 |
| Laser sensor XSHUT 1, 2 (FYP Pro; sensor 3 always on) | 0, 3 |

The ESP32-S3 has 4 hardware pulse counters with 2 channels each, so all 4 quadrature encoders can be counted in
hardware.

**Pack header** (top deck, one per robot): 5 V, 3.3 V, GND, SDA, SCL, GPIO 41, 42, 47, VBAT (fused).

## Checks before ordering (owner)

- Choose the 15 A option of the protection board and the 6 V 170 rpm motor variant.
- 18650 cells: rated continuous discharge at least 10 A (CP-1 peak 8.2 A if all motors stall).
- Rocker switch: DC rating at least 10 A, or use the big 4-pin version.
- Wheel hub hex size matches the brass coupler.
