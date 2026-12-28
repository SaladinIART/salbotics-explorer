# Rover 2A drive board (CP-R4)

Architecture of the 12 V drive board that sits under the ESP32-S3 brain on rover 2A (D-027). The pin map lives in
[`drive_board.json`](drive_board.json); the link frames, watchdog and current limit in
[`firmware/lib/rover_core/src/drive_link.h`](../../firmware/lib/rover_core/src/drive_link.h), which both ends compile,
so they cannot drift apart. Checked by `base_station/tests/test_drive_board.py` and the host tests in
`firmware/test/test_drive_link`. CP-R5 turns this into a PCB; CP-R8 writes its firmware.

## 1. Why a second board

Today's carrier counts 4 encoders (the ESP32-S3 has 4 hardware pulse counters) and drives 4 motors at 6 V. Rover 2A
has 6 wheel motors at 12 V with encoders, 4 steering servos, 2 knee actuators with position pots and 3 linkage angle
sensors. The brain keeps
what it is good at (Wi-Fi, the phone, the lasers and IMU, the modes, the Auto job, stuck recovery); the drive board
does the fast, wiring-heavy part (six speed loops, encoders, PWM, servos, angles). PLC view: the brain is the PLC,
the drive board a remote I/O and drive rack on a fieldbus.

```
 control pack 2S --> brain carrier (ESP32-S3, lasers, IMU, Wi-Fi) --5 V, GND, TX, RX--> drive board (RP2040)
                                                                                         |  6 encoders (PIO)
 motor pack 3S2P --20 A fuse--> 4 x MDD3A  <---------- 12 PWM lines (6 PWM slices) ------+
                 |               3 x 2 wheels, 1 x 2 knees                               |  I2C1:
                 +--> 6 V 5 A BEC  --> 4 steering servos <-- PCA9685 0x40 --------------+   PCA9685, INA219 0x41,
                                                                                             TCA9548A 0x71 -> 3 x AS5600
```

## 2. Pin map (RP2040, all 30 GPIO used)

| GPIO | Use |
|---|---|
| 0 | UART0 TX to the brain |
| 1 | UART0 RX from the brain |
| 2 | encoder A rear-left |
| 3 | encoder B rear-left |
| 4 | encoder A middle-left |
| 5 | encoder B middle-left |
| 6 | encoder A front-left |
| 7 | encoder B front-left |
| 8 | encoder A rear-right |
| 9 | encoder B rear-right |
| 10 | encoder A middle-right |
| 11 | encoder B middle-right |
| 12 | encoder A front-right |
| 13 | encoder B front-right |
| 14 | PWM A rear-left (MDD3A 1 M1A) |
| 15 | PWM B rear-left (MDD3A 1 M1B) |
| 16 | PWM A middle-left (MDD3A 1 M2A) |
| 17 | PWM B middle-left (MDD3A 1 M2B) |
| 18 | PWM A front-left (MDD3A 2 M1A) |
| 19 | PWM B front-left (MDD3A 2 M1B) |
| 20 | PWM A rear-right (MDD3A 2 M2A) |
| 21 | PWM B rear-right (MDD3A 2 M2B) |
| 22 | PWM A middle-right (MDD3A 3 M1A) |
| 23 | PWM B middle-right (MDD3A 3 M1B) |
| 24 | PWM A front-right (MDD3A 3 M2A) |
| 25 | PWM B front-right (MDD3A 3 M2B) |
| 26 | I2C1 SDA (servo board: servos, knees and heartbeat LED; angle mux; pack monitor) |
| 27 | I2C1 SCL |
| 28 | left knee pot wiper (ADC2, 10k / 100 nF filter; D-041) |
| 29 | right knee pot wiper (ADC3, 10k / 100 nF filter; D-041) |

Rules it keeps (checked by the test): UART0 on GPIO 0/1 and I2C1 on 26/27 are pins those blocks can use; each
encoder's A and B are consecutive pins for one PIO state machine (6 of the 8); each motor's two PWM inputs are the A and
B outputs of one PWM slice, at 20000 Hz (the MDD3A's limit is 20 kHz); the knee pots sit on GPIO 28 / 29, two of
the RP2040's four ADC pins (26-29). With all 30 pins used there is no spare: the knee motors, the servos and the
heartbeat LED run from the PCA9685 over I2C instead of GPIO (D-041: the home switch went, the pots took its pin and
the LED's).

## 3. I2C devices (bus 1, 400 kHz)

| Address | Part | Use |
|---|---|---|
| 0x40 | PCA9685 16-channel PWM | 4 steering servos (ch 0-3, 50 Hz), left knee on MDD3A 4 M1 (ch 4-5) and right knee on MDD3A 4 M2 (ch 6-7), on / off; heartbeat LED (ch 8) (D-041) |
| 0x41 | INA219 | motor pack voltage and current (A0 bridged, as the kit's carrier, D-025) |
| 0x71 | TCA9548A I2C mux | three AS5600 angle sensors share address 0x36: one per mux channel (0, 1, 2); A0 high because the PCA9685 answers its all-call address 0x70 after reset (CP-R5) |
| 0x36 | AS5600 x 3 (behind the mux) | differential bar, left bogie, right bogie |

## 4. Power tree

- **Motor pack:** 3S2P Li-ion 18650, 9.0-12.6 V: 4 x MDD3A through a 20 A fuse and a 0.002 ohm shunt (CP-R5: the 2P pack's 20 A limit; all six wheels at the 3 A limit draw 18 A), a 6 V 5 A BEC for the servos, through a 3 A PTC.
- **Servos:** 6 V 5 A BEC (off-board module) fed from the motor pack through a 3 A PTC (MG996R 4.8-6 V; 4 servos rarely stall together (Assumption); a wired-in BEC needs no measured footprint (CP-R5)).
- **Logic:** 5 V from the brain's carrier over the link cable (the control pack, D-025); 3.3 V regulator on the drive board for the RP2040, mux and sensors: the brain and the drive board stay alive when the motor pack is switched off or flat (D-025).
- **Encoders:** 5 V from the brain's supply; A / B through 10k / 15k dividers to 3.3 V logic (Pololu 37D encoder: Vcc 3.5-20 V, 10 mA, outputs swing 0 V to Vcc (Supplier-published, Pololu 4754, 16 Nov 2026)).
- **Ground:** one common ground between the packs, at the drive board (star point).

## 5. The link

UART at 460800 baud, 100 frames a second each way, over a 6-pin JST-XH: 5 V, GND, TX, RX, and 2 spare (future RS-485 pair).

Frame: `0xA5 0x5A`, type, length, payload (little-endian), CRC-16/CCITT-FALSE over type, length and payload.

| Type | Direction | Payload |
|---|---|---|
| Drive (1) | brain to board, 100 Hz | 6 wheel speed targets (0.1 rpm), 4 steering angles (0.01 deg), 2 knee targets (permille: 0 body down, 500 drive, 1000 up; 0xFFFF hold), flags (brake, servos limp, no motor check), a sequence number |
| Config (2) | brain to board, at start and on change | counts per wheel turn (4480: 64 CPR x 70:1), speed PI gains, motor current limit, servo centres, knee stroke time (6250 ms), the 3 angle sensors' rest readings, each knee pot's readings at fully down and fully up (`kpot`; the whole ADC range until calibrated), the wheel stall time (500 ms) |
| Status (0x81) | board to brain, 100 Hz | 6 encoder counts, 6 measured speeds, 6 estimated currents, 3 linkage angles, motor pack voltage and current, fault bits, the last sequence number, 2 knee positions (permille, from the pots), the wheel motors that do not pull (one bit each, `motor_check.h`) |

Both frames together use under a quarter of the line. The receiver is a byte-by-byte state machine: it checks the
type's length before collecting a payload and the CRC after; a broken frame is dropped and the bytes it had taken are
searched again for a sync, so a frame cut short cannot swallow the next one (host test).

Fault bits: kLinkLost (no Drive frame), kCurrentLimit (a motor held to its limit), kAngleSensor (an AS5600 did not
answer), kPackLow (motor pack under its cut-off), kKneeFault (a knee pot off its ends, or a knee stalled, ran the wrong
way or took too long: both knees stopped; a "hold" target acknowledges it), kWheelStall (a wheel driven but not
turning: that wheel stopped until its target is 0). CP-R8 (D-029) turned the old lift byte into the two knee targets.
CP-V2c (D-041): bit 2 (kKneeHome, the removed switch) is free, and kKneeEstimated is never set: the pots give the
position.

## 6. Safety

- Watchdog: no Drive frame for 100 ms -> wheel PWM to 0 (MDD3A brakes), knees off, servos hold; kLinkLost reported
- Current limit without sensors: each motor's voltage capped at I_max R + Ke w from the Pololu table (3 A, the MDD3A's continuous rating)
- Pack monitor (INA219): total current and voltage; under the cut-off -> kPackLow and the brain stops
- Reset state: RP2040 GPIO are inputs at reset; 10 k pull-downs on every PWM line keep the MDD3A inputs low (braked) until the firmware runs
- Knees (CP-V2c, D-041): each on its own channel, positioned from its pot; a pot reading off its calibrated ends (broken wire), under 1 % of travel the right way in 1 s (stalled, or wires swapped), or a move longer than 1.3 x the stroke time stops both knees with kKneeFault; a hold target clears it once the pot reads in range
- Wheel stall (CP-V2c, D-041): drive applied (2 V or more) but the wheel under 2 rpm for 0.5 s stops that wheel with kWheelStall until the brain asks it for 0

The **current limit** needs no sensor: a brushed motor's current is (V - Ke w) / R. From Pololu's 12 V table (5.5 A
stall, 0.2 A and 150 rpm no-load at the wheel), R = 2.18 ohm; the board caps each motor's voltage at 3 A x R + Ke w,
so a stalled wheel draws at most 3 A (the MDD3A's continuous rating, under its 5 A peak) although the motor itself
would stall at 5.5 A (CP-R3). Reversing hard at speed is caught the same way. The pack's INA219 watches the total.

The **knees** (CP-V2c, D-041) move only when the brain gives a target, so power-up never drops the body. Each knee is
read from the pot inside its actuator, so the board sees the knee itself, not a guess from time. Three checks stop
both knees, because one knee moving alone twists the body between the rockers:

| Check | Trips when | What it catches |
|---|---|---|
| Pot range | the reading is within 1 % of an ADC rail, or 2.5 % past a calibrated end, for 30 ms | the pot's 3.3 V or GND wire open, a short |
| Progress | driven for 1 s with under 1 % of travel the right way (a free knee does 16 %) | a jammed actuator, a dead motor channel, swapped motor or pot wires |
| Time | one move longer than 1.3 x the full stroke time | a knee far too slow (low pack, binding) |

Known gap: an open **wiper** wire is not seen by the range check (the board has no pull-down on the wiper, so the
100 nF holds the last reading); the progress check catches it within 1 s of the next move. A 1 M pull-down on each
wiper (when the board is routed) would make the range check catch it too, for under 1.1 % reading error.

A **wheel** that has 2 V or more but turns under 2 rpm for 0.5 s (Config) is switched off and raises kWheelStall;
it stays off until the brain asks it for 0. The other wheels carry on: the brain decides what to do.

## 7. What CP-R5 and CP-R8 take from here

- CP-R5 (PCB, done: `pcb/DRIVE.md`, `pcb/DRIVE_LAYOUT.md`): this pin map on a bare RP2040 (bare RP2040 (QFN-56) with W25Q16 flash, 12 MHz crystal, AP2112K 3.3 V, JLCPCB assembly (owner, CP-R5): a Pico brings out only 26 of the 30 GPIO),
  the I2C parts on the board, pull-downs on the 12 PWM lines, connectors for 6 encoder motors, 4 MDD3A, 4 servos, the
  6 V BEC, the lift switch and the link (D-041: the switch gives way to the two knee pots). CP-R5 moved the mux to 0x71 and the fuse to 20 A.
- CP-R8 (firmware): PIO quadrature counting, six speed PI loops at 100 Hz, `limit_volts` on every motor, the watchdog,
  the Status frame.
- The brain (CP-R9) sends Drive and Config and watches Status with its own watchdog (all_stop on a lost link).

## 8. Firmware (CP-R8)

[`firmware/drive_board/`](../../firmware/drive_board/README.md) on the plain pico-sdk (BSD-3; the Arduino cores for the
RP2040 are LGPL). The decisions are in the host-tested core
[`drive_core.h`](../../firmware/lib/rover_core/src/drive_core.h); `main.cpp` only moves numbers to and from the pins.

- **Encoders:** an own PIO program (`quad4.pio`, assembled by hand in `quad4.pio.h`): x4 counting from a 16-entry jump
  table, one state machine per wheel (3 on PIO0, 3 on PIO1); it pushes the count every pass. Checked on a small
  interpreter of the PIO instructions (`test_drive_quad`).
- **Speed loops (100 Hz):** feed-forward from the motor's back-EMF constant plus a PI (Simulated gains 0.2 V/rpm and
  2.0 V/rpm.s, CP-V11b, until the bench tunes them; the brain can send others in Config), anti-windup, then `limit_volts` (3 A),
  then duty = volts / pack volts. Zero target and nearly stopped: both MDD3A inputs low (brake). The right-side
  motors are mirrored: their counts and duties are negated in `main.cpp` (check on the bench).
- **Servos:** 1500 us centre (Config trim) + 11.1 us per deg (Assumption), clamped to +/-60 deg; no pulse until the
  first Drive frame and when the brain asks for limp; held where they were when the link is lost.
- **Knees (CP-V2c, D-041, rev 2 board):** left on MDD3A 4 M1 (PCA9685 channels 4-5), right on M2 (6-7), on / off.
  Each pot is read on the ADC (GPIO 28 / 29, four samples averaged) and scaled between its calibrated ends to
  permille. A knee starts when its target is over 2 % away and stops within 0.5 %; a knee pushed off its target is
  brought back. The stops are in section 6. **Calibration** (`kpot`, saved on the brain): `kpot reset`, then
  `knee down` (each actuator runs to its end and the progress check stops it), `kpot down`, `knee hold`, `knee up`,
  `kpot up`, `knee hold`. The pot must read higher as the knee extends.
- **Heartbeat:** the LED on PCA9685 LED8 (D-041) blinks at 1 Hz when all is well and 5 Hz with any fault; it stops if
  the board or its I2C bus hangs.
- **Wheel stall:** see section 6.
- **Watchdog:** no Drive frame for 100 ms: wheels braked, knees stopped, servos held, kLinkLost.
- **Build:** `python firmware/tools/build_drive_board.py` (CMake, Ninja, arm-none-eabi GCC; no pico host tools),
  writes the .elf, .bin and a .uf2 (about 20 kB since CP-V2c). Flash: hold BOOTSEL, press RESET, copy the .uf2.

