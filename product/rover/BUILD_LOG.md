# Rover prototype build log (CP-9, D-021)

Fill this in while you build from the [manual](manual/README.md), then send it to Claude to record (CP-9).
Write what you **measured**, even when it is wrong: a wrong reading is how the manual gets fixed. Every
"Expected" is copied from the manual (or, in sections 4 and 8, from the sums named there) with its evidence label;
CP-9 turns the Assumptions into Bench-tested numbers. `base_station/tests/test_rover_manual.py` checks that this
sheet still matches the manual and the firmware.

Builder: ______  Date: ______  Firmware commit: ______  Forklift pack built: yes / no

## 1. Time per step

| Step | Manual's guess | Start | End | Minutes | What slowed you down |
|---|---|---|---|---:|---|
| Ch. 1 steps 1-3 (body) | 60 min | | | | |
| Ch. 2 steps 4-8 + cables (both packs, carrier) | 60 min | | | | |
| Ch. 2 power-up checks and firmware | (in the 60) | | | | |
| Ch. 3 tests and first drive | 45 min | | | | |
| Ch. 4 line follower pack (if built) | 90 min | | | | |
| Ch. 5 forklift pack (if built) | 150 min | | | | |

## 2. Chapter 1: chassis

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| Sits flat (paper under each wheel) | all 4 wheels grip the paper | | |
| Ground clearance, plate underside | 14 mm (lowest point: the bolt heads, 10 mm) | | |
| Track | 200 mm | | |
| Wheelbase | 150 mm | | |
| Wheels turn freely, same stiffness | smooth, the same stiffness on all 4 (gearbox drag), no clicks, no rubbing | | |
| Nothing loose (wiggle each bracket and wheel) | no movement at the feet; the wheel has no side play on the coupler | | |
| Mass, rolling chassis | about 1.45 kg (1.30 to 1.60 kg) | | |

## 3. Chapter 2: power-up (both packs, D-025)

Manual 2.6, in order. Both switches off after check 7.

| # | Measure | Expected | Measured | Pass? |
|---:|---|---|---|---|
| 1 | J3 VB+ to VB-, then J20 VIN to GND, no cells | each climbs above 1 kΩ within a few seconds (capacitors charging) | J3: ____ J20: ____ | |
| 2 | Each cell; P+ to P- on each protection board | 3.6-4.2 V each; 7.2-8.4 V across P+ and P- | motor: ____ ____ / ____; control: ____ ____ / ____ | |
| 3 | Regulator OUT+ to OUT-, ESP32 out, control switch only | turn the regulator's adjuster screw until it reads **5.2 V** (5.1-5.3 V) | | |
| 4 | ESP32 5V pin | 4.8-4.9 V (5.2 V minus about 0.3-0.4 V across the diode); the board's power LED is on | | |
| 5 | ESP32 3V3 pin | 3.2-3.4 V | | |
| 6 | GPIO 1 | control pack voltage x 0.248 (for example, 8.0 V reads 1.98 V) | pack ____ V, GPIO 1 ____ V | |
| 7 | J3 VB+ to VB-, motor switch on too | the motor pack's voltage, within 0.1 V of its P+ to P- | | |

Manual 2.7 and 2.8:

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| Console start: the motor pack monitor | `Motor pack monitor found (INA219 at 0x41, carrier socket U3).` | | |
| Console, switches off | `Control pack: no battery (USB power only)`, `Motor pack: off (motor switch)` | | |
| Console, switches on | `Control pack: ok`, `Motor pack: ok`; `status` volts within 0.2 V of the multimeter on each pack | control: ____ / ____; motor: ____ / ____ | |
| `status` with the motor switch off | `motors` reads 0 V `(off (motor switch))`; every move is refused | | |
| Encoder power | 3.2-3.4 V between the GND and 3V3 pins of each encoder plug J9-J12 | | |
| Mass of the finished base, cells in | about 2.51 kg (CAD 2,508 g with both packs; 2.30 to 2.70 kg) | | |
| Deck flat and level | the 6 column bolts all tight; deck does not rock | | |
| Every cable | its tag matches the name next to its plug | | |

Things the CAD could not know (write what you found):

| Assumption | What you found |
|---|---|
| Encoder wire colours and labels | |
| Motor face thread depth (did M3 x 8 bottom out?) | |
| Battery holder hole positions (both holders) | |
| Control switch in the left rear flange cut-out: fits, reachable? | |
| INA219 module header order (U3 expects VCC, GND, SCL, SDA, VIN-, VIN+; Assumption) | |
| INA219: 0.1 ohm shunt removed and A0 bridged before it went in U3? | |
| Regulator module U2 on its 4 pin legs: did the corner pads line up? | |
| Protection boards needed a wake-up (which one)? | |
| Bolt lengths in the 800-piece set (count of M3 x 8, x 10) | |
| USB and battery on together: any heat, resets, PC warnings? | |

## 4. Two packs and the motor pack monitor (D-025, new bench checks)

Do these after chapter 3's self-test passes, robot **on its stand** (wheels free). They set the one firmware number
the INA219 needs (`kMotorCurrentScale`, section 8) and check the sums behind D-025 (`sim/power_split.py`).

**Current by multimeter, without breaking a wire:** every motor amp flows through R11 (0.01 ohm, Design). Put the
multimeter on its 200 mV range across R11's two legs: amps = millivolts / 10 (for example 3.5 mV = 0.35 A). Type
`status` while the wheels are turning and compare its `A` figure.

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| Motors stopped: R11 mV and `status` amps | about 0 A (the drivers' idle draw) | mV ____, status ____ A | |
| `drive 60 0 5000` on the stand: R11 mV and `status` amps | the two agree within 5 % once the scale is set (Assumption: the module's gain error) | mV ____, status ____ A | |
| `drive 100 0 5000` on the stand: R11 mV and `status` amps | same | mV ____, status ____ A | |
| `drive -60 0 5000`: `status` amps | positive, about the same as forward (the pack only gives current) | | |
| Motor pack resistance: rest volts minus volts during `drive 100 0 5000`, divided by the amps | about 0.14 ohm (Assumption: 0.138 ohm, two cells, protection board, fuse, switch and leads summed in `sim/power_split.py`) | rest ____ V, driving ____ V, ____ A, R = ____ | |

**Control pack current:** loosen the J20 VIN screw, put the multimeter (A range) in series between the `CTRL` red
wire and J20, robot idle with the phone dashboard connected.

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| Control pack current, idle, Wi-Fi connected | about 0.16 A (Calculated 0.155 A average from the Assumption of 0.19 A at 5 V) | | |
| Highest reading seen (Wi-Fi sending, buzzer) | under 0.57 A (Calculated peak at the cut-off), well under F4's 1.1 A | | |

**Brown-out (why D-025 exists):** during the 15° ramp climb (section 6) and any wheel stall, download `log.csv`
from the phone dashboard (Data log card) and look at the `battery_v` (motor pack) and `control_v` columns.

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| Console during every hard start, stall and climb | no new start-up line (`Salbotics robot, SalboticsRobot library ...`): the ESP32 never restarts | | |
| Largest `control_v` dip while the motors start or stall | under 0.1 V (Calculated: 0.08 V at the controllers' peak; the motors no longer share the pack) | | |
| Largest `battery_v` dip at the same moment | about the motor pack resistance x the amps (write both) | | |
| Average `motor_a` over 10 min of normal driving (log.csv) | about 0.35 A (Calculated, base robot), which gives the 5.8 h motor pack run time | | |

## 5. Chapter 3: encoders and self-test

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| Hand turn, each wheel forward counts up, others stay 0 | fl / rl / fr / rr all up | | |
| `cal fl 10` saved value | about 1,496 counts per turn (Assumption). Any value from 200 to 20,000 is accepted; write down yours | | |
| `rr` after `zero` and 10 hand turns | `rr` count = 10 x your saved value, within 2 % | | |

Self-test (`test`): paste the full console output here (all 10 lines and the summary). The two battery lines are
now `motor pack at rest` and `motor pack under load`.

```
(paste)
```

## 6. First drive (compare with the CP-1 sizing)

| Command | Expected | Measured (3 tries) | Notes |
|---|---|---|---|
| `drive 50 0 2000` | moves forwards 0.45 to 0.75 m (Assumption until CP-9) | | sideways drift: |
| `drive -50 0 2000` | comes back about the same distance | | |
| `drive 100 0 2000` | CP-1: top speed about 0.49 m/s at 7.2 V, so about 0.9 m | | |
| `drive 0 50 2000` | turns on the spot, clockwise seen from above | | turns: |
| `drive 0 -50 2000` | turns on the spot, anticlockwise | | |
| Press Enter during a `drive 30 0 5000` | stops at once: `STOP: stop command` | | |
| `rc 40 0`, typed once | moves for 0.3 s, then `STOP: link lost (no rc command for 300 ms)` | | |
| 15° ramp, `drive 60 0 3000` (CP-1 worst case after the point turn) | climbs without stalling | | |
| Both packs after 10 min of driving (`status`) | each stays above 6.8 V (no `low` warning) | control ____ V, motor ____ V | |

## 7. Chapter 5: forklift pack (if built)

Steering (manual 5.6):

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| Start-up | `Forklift steering found` | | |
| `status`, robot standing | `bogie 0 deg` | | |
| `go 100` | drives 100 cm straight; the bogie stays at 0 deg; no crabbing sideways | | |
| `turn 90` | the bogie swings to -90 deg in about 0.75 s (120 deg/s, Assumption), then the robot pivots 90 deg left about the middle of its front axle | | |
| `square 50` | ends near where it started (odometry from the front wheels and the gyro) | | |
| A figure of eight from the phone dashboard | no rubber marks and no scuffing sound while the bogie swings | | |
| Unplug `I2C-SRV`, then `turn 30` | stops within 0.1 s of the bogie starting to move: `STOP: steering servo board not answering (J14): check the cable, then restart` | | |
| Unplug `I2C-SRV` while driving straight (`go 100`) | stops within about 0.3 s: the board is written at least every 0.2 s | | |
| Any stop | the bogie stays at its angle | | |

Weight on the rear wheels (manual 5.6, 300 g load on the lowered forks, bogie wheels on the scale): predicted
**about 1.35 kg** (Calculated, 13.27 N). Measured: ______ kg.

Lift and load (manual 5.6):

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| Limit loop by multimeter (5.3) | closed halfway, open at either switch (no firmware needed) | | |
| Push down on the raised forks with both switches off | they do not move: self-locking (no firmware needed) | | |
| `fhome` | the forks run down until the bottom switch opens, then just above it: `forks homed (0 mm ...)` | | |
| `fork 78` | the forks rise 78 mm in about 7.5 s at 6 V (Calculated: 10.4 mm/s); `status`: `fork 78 mm, loop closed` | stopwatch ____ s; ruler ____ mm | |
| `fork 78` with the 300 g load | the same time within about 10 %; the robot does not lean forward | ____ s | |
| `fork 0` | back down to home in about 7.5 s | ____ s | |
| Pull the GPIO47 wire off during `fork 78` | the lift stops, backs off for 2 s, then `Lift: the limit loop stays open: a switch wire is loose` and 3 beeps | | |
| Motor running against a jammed carriage | the lift stops after its time-out: `Lift: the lift ran 12 s without arriving ...` | | |
| Phone: **Take control**, **Home**, then **Carry** | the card shows `forks 20 mm`, `idle`, `loop closed`; the slider reads 20 mm | | |
| `fork 60` typed during `drive 30 0 3000` | `Lift waits: the robot is still moving ...`; the forks rise only once the robot has stopped | | |
| `go 50` with the forks at 60 mm | drives at half its usual speed: above 20 mm the top speed is 50 % | | |
| `go 50` towards the box, forks down | within 300 mm of the box the robot creeps at about 0.14 m/s (Assumption: check it) | | |
| `drive 40 0 1000` with the forks at 60 mm | the robot slows to a stop over about half a second at the end, not at once | | |
| `laser`, forks empty, then the box on the forks | the front reading drops to the box and stays short; after 0.5 s `status` says `load yes` | empty ____ mm, box ____ mm | |
| Drive up to the box with the forks down | the robot does not stop for it: with the forklift the front laser senses the load, and only the two 45 deg side lasers stop the robot (a thin post dead ahead between their beams is not seen) | | |

Things only the forklift build can tell (write what you found):

| Assumption | What you found |
|---|---|
| Lift direction: during `fhome` the forks went **down** first? (if they rose: lift motor wires swapped at the H-bridge, fault card 5.7) | |
| H-bridge on the ESP32's 20 kHz sigma-delta pulses: smooth, quiet, chip cool after 5 lifts? | |
| Motor pack amps while the lift moves (`status` during `fork 78`) minus amps standing; F2 (1.1 A) never tripped? | |
| Servo centre that made the bogie straight (`strim`), and whether the direction had to be flipped | |
| Coupler grub screw hex size (1.5 mm?) and the M3 x 8 screw count for the bearing and servo | |

## 7b. Chapter 6: forklift modes (if built)

Manual 6.7 (the Auto job with the default settings, the pallet 30 cm in front of the fork tips):

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| `status` after start-up | the line ends with `mode manual` | | |
| `fork 60` typed during `drive 30 0 3000` | `Lift waits: the robot is still moving ...`; the forks rise once the robot stops | | |
| Auto job, the defaults | `Job: job finished: box set down (step done, finished)`; the box about 40 cm to the left of where it was picked up | | |
| Auto job, obstacle during the carry | paused; carries on 3 s after it clears; the box still lands in the same place (within about 2 cm) | | |
| Auto job, obstacle left for 30 s | `Job: still blocked after 30 s: clear the way, then job resume ...`; it waits for **Resume** | | |
| Auto job, take the box away during the approach | `Job: no box found on the forks ...`, 3 beeps (FYP Pro) | | |
| Auto job, the driving phone's Wi-Fi switched off | a few seconds later `Job: the driving phone left: job resume carries on ...`; the robot stops and waits | | |
| `test` outside service mode | `Refused: type service first (robot on its stand).` | | |
| Phone during service mode | `Refused: service mode: phones may only watch and STOP.` | | |

Auto job timing (stopwatch, from Start job to `job finished`): ______ s. Where `load` turned to 1 in `log.csv`
(x, mm): ______. FYP experiments 7 and 8 measure the box slide and the drop accuracy.

## 7c. Chapter 7: off-road pack (if built)

Manual 7.6 (D-026: the 40 mm kerb at an angle is measured, not promised):

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| Rock the front axle by hand, switches off | it swings about 10 deg each way and stops on the stop bolts; nothing rubs, no cable pulls | | |
| Ground clearance | about 27 mm under the lowest bolt heads (Calculated, CAD) | | |
| Mass, finished, cells in | about 3.18 kg (Calculated, CAD; 3.0-3.4 kg) | | |
| One front wheel on a 15 mm block, paper under each rear wheel | all four wheels touch: both rear wheels grip the paper | | |
| `status` | the line ends with `chassis offroad` | | |
| `cal fl 10` | about 3,432 counts per wheel turn (Calculated) | | |
| `drive 100 0 2000` on a smooth floor | about 0.75 m (Calculated: 0.41 m/s for 2 s less the soft start) | | |
| `go 100` | drives 100 cm and stops on the mark (odometry with the 100 mm wheels) | | |
| A 20 mm board, straight on, `go 50 30` | climbs it with all four wheels (Calculated limit about 22 mm) | | |
| A 25 mm board, straight on | write it down: may not climb with normal grip (Calculated 22 mm; 27 mm with soft tread) | | |
| A 40 mm kerb at 30-45 deg, `go 50 30` | write it down: measured, not promised (D-026) | | |
| A 20 deg ramp, `go 80 40` up it (FYP Pro) | climbs; `tilt` chip about 20 deg, `Tilt warning: ...` | | |
| Tilt the robot by hand past 30 deg during `drive 20 0 3000` (on its stand) | `STOP: tilted ... rollover guard (stop at 30 deg)`, 3 beeps | | |
| Gravel or sand, `drive 60 0 3000` | `Wheel slip: ...` may appear: write which wheels | | |

How the deck cover was held on (the CAD has no fixing yet): ______. Highest board climbed straight on: ______ mm;
the 40 mm kerb at an angle: yes / no, at ______ deg. Stop-bolt tips below the deck: ______ mm.

## 7d. Chapter 7.8: keep moving (traction, stuck, tipped over)

Manual 7.8 (the stuck thresholds are Assumptions: note every false or missed `Stuck`):

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| `traction` | `Traction control on: a wheel spinning faster than its partner is slowed to the partner's speed.` | | |
| `traction off`, switch off and on, `traction` | still off (saved); `status` shows traction off. Then `traction on` | | |
| On the stand, `drive 40 0 3000`, slow the rear-left wheel with a gloved hand | the front-left wheel slows down with it; with `traction off` it keeps its speed | | |
| Robot touching a wall, `go 100` | after about 1 s `Stuck: the wheels get power but do not turn. Try 1 of 3: ...`; 3 tries, then `Stuck: help me (...)` and 3 beeps | | |
| A brick in front of the robot's left half, `go 100` | try 1 (aims left) hits it again, try 2 (aims right) passes: `Free again (try 2): carrying on.`, ends on its planned heading | | |
| Robot touching a wall, `drive 60 0 3000` | after about 1 s `Stuck: ...: wheels stopped. Drive another way (back off or turn).`, one beep, no backing off | | |
| FYP Pro: a 35 mm board under the belly, a wall within 1 m ahead, `go 50 30` | `Stuck: the wheels turn but the front laser shows no progress. Try 1 of 3: ...` | | |
| FYP Pro: robot still, lay it gently on its side | `STOP: Tipped over: set me back on my wheels`, 3 beeps; `go 20` gives `Refused: tipped over: ...` | | |
| Set it back on its wheels | after 2 s `Back on its wheels: moves allowed again.` | | |

False `Stuck` messages (where, which sign): ______. Missed (stuck, but no message for ______ s): ______.

## 8. Firmware numbers to send back

Each of these is a guess in the firmware until this build measures it. Write your value; CP-9 puts it into
`firmware/lib/rover_core/src/rover_config.h` (or tells you which console command already saved it).

| Number | Firmware default | How to get yours | Your value |
|---|---|---|---|
| Counts per wheel turn | 1,496 (Assumption) | `cal` saves it (section 5) | |
| `kMotorCurrentScale` | 1.0 (Assumption) | R11 amps / `status` amps at `drive 100 0 5000` (section 4) | |
| Motor pack resistance (sums only) | 0.138 ohm (Assumption) | section 4 | |
| `kLiftUpSign` | +1 (Assumption) | stays +1 if the forks went down during `fhome`, or after swapping the lift motor wires | |
| `kLiftMmPerS` | 10.4 mm/s (Calculated at 6 V) | 10.4 x (ruler height at `fork 78` / 78) (section 7) | |
| Off-road counts per wheel turn | 3,432 (Calculated, 1:78) | `cal` with `chassis offroad` (chapter 7) | |
| `kForkLoadMm` | 90 mm (Assumption) | halfway between the empty and the box `laser` front readings (section 7) | |
| `kServoCentreUs` | 1500 us (Assumption) | `strim` saves it; write the centre you used | |
| `kSteerServoSign` | +1 (Assumption) | `strim <centre> -1` if the bogie swung the wrong way | |

## 9. Manual fixes

Every place the manual was wrong, unclear or missing a step:

| Chapter / section | What happened | Suggested fix |
|---|---|---|
| | | |

## 10. Photos

Take one photo per step from the same angle as the manual's picture, plus the wiring before the deck goes on, the
carrier with both pack cables plugged, and (forklift) the lift wiring and the bogie from above. They replace the CAD
pictures in the manual later.
