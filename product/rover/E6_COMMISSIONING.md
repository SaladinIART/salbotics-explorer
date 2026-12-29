# Explorer 6: first-time calibration and tuning (CP-V4, CP-V8c)

Every sensor and actuator is commissioned once, in this order, before the robot trusts it. Each flowchart gives the
tools, the pass limits (the bench step it comes from, where one exists in `BENCH_2A_STAGES.md`), where the value is
saved and how the firmware reads it. Every failure ends on a commissioning fault card (C1 to C17, at the end).

Written from the firmware on 2026-12-05 (CP-V4) and redrawn on 2026-12-06 to the CP-V8c firmware, which closed all
seven gaps (section 9): every step here can now be run with the firmware as drawn. Nothing here has been run on
hardware: Explorer 6 is not built.

## 0. Where the values live

The brain (ESP32-S3) keeps every six-wheel setting in one block, `r2cfg`, in its flash (ESP32 `Preferences`,
namespace `rover`). At start-up, and each time a setting changes, it sends the block to the drive board as a Config
frame (`firmware/lib/rover_core/src/drive_link.h`, `struct Config`). The drive board keeps nothing of its own: a
drive board swapped for a spare gets the same settings at the next start-up.

| Value | Config field | Default (label) | Set by | Read by |
|---|---|---|---|---|
| Encoder counts a wheel turn | `counts_per_rev` | 4480 (Supplier-published: 64 CPR x 70:1) | `cal <wheel> <turns>` after `zero` (1000 to 20000) | `drive_core.h` `Board::step`, rpm from counts |
| Speed-loop gains | `kp_x1000`, `ki_x1000` | 0 = built-in 0.2 V/rpm, 2.0 V/rpm.s (Simulated, CP-V11b) | `bpid <kp> <ki>` | `drive_core.h` `SpeedLoop::step` |
| Corner servo centres | `servo_us_centre[4]` | 1500 us each (Design) | `ctrim <corner> <us>`, 1300 to 1700 | `drive_core.h` `servo_us()` |
| Servo scale | `servo_us_per_deg_x100[4]` | 0 = built-in 11.1 us/deg (Assumption) | `cscale <corner> <us/deg>`, 8 to 14 | `drive_core.h` `servo_us()` |
| Linkage angle zeros | `angle_zero_raw[3]` | 2048 raw (Design) | `azero` | `drive_core.h` `angle_cdeg()` |
| Linkage angle directions | `angle_reversed` (bits) | 0 = all as fitted (Design) | `asign <bar\|left\|right> <normal\|reversed>` | `drive_core.h` `angle_cdeg()` |
| Motor pack current offset | `pack_ma_offset` | 0 mA (Design) | `izero`, nothing running, within 0.2 A | `drive_core.h` `Board::status()` |
| Knee stroke time | `knee_stroke_ms` | 6250 ms (Supplier-published: 50 mm at 8 mm/s) | `kstroke <ms>` | `drive_core.h` `Knee::step`, stall timer |
| Knee pot ends | `knee_pot_lo[2]`, `knee_pot_hi[2]` | 0 and 4095 = not calibrated (Design) | `kpot down`, `kpot up`, `kpot reset` | `drive_core.h` `Knee::step`; brain `pot_calibrated()` |
| Wheel stall time | `wheel_stall_ms` | 500 ms (Owner) | the surface setup (`setup`, not saved) | `drive_core.h` wheel stall stop |
| Gyro bias | not saved | learned at rest, every start | automatic | `rover_odom.h` `GyroBias::update` |
| Tilt "level" | brain flash `r2level` (not in Config) | none saved: the first 0.5 s at rest after start-up | `level` on a flat floor; checked at each start-up | brain tilt guard, `rover_chassis.h` `TiltGuard` |

To see them all: `ctrim` with no arguments prints corner centres, knee stroke, angle zeros, pot ends and speed gains;
`cscale` prints the servo scales and the angle directions; `status` shows the counts a turn.

A brain updated from a firmware before CP-V8c finds its saved block the wrong length (Config grew from 34 to 46
bytes). It says so at start-up, does not use the old block and sends the defaults: commission again from section 2.

## 1. Order

```mermaid
flowchart LR
  A["Bench stages 1-5 passed<br/>(BENCH_2A_STAGES.md)"] --> B["2. Encoders"]
  B --> C["3. Current sensor zero"]
  C --> D["4. Steering servos"]
  D --> E["5. Angle sensors"]
  E --> F["6. Knee pots and stroke"]
  F --> G["7. IMU at rest"]
  G --> L["11. Front lasers"]
  L --> H["8. Speed loop, one wheel"]
  H --> I["Stage 7 and 8:<br/>whole robot"]
```

Since CP-V8a the settings above change only in service mode, so every chart here starts with `service`. It works
before the start-up gate passes, so a bench without the IMU can still be commissioned. Motor moves also need `reset`
once the motor power is on: after every power-up, and after the e-stop. A failed self-test refuses motion outside
Service until a later test passes.

Why this order: encoders first, because the speed loop, the stall stop and the self-test all read them. The current
zero before any motor runs under load, because the current limit trusts it. Steering and angles before the knees, because a
knee move with a corner askew loads the steering. The speed loop last, because it needs good counts and a good
current reading.

## 2. Encoder direction and counts a turn

Tools: USB cable, a chalk mark on the tyre. Wheels off the ground. Bench steps S2.2, S2.3; self-test `test` (S7.2).

```mermaid
flowchart TD
  S(["Start: one motor on the drive board, 12 V, 3.5 A limit"]) --> A["zero, turn the wheel forward by hand,<br/>status: its count since zero"]
  A --> B{"Counts go up?"}
  B -- no --> C1["Card C1: encoder A/B swapped"]
  B -- yes --> M["motor rl 20 (left side, 20 %)"]
  M --> D{"Wheel turns forward?"}
  D -- no --> C2["Card C2: motor leads swapped"]
  D -- yes --> Z["Chalk mark up; zero;<br/>10 turns by hand; status"]
  Z --> E{"Count since zero / 10<br/>within 2 % of 4480?<br/>4390 to 4570"}
  E -- no --> F{"Gearbox other than 70:1?"}
  F -- no --> C3["Card C3: counts a turn wrong"]
  E -- yes --> H
  F -- yes --> G["cal ml 10 (that wheel, 10 turns):<br/>counts_per_rev saved and sent"]
  H["Next motor. All six done:<br/>assemble, service, test"]
  G --> H
  H --> T{"Self-test: every wheel<br/>forward and back, right rpm,<br/>no other wheel moved?"}
  T -- no --> C4["Card C4: plug in the wrong wheel's socket"]
  T -- yes --> P(["Pass: S2.2, S2.3, S7.2 recorded"])
```

- Pass: counts within 2 % of 4480 (Supplier-published), direction forward for a positive command.
- `status` prints a `six-wheel counts since zero` line: each wheel's own drive-board count (rl ml fl rr mr fr),
  less what it was at the last `zero`.
- Saved: `counts_per_rev` by `cal <wheel> <turns>`, one value for all six (same gearbox), sent at once. `cal`
  refuses a count outside 1000 to 20000 a turn and saves nothing. Read by the drive board each 10 ms scan.
- Why the encoder before the motor: the encoder is the measurement. Fix the measurement first, then the actuator;
  swap both and the loop still "agrees" but every wheel runs backwards.

## 3. Current sensor zero (drive board INA219)

Tools: clamp meter, a 1 A load (a 12 ohm 20 W resistor at 12 V), bench supply. Bench step S5.4.

```mermaid
flowchart TD
  S(["Start: drive board on 12 V, no motor running"]) --> A["status: read pack current"]
  A --> B{"Under 0.2 A<br/>with nothing running?"}
  B -- no --> C5["Card C5: current reads with no load"]
  B -- yes --> IZ["izero: the offset saved and sent"]
  IZ --> B2{"status: under 0.05 A now?"}
  B2 -- no --> C5
  B2 -- yes --> L["1 A load across the pack lead,<br/>clamp meter on it"]
  L --> D{"status within 0.1 A<br/>of the clamp meter?"}
  D -- no --> C6["Card C6: current scale wrong"]
  D -- yes --> P(["Pass: S5.4 recorded, difference written down"])
```

- Pass: under 0.05 A at rest (Assumption: the INA219 offset is under 10 counts of 5 mA on the 2 mohm shunt);
  within 0.1 A at 1 A (Design, S5.4).
- Saved: `pack_ma_offset` by `izero` (wheels still, knees on hold), subtracted by the drive board before the reading
  goes out. `izero` refuses over 0.2 A (Design): that is a load, not an offset. The shunt value (2 mohm,
  `kShuntOhm` in `firmware/drive_board/main.cpp`) is built in. The motor current limit uses the estimate from the
  motor model, not this reading; the reading feeds the pack monitor.

## 4. Steering servos: centre and scale

Tools: angle gauge on the horn (bench) or a straightedge along the wheels (in the robot). Bench steps S3.2, S3.3, S7.4.

```mermaid
flowchart TD
  S(["Start: servo on the 6 V BEC, bench S3.1 passed"]) --> A["vel 0.01 0: wheels straight ahead"]
  A --> B{"Corner wheel parallel to<br/>the middle wheel, within 1 deg?"}
  B -- no --> T["ctrim fl 1520 (example): move the centre<br/>in 10 us steps, 1300 to 1700"]
  T --> R{"Inside 1300-1700?"}
  R -- no --> C7["Card C7: clamp set with the wheel not straight"]
  R -- yes --> B
  B -- yes --> V["This corner's two end commands<br/>(table below): gauge reads each way"]
  V --> D{"Front about 60 and 46 deg, rear about<br/>57 and 43 deg, no buzzing at the end?"}
  D -- no --> C8["Card C8: servo short of travel or buzzing"]
  D -- yes --> K["Scale = pulse change / angle turned<br/>front 1179 us, rear 1105 us"]
  K --> E{"Within 10 % of<br/>11.1 us/deg?<br/>10.0 to 12.2"}
  E -- no --> G["Card C9: scale off; record it"]
  E -- yes --> CS["cscale fl 11.4 (example):<br/>this corner's scale saved and sent"]
  G --> CS
  CS --> N["Next corner"]
  N --> P(["Pass: four centres saved, S3.2, S3.3, S7.4 recorded"])
```

- Pass: parallel within 1 deg (Assumption); the two ends in the table, within 10 % (Owner, D-047); scale
  within 10 % (S3.3). The +/-60 deg steering limit itself is unchanged (Owner, D-028).
- Wheels in the air. Type each command once: the corners stay where they stopped. `vel 0 0.01` is a turn on the spot
  (46 deg front, 43 deg rear), not straight ahead: never trim there.
- The two ends of each corner (Simulated, 2026-12-25; + = toward the left). No command swings one corner 60 deg both
  ways, because the far end is only reached on the inside of a turn:

  | Corner | Far end | Other end: `vel 0 0.01` | Whole swing | Pulse change |
  |---|---|---|---|---|
  | `fl` | `drive 20 -60 2000`: +60 deg | -46 deg | 106 deg | 1179 us |
  | `fr` | `drive 20 60 2000`: -60 deg | +46 deg | 106 deg | 1179 us |
  | `rl` | `drive 20 -60 2000`: -57 deg | +43 deg | 99.5 deg | 1105 us |
  | `rr` | `drive 20 60 2000`: +57 deg | -43 deg | 99.5 deg | 1105 us |

- Scale: divide the pulse change by the whole swing you measured. Example: a front corner that swings 103 deg has a
  scale of 1179 / 103 = 11.4 us/deg. The pulse change is the same after `ctrim`, but only while `cscale` is still the
  built-in 11.1: measure before you change it.
- Saved: `servo_us_centre[corner]` by `ctrim` and `servo_us_per_deg_x100[corner]` by `cscale` (8 to 14 us/deg),
  into `r2cfg`, sent at once. A corner never set keeps the built-in 11.1 us/deg.
- Why trim before the angle zeros: the corner angle sets the wheel track; an askew wheel scrubs and pushes the bogie
  off its rest angle.

## 5. Linkage angle sensors: zero and direction

Tools: a flat floor (a spirit level on the deck reads under 0.5 deg both ways), feeler gauge, a 20 mm block. Bench
steps S5.1 to S5.3.

```mermaid
flowchart TD
  S(["Start: robot assembled, knees at drive height"]) --> A["status: three angles answer"]
  A --> B{"All three answer?"}
  B -- no --> C10["Card C10: angle sensor silent"]
  B -- yes --> F["Robot on the flat floor, deck level<br/>within 0.5 deg"]
  F --> Z["azero"]
  Z --> D{"All three read<br/>0 +/- 0.3 deg after?"}
  D -- no --> C11["Card C11: angle will not zero"]
  D -- yes --> L["20 mm block under the LEFT front wheel"]
  L --> E{"Left bogie angle reads<br/>NEGATIVE? (right-hand rule:<br/>front wheel up = negative)"}
  E -- no --> G["Card C12: asign left reversed,<br/>then azero again"]
  G --> E
  E -- yes --> R["Same on the right; then the<br/>differential bar: left up, right down"]
  R --> P(["Pass: zeros saved, direction recorded"])
```

- Pass: answers (S5.1); 90 deg on the gauge reads 88 to 92 (S5.2, done on the bench); magnet gap 0.5 to 1.5 mm
  (S5.3); 0 +/- 0.3 deg after `azero` (Assumption: about 3 counts of the AS5600's 4096).
- Saved: `angle_zero_raw[k]` by `azero` (`rover2.h` `zero_here()`) and the direction bits by `asign`, into
  `r2cfg`. A reversed sensor's reading is negated on the drive board, so the brain and the robot description see
  one convention whichever way a sensor board was fitted.
- Sign convention (D-045): the right-hand rule on x forward, y left, z up (ROS REP-103). A bogie's front wheel going
  up reads negative; the differential bar's left side going up reads positive. The CP-V9 robot description uses the
  same.

## 6. Knee pots and stroke

Tools: stopwatch, rule. Bench steps S4.1 to S4.3, S7.5; manual section 2.3 (`kpot`).

```mermaid
flowchart TD
  S(["Start: knees wired, J29 and J30 in, 12 V, 2 A limit"]) --> A["kpot: shows the ends,<br/>'NOT calibrated' at first"]
  A --> K["kstroke 6250 if not set;<br/>the stall timer is 1.3 x this"]
  K --> D["knee down until both stop at the end"]
  D --> E{"Stopped by the end,<br/>not by a fault?"}
  E -- no --> C13["Card C13: knee fault while calibrating"]
  E -- yes --> KD["kpot down"]
  KD --> U["knee up until both stop"]
  U --> E2{"Stopped by the end?"}
  E2 -- no --> C13
  E2 -- yes --> KU["kpot up"]
  KU --> Q{"Both knees: ends 1000 raw<br/>or more apart, rising<br/>as the knee extends?"}
  Q -- no --> C14["Card C14: pot ends rejected"]
  Q -- yes --> T["Time a full stroke with the stopwatch"]
  T --> V{"Within 15 % of 6.25 s?"}
  V -- no --> W["kstroke measured ms"]
  W --> M
  V -- yes --> M["knee drive, knee up, knee down"]
  M --> X{"Each knee within 1 %<br/>of its target?"}
  X -- no --> C13
  X -- yes --> Y["Pull J29 during a move"]
  Y --> Z{"Both knees stop,<br/>kKneeFault shown?"}
  Z -- no --> C13
  Z -- yes --> P(["Pass: S4.2, S4.3, S7.5 recorded"])
```

- Pass: 1000 raw or more between the ends (Design, `kPotMinSpanRaw`); stroke 6.25 s within 15 % (S4.2); 50 mm
  within 1 mm (S4.3); within 1 % of target (S7.5).
- Saved: `knee_pot_lo/hi[k]` by `kpot down|up` (`rover2.h` `pot_raw_here()`), `knee_stroke_ms` by `kstroke`.
- Read: the drive board's `Knee::step` turns the pot reading into per-mille of stroke and holds the knee within
  20 per mille; it faults on a pot within 40 raw of a rail, under 10 per mille of progress in 1 s, or 1.3 x the stroke.

## 7. IMU at rest

Tools: a flat floor, a watch. Bench steps S5.8, S5.9 and S7.7 check its direction first; the limits here are Assumptions.

```mermaid
flowchart TD
  S(["Start: robot on the flat floor, power on, hands off"]) --> W["Wait 30 s: the gyro bias<br/>settles after 0.5 s at rest"]
  W --> A["pose, note the heading;<br/>wait 60 s; pose again"]
  A --> B{"Heading moved<br/>under 1 deg in 60 s?"}
  B -- no --> C15["Card C15: gyro drifts at rest"]
  B -- yes --> T["status: tilt reading"]
  T --> D{"Tilt under 1 deg?"}
  D -- no --> C16["Card C16: tilt not level at start"]
  D -- yes --> LV["service, level: hands off for 0.5 s;<br/>'Level saved'"]
  LV --> L["Restart with the robot on a<br/>10 deg ramp; read the tilt"]
  L --> E{"Tilt reads about 10 deg,<br/>start-up says '10 deg off<br/>the saved level'?"}
  E -- no --> G["Card C16: level taken off the flat;<br/>level again on the flat"]
  E -- yes --> P(["Pass: drift and tilt recorded"])
```

- Pass: under 1 deg a minute of heading drift at rest (Assumption); under 1 deg tilt on the flat (Assumption).
- Saved: the level by `level` (0.5 s of gravity, robot still) in the brain's flash as `r2level`. The gyro bias is
  still learned each start-up (`rover_odom.h` `GyroBias`: after 0.5 s still, a slow average).
- At start-up the saved level is used at once, so a start on a slope reads the slope (the 30 deg stop stays at 30).
  The first 0.5 s at rest is then checked against it: more than 5 deg off (Design) prints and shows on the phone
  "deg off the saved level": either the robot is on a slope (the tilt is right) or the IMU moved (level again).
- No level saved: as before, the first 0.5 s at rest is taken as level, and start-up says so. That is the old risk:
  started on a 20 deg ramp, the 30 deg stop would act only at 50 deg, past the 45.5 deg tip angle (Calculated,
  `sim/offroad_check.py`). Save a level once, on the flat.

## 8. Speed loop, one wheel (step test, then gains)

Tools: one motor and its MDD3A on the drive board (bench stage 2), wheel off the ground, USB cable, a spreadsheet.
Bench step S2.6 must have passed (the current limit works).

```mermaid
flowchart TD
  S(["Start: encoder chart passed, wheel free, 12 V"]) --> Z["bpid 0.2 0: P only, built-in kp"]
  Z --> A["bstep ml 60: step 0 to 60 rpm for 3 s,<br/>CSV of the board's rpm and volts at 100 Hz"]
  A --> B{"Oscillates?"}
  B -- yes --> H["Halve kp"] --> A
  B -- no --> R{"Rise to 54 rpm under 0.3 s?"}
  R -- no --> U["kp x 1.5, up to 1.0"] --> A
  R -- yes --> I["Add ki: start at 10 x kp"]
  I --> J["Step again"]
  J --> E{"Overshoot under 10 %,<br/>error under 2 rpm by 0.5 s,<br/>no limit cycle?"}
  E -- overshoot --> D["ki x 0.7"] --> J
  E -- slow --> F["ki x 1.5, up to 10"] --> J
  E -- yes --> L["Same gains: bstep ml 75 (top speed, from rest)<br/>and bstep ml -60 3000 60"]
  L --> M{"Still passes,<br/>volts not pinned at 12 V<br/>for more than 0.2 s?"}
  M -- no --> C17["Card C17: loop will not tune"]
  M -- yes --> P(["bpid kp ki saved;<br/>gains and plots in the bench results"])
```

- Pass (checked on the simulator, CP-V11b, `E6_SIL_CHECKS.md`): 90 % of the step in under 0.3 s, overshoot under
  10 %, steady error under 2 rpm after 0.5 s, no sustained oscillation. Range: kp 0 to 1 V/rpm, ki 0 to 10 V/rpm.s
  (the `bpid` limits). Run through the real firmware on a simulated wheel, this chart stops at once on the built-in
  0.2 / 2.0 (Simulated): 60 rpm in 0.11 s, 2 % over; 75 rpm in 0.13 s; -60 from 60 in 0.15 s. The passing region is
  wide around it (kp 0.2 to 1, ki 0 to 5). The old 0.05 / 0.5 passed but sat on the edge (ki 1.0 already overshot).
- The recheck is at 75 rpm, the 0.50 m/s top speed (73.5 rpm). The old 170 rpm recheck could never pass: the motor's
  no-load speed is 150 rpm at 12 V, so the volts sit at the supply. A small step from speed (60 to 75) overshoots about
  4 rpm at any gain; driving is ramped, so judge the steps from rest.
- Saved: `kp_x1000`, `ki_x1000` by `bpid`, into `r2cfg`; the drive board's `SpeedLoop::step` adds them to its
  motor-model feed-forward, with anti-windup at the volts limit.
- Why one wheel on the bench, not the robot: one wheel with no load is the cleanest plant. The gains carry over
  because the feed-forward (the motor model) does most of the work and the PI only trims the error; stage 8 checks
  them again under the robot's weight.
- `bstep <wheel> <rpm> [ms] [from]` (service, after `reset`): that wheel only, the others at 0, corners straight,
  knees on hold. With `from`, 1 s at that speed first, then the step. One CSV row per Status frame (100 Hz):
  `t_ms,target_rpm,rpm,volts,current_a`. The volts are the ones the board applied, rebuilt from its model current
  (V = I R + Ke rpm; exact while the motor model holds). Copy the rows into the spreadsheet. Enter on an empty line, `stop`, or a
  lost link ends it.

## 9. Firmware gaps found (for CP-V8)

| Gap | What is missing | Effect today | Proposed fix |
|---|---|---|---|
| G1 | No command sets `counts_per_rev` on the six-wheel; `cal` saves the brain's four-wheel value, which Explorer 6 does not use for the drive board | A gearbox other than 70:1 needs a rebuild | `cal` on six-wheel writes `r2cfg.counts_per_rev` (one value, 1000 to 20000) |
| G2 | No one-wheel speed step on the drive board with its own rpm and volts logged | Section 8 cannot run as drawn | `bstep <wheel> <rpm> [ms]`: one wheel, CSV of Status rpm and applied volts at 100 Hz |
| G3 | Servo scale is one built-in constant | A servo off by over 10 % needs a rebuild, and is wrong for all four | `servo_us_per_deg` per corner in Config, set by `cscale` |
| G4 | No sign setting for the three linkage angles; no written sign convention | A sensor fitted the other way reads backwards | owner picks the convention (CP-V6); `angle_sign` bits in Config |
| G5 | Tilt "level" taken at every start-up | Started on a slope, the tilt stop moves by that slope | save the level with a `level` command on a flat floor; check it at start-up |
| G6 | No current offset stored | A drifted INA219 offset reads as load | `izero` with nothing running; offset in Config |
| G7 | `status` on the six-wheel shows the brain's rebuilt side counts, not each wheel's raw drive-board counts; `zero` clears the brain's four-wheel totals | Bench S2.2 and S2.3 (count by hand) cannot be read per wheel | `status` (or `wcounts`) prints the six raw counts from the Status frame; `zero` takes an offset of them |

The owner kept all seven (D-045, 2026-12-05). **All seven fixed in CP-V8c (2026-12-06):** G1 `cal` on the
six-wheel, G2 `bstep`, G3 `cscale`, G4 `asign`, G5 `level`, G6 `izero`, G7 the counts line in `status` and `zero`.

## 10. Commissioning fault cards

| Card | Seen | Likely cause | Fix |
|---|---|---|---|
| C1 | Counts go down when the wheel turns forward | encoder A and B swapped | swap A and B at the motor plug (pins as the cable list); repeat section 2 |
| C2 | Wheel turns backwards for a forward command, counts right | motor leads swapped | swap the two motor leads at the plug; never swap the encoder to fix this |
| C3 | Counts a turn outside 4390 to 4570 | wrong gearbox, a missed turn, or a lost encoder channel (counts about half) | count again with the chalk mark; check the gearbox label; about half: one encoder channel dead, check its wire |
| C4 | Self-test: another wheel moved, or a wheel did not turn | plugs in the wrong sockets | match plugs to the wiring table (manual 2.6 "Another wheel moved") |
| C5 | Current over 0.05 A with nothing running | something is drawing (servo holding, knee driver) or the INA219 offset | unplug the servo BEC and knees, read again; still there and under 0.2 A: `izero` |
| C6 | Current differs from the clamp meter by over 0.1 A | wrong shunt fitted or a bad joint on it | check the shunt's marking (2 mohm) and its solder; the clamp meter zeroed? |
| C7 | Trim needs under 1300 or over 1700 us | clamp closed with the wheel not straight | send `ctrim` back to 1500, loosen the clamp screw on the steering bolt, turn the wheel straight, tighten to 1 N·m, trim again |
| C8 | More than 10 % short of an end in section 4's table, or buzzing there | servo hits the stop, a cable pulls, or the BEC sags | check the free swing by hand, the cable slack, and S3.5 (BEC over 5.0 V) |
| C9 | Scale outside 10.0 to 12.2 us/deg | a servo unlike the assumed MG996R | record it; `cscale <corner>` saves its own scale (8 to 14); outside that, a different servo |
| C10 | An angle sensor does not answer | J19 to J21 unplugged or a cap off | manual 2.6 "an angle sensor does not answer" |
| C11 | Angle not 0 after `azero`, or wanders | magnet gap outside 0.5 to 1.5 mm, magnet loose on the shaft | check the gap (S5.3) and the magnet's glue; `azero` again |
| C12 | Angle reads backwards | sensor board or magnet fitted the other way | `asign <bar\|left\|right> reversed`, then `azero` again |
| C13 | Knee fault during the knee chart | pot wire loose, knee jammed, ran the wrong way, or stroke time too short | manual 2.6 knee card; a wrong-way knee: swap its motor wires at the driver |
| C14 | `kpot` says NOT calibrated after both ends | ends under 1000 raw apart, or the reading falls as the knee extends | check the pot wiring (S4.1); a backwards pot: swap its two end wires, then `kpot reset` and repeat |
| C15 | Heading drifts 1 deg or more a minute at rest | the robot was moved during the first seconds, or vibration, or a bad IMU | restart with hands off for 30 s; still drifting: check the IMU's mounting screws |
| C16 | Tilt not under 1 deg on the flat, or the ramp reads near 0 | `level` taken off the flat, no level saved and started on a slope, or the IMU is not flat on its floor | on the flat: `service`, `level`; check the IMU sits flat (CAD datum) |
| C17 | Loop will not meet the limits | encoder noise, a binding gearbox, or volts pinned (the step is too big) | check the wheel turns freely; smaller step; keep the built-in gains and note it for CP-V11 |
| C18 | A laser reads more than 10 % wrong at 300 mm, or never reads near | protective film still on it, dirt, or something of the robot in its view | peel the film, clean it, look along its line of sight; still wrong: swap the laser |
| C19 | The wrong laser reacts, or no STOP when one is unplugged | two lasers in each other's plugs, or a laser never found at start-up | on the brain carrier (not the drive board): J15 front-left, J16 front-right, J17 front; restart and read the line `Laser sensors: 3 of 3 found` |

## 11. Front lasers: names, distance and a dead one

Tools: a ruler, a flat white card. Bench steps S5.5 to S5.7. There is nothing to adjust: the lasers either pass or are
replaced.

```mermaid
flowchart TD
  S(["Start: power on, robot still,<br/>1 m of clear space ahead"]) --> F{"Start-up said<br/>'Laser sensors: 3 of 3 found'?"}
  F -- no --> C19["Card C19: plugs, or a laser not found"]
  F -- yes --> N["laser: the three distances, repeating;<br/>a hand 40 mm in front of each in turn"]
  N --> A{"Only the laser with<br/>that name reads near?"}
  A -- no --> C19
  A -- yes --> R["The white card 300 mm from<br/>each laser, square to it"]
  R --> B{"Each reads 270 to 330 mm?"}
  B -- no --> C18["Card C18: laser reads wrong"]
  B -- yes --> U["Unplug one laser"]
  U --> D{"'STOP: ... laser not answering'<br/>with its name, in under 1 s?"}
  D -- no --> C19
  D -- yes --> Q["Power off, plug it in, power on;<br/>the next laser"]
  Q --> P(["Pass: all three. laser again stops the list"])
```

- Pass: each within 10 % at 300 mm (Assumption); the right name for each; a STOP for each one unplugged (Design).
- Saved: nothing. The lasers sit 145 mm behind the front of the tyres (CAD), and the firmware adds that itself.
- 1200 means "nothing within reach", not a fault. A dead laser is a STOP since 2026-12-25 (`E6_GAPS.md` A4).
- Power off before plugging one back in: a laser gets its address only at start-up.
