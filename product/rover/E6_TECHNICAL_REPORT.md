# Explorer 6: technical report

**Written 2026-12-27 from the repository at commit 4857f4f.** It covers what Explorer 6 is, how it works, every
significant problem met so far, what was suggested, what was really done, what is still open, and what that means for
the next version. "v1.0" here means the design at that commit: a name for this report, not a release.

> **Nothing has been built or measured.** Explorer 6 exists as CAD, firmware, calculations and simulations. "Fixed" in
> this report means fixed in the design or the firmware and checked on paper or in a simulator, never on a real robot.

**Labels** ([EVIDENCE.md](../../docs/EVIDENCE.md)): *Calculated* (a sum), *Simulated* (a simulator),
*Supplier-published* (a datasheet or shop page), *Assumption* (a guess to be checked), *Design* (our own choice),
*Owner* (the owner's decision). D-numbers are entries in [DECISIONS.md](../../docs/DECISIONS.md); A, B and C numbers are
in [E6_GAPS.md](E6_GAPS.md); H numbers are hazards in [E6_SAFETY.md](E6_SAFETY.md).

**Contents:** [1 Summary](#1-summary) · [2 The robot](#2-the-robot-today) · [3 How it works](#3-how-it-works) ·
[4 How the design got here](#4-how-the-design-got-here) · [5 Mechanical problems](#5-mechanical-problems) ·
[6 Electrical and safety problems](#6-electrical-and-safety-problems) · [7 Control problems](#7-firmware-and-control-problems) ·
[8 Simulation and project problems](#8-simulation-tool-and-project-problems) · [9 Open problems](#9-open-problems-and-practical-solutions) ·
[10 Lessons](#10-lessons-to-carry-forward) · [11 Next version](#11-the-next-version-v11-or-v2) ·
[12 Corrections needed](#12-corrections-needed-in-other-pages) · [13 Sources](#13-sources)

## 1. Summary

- **Purpose:** a teaching robot, first for polytechnic and university students (Owner, 2026-12-25).
- **What it is:** a six-wheel rover, 12.04 kg (Calculated, with the v1.1 floor sensors and the steering clamps), that keeps its wheels on the ground with a rocker-bogie
  suspension, steers four corners, and can raise its belly with two powered "knees".
- **What is strong:** the paper design is complete enough to check itself. 563 Python tests and 262 firmware tests pass
  (2026-12-25), all 11 stress-checked parts pass at the current mass, and the real firmware drives a simulated robot.
- **What is weak:** no measurement exists. Motor, tyre, brake, sensor and battery behaviour are all still on trust.
- **The three most serious open problems:** it rolls away on a slope after the emergency stop; it does not see low
  things, floor edges or anything behind it; and the two simulators disagree on whether it can climb its 150 mm kerb.
- **Recommendation:** do a **v1.1** that keeps the frame and adds what a teaching robot needs around people. Test one
  real wheel. Only then decide what a **v2** must change, because the motor, brake and mass choices depend on that
  measurement (section 11).

## 2. The robot today

| Item | Value | Label |
|---|---|---|
| Size | 620 x 550 mm, track 500 mm, six 130 mm wheels | Calculated / Supplier-published |
| Mass | 12.04 kg | Calculated |
| Belly height | 165 mm at drive height | Calculated |
| Suspension | rocker-bogie, differential bar, soft dampers, no springs | Design (D-027, D-029) |
| Belly lift | one Actuonix L16 actuator in each rocker; about +29 / -34 mm at the pivots | Calculated |
| Steering | four corner servos, limit +/-60 deg; middle wheels fixed | Owner (D-028) |
| Wheel motors | 6 x Pololu 37D 12 V 70:1 with encoder, 205 g each | Supplier-published |
| Motor drivers | 4 x Cytron MDD3A, 3 A continuous a channel | Supplier-published |
| Usable wheel torque | 1.40 N.m at the 3 A limit | Calculated |
| Top speed | Flat 0.50, Rough 0.35, Slope 0.25, Kerb 0.15 m/s | Owner / Calculated / Simulated / Owner |
| Design slope and kerb | 20 deg; 150 mm straight on | Owner |
| Tips over at | 56.7 deg | Calculated |
| Batteries | 3S2P for the motors, a separate 2S for the brain | Design (D-025) |
| Run time | about 6.1 h | Calculated |
| Sensors | 3 lasers facing forward, tilt sensor, 3 linkage angles, 6 encoders, 2 knee positions, pack voltage and current | Design |
| Parts cost, one robot | about RM 7,382 with the v1.1 floor sensors and the steering clamps; about half of it has no price actually seen | Estimate |
| Bench tools (shared with Gecko) | about RM 736 more | Estimate, all assumed prices |

The cost is a planning estimate, not a quote ([NOTICE.md](../../NOTICE.md)).

## 3. How it works

### Two controllers

```mermaid
flowchart LR
  P["Phone, laptop or ROS 2"] -- "Wi-Fi / USB" --> B
  L["3 front lasers"] --> B
  I["Tilt sensor (IMU)"] --> B
  B["Brain: ESP32-S3<br/>modes, limits, guards"] <-- "serial link, 100 times a second" --> D["Drive board: RP2040<br/>six speed loops"]
  D --> M["4 motor drivers:<br/>6 wheels, 2 knees"]
  D --> S["4 steering servos"]
  E["Encoders, linkage angles,<br/>knee positions, pack V and A"] --> D
  K["E-stop relay K1"] -- "cuts motor power" --> M
  K -- "cuts motor power" --> S
```

In PLC terms the brain is the PLC, and the drive board is the remote I/O and drive rack. The brain decides what is
allowed. The drive board does the fast work, and stops the wheels by itself if the brain goes quiet for 100 ms.

### Stop layers

| Layer | What sets it off | What happens |
|---|---|---|
| Red button (hardware) | a person | motor power is cut; the wheels **coast** and the steering goes limp |
| STOP (software) | phone, or Enter on the console | the wheels brake and hold |
| Guards | obstacle, tilt over 30 deg, flat pack, stuck, a dead laser or tilt sensor | as STOP |
| Drive board | blocked or reversed wheel, knee fault | that part stops, then the brain stops everything |
| Lost link | phone 300 ms; brain to drive board 100 ms | stop |
| Restart lock | after an e-stop, or at power-up | RESET button if the e-stop was used, then a `reset` command, then a new drive command |

### Four surface setups

The operator picks Flat, Rough, Slope or Kerb. Each sets the top speed, steering, stall time and guards
([E6_MOTION.md](E6_MOTION.md)). Kerb is slow, straight only, and has the obstacle stop **off**. The robot only guards
its limits; it does not choose the surface.

### What has checked what

| Check | What it tells us | What it cannot tell us |
|---|---|---|
| CAD and calculations | fit, mass, loads, clearances | real tolerances and materials |
| Stress analysis (CalculiX) | parts stay within half their yield strength at 3 g | loads above 3 g, fatigue |
| MuJoCo with the real firmware | logic, limits, rough motion | real tyres, gears, heat |
| Gazebo with ROS 2 | the same guards with other physics | the drive board's own stall trips, the battery |
| Bench | **nothing yet** | everything measured is still missing |

## 4. How the design got here

| Date (2026) | Step | Result |
|---|---|---|
| 15-19 Nov | Six-wheel concept, knees, first CAD and firmware (D-027 to D-031) | a complete concept; mass grew from 7.1 kg to about 9.4 kg as real parts were drawn |
| 25-28 Nov | Weight reduction and stress checks (D-033 to D-037) | aluminium body and tube arms; the 7.5 kg target was dropped at 9.72 kg |
| 28 Nov - 2 Dec | Cables and pivots (D-038, D-039) | hollow pivots and larger bearings; 11.69 kg with the harness |
| 2-8 Dec | Hardware on hold, simulate first (D-040 to D-046) | e-stop, setups, guards; the real firmware in two simulators |
| 16-24 Dec | The external drive failed; the project was rebuilt | recovered from GitHub; stress checks repeated at 11.93 kg |
| 25 Dec | Gap review and nine fixes; teaching purpose, three lessons, one-wheel test program | the state this report first described |
| 28 Dec | An optional map pack: a lidar module and a live map (D-049) | designed and simulated, not built; the robot without it is unchanged |

## 5. Mechanical problems

Each problem lists what was **suggested**, and the **practical solution** that was chosen.

### M1. The robot became much heavier than planned
- **Problem:** the target was 7.5 kg. Today it is 12.04 kg (Calculated).
- **Cause:** early sums used guesses for wheels, fasteners, bearings and cables. Then the honest strength checks added
  metal: the pivots and hubs took it from 9.95 to 11.36 kg and the harness to 11.69 kg.
- **Suggested:** cut pockets, use lighter 25D motors, find lighter wheels, or accept a new target.
- **Practical solution:** pockets saved only 293 g. The lighter motors' gearbox is limited to 4 kg.cm continuous, and
  the slope needs about 4.3, so they were rejected. The mass target was dropped, and mass is reported instead (D-037).
- **Status:** accepted for v1.0. It costs margin everywhere: slopes, kerbs, bearings and the coast after an e-stop.

### M2. Arms and brackets failed the strength rule
- **Problem:** six of ten parts failed the first stress check at 3 g. The worst was 226 MPa against 96.5 allowed, and the
  rear arm bent 12 mm (Calculated).
- **Cause:** flat plates with offset loads twist, and windows cut for lightness left thin rails.
- **Suggested:** thicker plates, bent flanges, or box tubes.
- **Practical solution:** U-shaped heads, and 6061 box tubes bolted between plates, with no welding (D-035). Bent
  flanges were tried first and failed. For the arms, the 1 mm bending limit became "keep 3 mm of every running gap" (D-036).
- **Status:** all 11 parts pass at 12.04 kg (all run again on 2026-12-30, with the steering clamps). The rear arm is the tightest at 89.4 of 96.5 MPa, and the smallest arm gap
  under load is 3.82 mm (Calculated). Two parts were **accepted over the limit** under an extra side push: the rear arm
  at 1.45 and the bogie at 1.29 times half their yield strength at 11.69 kg (Owner, D-039). The run of 2026-12-30 gives
  1.49 and 1.33: a little more, and still below yield (Calculated).

### M3. The pivot bearings were far too small
- **Problem:** the chosen bearings would have carried about 1,647 N against a rating of about 838 N.
- **Cause:** the AI assistant recommended them without checking the rating, and left out the sideways moment of the arm.
- **Suggested:** larger bearings close together, bearings further apart, or accept a 1 g rating.
- **Practical solution:** larger 61905 bearings spaced wider, a full-height clamp post, and a robot 16 mm wider. The first
  fix also failed under the full load rule, so it was done twice (D-039). D-043 then restored a reserve on this and two
  other tight checks: a titanium bogie bolt and a 7 mm steering knuckle.
- **Status:** bearing margin 1.64 against a rule of 1.5 (Calculated, 12.04 kg; accepted in D-052). It depends on buying a bearing whose maker states
  at least 4.6 kN.

### M4. There was no safe path for the cables to the moving arms
- **Problem:** no route kept 3 mm from moving parts. The best was 0.34 mm on one side and an overlap on the other.
- **Cause:** the arms were designed first and the cables afterwards.
- **Suggested:** plugs on the body wall, a channel under the floor, drag chains, or through the pivot.
- **Practical solution:** a hollow pivot shaft with the cables inside, as on many industrial robot joints (D-039). The
  bogie's front-down stop was reduced from 55 to 38 deg to protect them.
- **Status:** 216 poses checked, worst gap 3.18 mm (Calculated). Bend radius and cables rubbing each other are not checked.

### M5. Driving off a kerb overloads the robot
- **Problem:** dropping off a 150 mm kerb loads one wheel 9.2 to 21.8 times its standing load. The design rule is 3 times.
- **Cause:** the dampers were sized for small drops of about 50 mm, not a full kerb.
- **Suggested:** drive down slowly, reverse down, stronger parts, or a rule.
- **Practical solution now:** a teaching rule: never drive off a kerb; switch off and lift the robot down.
- **Status: open** (C2). A floor-edge sensor in v1.1 would help enforce the rule.

## 6. Electrical and safety problems

### E1. The documents did not agree with each other
- **Problem:** both knees shared one motor channel, their position sensors were not read, the tilt sensor and lasers were
  missing from the CAD, and there was no hardware e-stop.
- **Cause:** the pin map, schematic, cables, CAD and firmware had each been edited separately.
- **Suggested:** correct each page by hand, or generate one list from all of them.
- **Practical solution:** one [I/O list](E6_IO_LIST.md) generated from the real files, with tests that fail if they drift
  apart. All mismatches were corrected before any board was ordered (D-041).
- **Status:** fixed on paper. The new drive-board layout is **not drawn**; the old one is marked "do not order".

### E2. There was no real emergency stop
- **Problem:** every stop was software. If the drive board had hung, only the main switch could have stopped the wheels.
- **Suggested:** break the battery wire directly, a relay, or a delayed relay that brakes first.
- **Practical solution:** a red button that drops a 40 A relay, a second relay so power never returns by itself, and a RESET
  button (D-042). It is the motor-starter hold-in circuit used on most machines. The delayed version was rejected because a failed
  timer could leave the power on.
- **Status:** designed. It is single-channel and **not** a certified safety function. A welded relay contact is not
  sensed (C3); the daily e-stop check must find it.

### E3. The steering cables were in a different order from the firmware
- **Problem:** the firmware sent the servo signals front-left first, but the board's plugs start with rear-left.
- **Practical solution:** a channel map in the firmware, with no board change, and a test that compares it with the board.
- **Status:** fixed (D-031). It was found while writing the manual, not by a test.

### E4. A powered-off robot cannot brake
- **Problem:** after the e-stop the robot rolls away on a 20 deg slope: 410 mm in the first second, and 2.2 m/s after 3 m
  (Simulated). This is hazard H10.
- **Cause:** motor drivers need power to brake, and the gearbox drag is too small. The drag is about 0.17 N.m a wheel; the slope pulls with
  0.43 (Calculated).
- **Status: open.** It is the most important mechanical safety gap. See O1 in section 9.

## 7. Firmware and control problems

| # | Problem | Cause | Suggested | Practical solution used | Status |
|---|---|---|---|---|---|
| S1 | Turning on the spot was jerky; `turn 90` turned 16 deg | spin or arc was chosen from a noisy speed value near zero | a filter, a deadband, or use the command | choose from the operator's command | fixed, 8 cases (A1) |
| S2 | At full speed in Rough and Slope the turn disappeared | the speed limit came after the left and right speed loops, so both hit the same ceiling | raise the limit, or limit earlier | limit the command before the loops | fixed (A10) |
| S3 | False "Stuck" at the foot of a ramp | the laser distance changes slowly while the nose lifts | switch it off on ramps, or loosen it | smooth the reading, lower the limit, count moving arms as climbing | fixed: 73 of 73 runs without a false alarm; 16 of 73 before (A3) |
| S4 | A dead laser read as "nothing ahead", and the robot hit the wall | readings had no age check | warn, or stop | 0.25 s without a believable reading is a STOP | fixed (A4, A5) |
| S5 | Stones read as a 31 deg tilt | the size of the angle was averaged, so shocks from both sides added up | raise the limit, or filter correctly | average the signal first, then take the angle; limits unchanged | fixed; 1 warning left in 8 layouts (A8) |
| S6 | The robot crept forward until the tyre touched the wall | the gap was measured from the lasers, but the tyres are 145 mm ahead | move the lasers, or correct the sum | add 145 mm to every gap | fixed: stops 121 mm away |
| S7 | A good kerb climb was stopped as "stuck" | the laser saw the kerb top at a steady distance | remove the check, or limit it | laser part of the check off in Kerb only | fixed |
| S8 | Parked on a slope, it crept 15 mm/s | shorted motors slow a wheel but do not hold it | a brake, or position hold | hold each wheel's encoder count while powered | fixed: under 1 mm in 5 s |
| S9 | With the knees down, the floor was seen as an obstacle | the body leans 7.9 deg nose down, so the lasers hit the floor sooner | lift the lasers, or a new limit | a lower floor line, and 0.15 m/s with the knees low | fixed; one odd case logged (F5b) |
| S10 | The steering check asked for angles the robot cannot reach | the check was written from the servo's limit, not from the motion | change the robot, or the check | the check now uses the reachable angles (D-047) | fixed |
| S11 | Speed loops started untuned | default gains were on the edge of the good region | tune on the bench | tuned in the simulator first: kp 0.2, ki 2 | bench must repeat it |
| S12 | False "Stuck" beside walls and furniture, nearly without end in a corridor | the side lasers look 45 deg out, so along a wall their distance stays the same | loosen the limit, or ask all lasers | only the front laser can show "no progress" | fixed: 0 false stops in 73 drives, 16 of 28 drives before (A11). Spinning with something only at the side is no longer noticed |

All results in this table are Simulated.

## 8. Simulation, tool and project problems

| # | Problem | Cause | Practical solution used | Status |
|---|---|---|---|---|
| T1 | MuJoCo climbs the 150 mm kerb; Gazebo does not | different contact physics; likely a very small lifting margin (O3) | keep both results and let the bench decide | **open** (F3) |
| T2 | Results changed after a reinstall | a newer MuJoCo version gave different kerb-drop and rough-ground numbers | version pinned to 3.17.0; the saved results then matched | fixed |
| T3 | The body stress check crashed | the mesh was too heavy for the solver on this laptop | a different mesh method at the same element size, then a second size to compare | fixed |
| T4 | Gazebo could not model the balance bar | one engine ignored it, the other would not steer | a stiff spring in place of the bar | fixed for the simulator |
| T5 | A kerb was invisible in Gazebo | only one row of the laser's cone was passed on | read the whole cone | fixed |
| T6 | ROS 2 programs could not see each other in Windows' Linux layer | its network blocked their messages | shared memory on the same computer | worked; that set-up was lost with the drive |
| T7 | The external drive failed on 16 December | one drive held the only copy of the ROS 2 / Gazebo set-up | rebuilt from GitHub without that drive; weekly cloud backups | recovered, except ROS 2 / Gazebo, which waits for a new drive |
| T8 | The object detector missed the chair and a person at 1 m | low camera angle, small model, simple shapes | advice only: it can never drive or stop the robot | kept as a teaching example |
| T9 | GitHub did not build the drive-board firmware or run the simulator tests | those checks were never added | two new automatic jobs | fixed (A7) |

## 9. Open problems and practical solutions

"Now" is what to do with no hardware and no cost. "Next" is the real fix.

### O1. It rolls away on a slope after the e-stop (H10)
- **Suggested:** short the motors when power is cut, a brake on the motors, a ratchet, or a rule only.
- **Now:** STOP first on a slope, chocks when parked, nobody below, a safety rope.
- **Next:** a brake that a **spring applies and power releases** (Owner's preferred direction, 2026-12-25). It must hold
  0.43 N.m a wheel, about 6.2 mN.m at each motor shaft before the gearbox (Calculated, no safety margin or losses).
- **Practical limits:** the encoder may already use the motor's rear shaft, so check for room first. Fewer brakes must
  each hold more. Shorting the motors is cheaper but only slows it to a creep: 0.31 m in 3 s, where it otherwise passes 3 m
  (Simulated). It also needs a contact for every motor.
- **Studied (CP-N8, 2026-12-27): no brake fits these motors.** The motor's shaft is 2 mm and there are 10.9 mm of room where
  20.5 mm is needed. At least four braked wheels are needed for grip. It moves to v2, where the motor is bought with its brake:
  [E6_BRAKE_STUDY.md](E6_BRAKE_STUDY.md).

### O2. It cannot see low things, floor edges or behind (B1, B2, B3)
- **Problem:** blocks of 60 and 100 mm never stopped it, and it did not notice an edge or a wall behind it (Simulated). The
  lasers sit 218 mm up and point 3 deg upwards, so all of this is below or behind their view.
- **Now:** the [teaching rules](manual_e6/teaching_rules.md): clear floor, 2 m from stairs, look before reversing.
- **Next:** extra distance sensors. Three rules are agreed (Owner, 2026-12-27, D-048):
  1. **Low things:** Flat stops for them; Rough, Slope and Kerb only warn, because climbing is their job.
  2. **Floor edges:** stop in every setup, with only reversing away allowed. The check pauses while the nose is well up on a climb.
  3. **Reverse:** the same protection as the front, at 0.25 m/s at most.
- **Learners drive only in Flat (Owner, 2026-12-28),** because the other setups only warn about a foot. There only the supervisor drives.
- **Solved in the simulator (CP-N2 to CP-N5, 2026-12-27):** four VL53L5CX grid sensors and new firmware. Every agreed limit holds in a room;
  the thinnest margin is about 60 mm where 50 is asked. Daylight on a dark floor stays a limit, and no real sensor has been tried:
  [E6_LOOKOUT_CHECKS.md](E6_LOOKOUT_CHECKS.md).
- **The driver for the real sensors is written (CP-N7),** but tried only on a made-up bus. ST's own code could have frozen the brain when a
  sensor stopped answering; that is fixed. The time the bus needs is now in the simulated drives too.
- **Placed in the CAD (CP-N6):** printed brackets outside both end walls, cables, a hub for the shared address and 5 V power:
  [E6_GRID_SENSOR.md](E6_GRID_SENSOR.md).
- **First sums (before the grid sensors were chosen):** a sensor with a 25 deg cone at the present laser height, tilted 20 deg down, loses the floor about
  200 mm ahead of the tyre (Calculated). Braking from 0.50 m/s takes about 120 mm (Simulated). Filtering three readings
  at 33 ms adds roughly 50 mm of travel at worst, so only about **30 mm is left** (Calculated). That is thin:
  Flat may need a lower speed, a faster sensor or a longer view.
- **Practical limits:**
  - The brain has **one** free pin (GPIO 47) and the drive board has none.
  - The front-right laser already uses the address every new sensor of this type starts with (0x29). An I2C multiplexer on the brain's bus is
    the answer: the hub of CP-N6, and that laser now moves to 0x2C.
  - Dark, shiny or sunlit floors can fool this kind of sensor. Test on real floors before trusting it.

### O3. The kerb climb may not work
- **Problem:** the simulators disagree, and the margin is thin. At the 3 A limit a front wheel can lift about 21.5 N up a vertical
  face. Its share of the robot's weight is about 19.5 N, only 10 % less (both Calculated, simplified).
- **Suggested:** more motor current, a lighter robot, larger wheels, grippier tyres, or a lower kerb.
- **Now:** promise nothing above what is measured. A lower kerb is still a good lesson.
- **Next:** bench stage 8 with a real kerb block. If it fails, a driver with more current is the first thing to look at,
  because the motor's stall torque on the pack (25 kg.cm) is well above the 14.3 kg.cm the driver allows. The gearbox limit must be checked too.

### O4. Smaller open items

| Item | Now | Next |
|---|---|---|
| `go` stalls on stones in 3 of 12 layouts (A9) | drive by hand on stones; a held key never stalled | measure tyre grip, then add "back off and try again" |
| A dead motor (B5): noticed since 2026-12-28, Simulated only ([E6_GAPS.md](E6_GAPS.md)). A jammed servo is not | run the self-test before each lesson; it checks wheels, not servos | bench: does the pack current sensor show a 0.5 A nudge? For servos: position feedback |
| Thin posts at the wheels (B4) | keep chair legs clear | place the new front sensors wide enough to cover the wheels |
| A ramp's foot reads as the kerb touch (F4) | the gate works again after standing still 1 s | ask for a second sign as well as motor current |
| A welded e-stop relay (C3) | daily e-stop check | a relay with a monitoring contact |
| Battery holder current: 9 A a cell at the limit (C4) | nothing bought | chosen 2026-12-30 (D-054): a welded pack with a protection board, and a balance charger |
| No covers, bumpers or stated dust and rain protection (D5) | indoor, dry use only | soft bumper and wheel guards for teaching |

### O5. Nothing is measured
- **Suggested:** build the whole robot, build half, or test one wheel.
- **Practical solution:** **one wheel first.** One motor, one driver and one Raspberry Pi Pico on the 12 V bench supply
  ([BENCH_ONE_WHEEL.md](BENCH_ONE_WHEEL.md)). It is the cheapest test that can prove the torque, current and heat
  numbers wrong. The program is written and has only run with a simulated motor. It waits for the hardware hold (D-040) to be lifted.

## 10. Lessons to carry forward

1. **Follow the load into the joint.** Size bearings, bolts and shafts with the sideways moment before drawing around them.
2. **Design cables and sensors with the frame,** not after it.
3. **Weigh honestly from the start.** Count fasteners, bearings and wires; they added kilograms here.
4. **Give every signal an age.** An old good reading is more dangerous than no reading.
5. **Decide from the command, not from a noisy measurement near zero.**
6. **Limit first, then control.** A limit after the loops can erase the difference that makes the robot turn.
7. **Ask what happens when power is cut.** "Stopped" and "held" are different things.
8. **Test the unusual cases:** fast spins, dead sensors, ramps and stones exposed faults that hundreds of passing tests had missed.
9. **Two simulators that disagree are useful.** They show where only a real test will do.
10. **One source for each fact.** Generated lists with tests stay correct; copied numbers drift (section 12).
11. **Pin tool versions, and keep a second copy** of anything that would hurt to lose.
12. **Check the AI's recommendations against a datasheet.** The bearing mistake (M3) came from skipping that.

## 11. The next version: v1.1 or v2

| | **v1.1: safer around people** | **v2: a changed robot** |
|---|---|---|
| Idea | same frame, motors and wheels; add senses and finish the electronics | change what limits v1: braking, torque, mass |
| Contents | low, edge and rear sensors (O2); drive board layout with spare inputs; battery holder; bumpers; dead-motor check | brake on the wheels (O1); stronger drivers or other motors (O3); lighter frame; kerb-down solution (M5); perhaps a camera |
| Needs measurements first? | mostly no | **yes**, or it repeats v1's guesses |
| New CAD | brackets, windows, a few cables | motors, arms, pivots, stress checks again |
| Main risk | sensors fooled by real floors | weeks of redesign on assumed numbers |
| Can start now? | yes, on the laptop | only as a study |

**Recommendation: v1.1 now, v2 after the one-wheel test.**

1. **v1.1 design:** settle the sensors, prove them in the simulator with the real firmware, then update the CAD, cables,
   I/O list and teaching rules.
2. **Brake study alongside it,** on paper: is there room behind the motor? If a brake fits without changing the arms, it moves into v1.1.
3. **One-wheel test** when the hardware hold lifts.
4. **Decide v2** from the measured torque, current, heat and drag.

**Why not go straight to v2:** its most important choices (motor current, brake size, target mass) all depend on numbers
that nobody has measured. v1.1 improves safety whichever way those numbers come out. If the owner already knows the frame must
change, for example to a smaller or cheaper robot, then v2 first makes sense, because v1.1's brackets would be thrown away.

**Decided since this report was first written (Owner, 2026-12-27, D-048):** v1.1 first, with ST VL53L5CX grid sensors, two at the
front and two at the back. The plan is CP-N1 to CP-N10 in [PLAN.md](PLAN.md). The sums in O2 are for a
single-beam sensor. In the simulator the front grid sensors see a floor edge about 240 mm ahead in a room and 120 mm in
daylight, on a dark grey floor ([E6_GRID_SENSOR.md](E6_GRID_SENSOR.md)). Flat still keeps 0.50 m/s in a room, because the firmware also stops when it is unsure,
which comes sooner (Simulated, CP-N5). The brake does not fit on these motors (CP-N8), and a made-up battery pack with a balance
charger is proposed (CP-N9).

### The map pack: an option beside v1.1 (D-049)

The owner asked for mapping and for a robot that knows where it is. By wheels and gyro alone its position drifted 5 to 19 cm in 16 m (Simulated).

| Question | Choice | Why, and what it costs |
|---|---|---|
| Built in, or an option? | an option: 4 screws, one plug | the kit is modular, and most lessons do not need it; one more board to buy |
| Who does the mapping? | the laptop | the brain also runs the safety stops, so nothing was added to it; without a laptop there is no map |
| How does it connect? | its own small Wi-Fi board; the robot only gives power | no pin and no robot firmware change; the packets share the hotspot with the phone |
| What if it is not sure of its place? | it says so and asks for a little driving | a wrong place that looks certain is the dangerous case; it takes longer in rooms that look alike |
| At the e-stop? | it stays on | it has no wire to the motors, and it keeps its place while the robot coasts |
| May safety use it? | no | a flat lidar misses feet and floor edges |

- **Result in the simulator:** 2 cm off after a 23 m drive through a flat; in 50 of 50 starts at a random spot it found the right place; never `sure` at a wrong one in the final proof runs.
  With 5 % of the Wi-Fi packets lost it was 1.2 cm off at most (another drive).
- **What went wrong on the way:** it was once `sure` 4 m off, after being lifted while the map had just begun. A sudden drop in agreement now counts as
  "someone lifted it". And with a poor Wi-Fi it began maps from half a turn of the lidar and got lost; now a turn needs 70 % of its readings.
- **Not proven:** everything that needs real parts. The bench checks MP1 to MP12 are in [E6_MAP_PACK.md](E6_MAP_PACK.md).

## 12. Corrections made in other pages

Found while writing this report and corrected on 2026-12-27 (CP-N1, D-048). None of them changed a result. Tests now compare the
`STAGE2_STATUS.md` and knuckle numbers with their sources.

| Page | Said | Corrected to |
|---|---|---|
| `STAGE2_STATUS.md` | 6 mm knuckles; slope load 5.54 kg.cm | 7 mm (D-043); 5.64 kg.cm, 5.66 since CP-N6 (`rover2_check.json`) |
| `E6_SAFETY.md`, H17 | 11.7 kg | 11.93 kg (then; 11.98 kg since CP-N6, 12.04 kg since D-051) |
| `STAGE2_STATUS.md` | harness 526 g | 537 g (560 g since CP-N6), as in `rover2_check.json` |
| `rover2_fea.json`, knuckle | plate field 6.0 mm | 7.0 mm, as in the CAD (D-043). The stress script uses this number to choose how far from the loads it reads stress. The knuckle was rerun: still 37.3 MPa and 0.616 mm (Calculated) |

## 13. Sources

| Topic | Page |
|---|---|
| Decisions and reasons | [DECISIONS.md](../../docs/DECISIONS.md), D-027 to D-049 |
| Open and fixed gaps | [E6_GAPS.md](E6_GAPS.md) |
| Hazards, stops, e-stop circuit | [E6_SAFETY.md](E6_SAFETY.md) |
| Setups and guards | [E6_MOTION.md](E6_MOTION.md), [E6_OPERATION.md](E6_OPERATION.md) |
| Simulator results | [E6_SIM_SUMMARY.md](E6_SIM_SUMMARY.md), [E6_SIM_CHECKS.md](E6_SIM_CHECKS.md), [E6_SIL_CHECKS.md](E6_SIL_CHECKS.md) |
| Electronics and wiring | [DRIVE_BOARD.md](DRIVE_BOARD.md), [E6_IO_LIST.md](E6_IO_LIST.md), [E6_WIRING.md](E6_WIRING.md) |
| Sizing and stress numbers | `sim/out/rover2_check.json`, `cad/rover/out/rover2_fea.json` |
| Bench plan | [BENCH_2A_STAGES.md](BENCH_2A_STAGES.md), [BENCH_ONE_WHEEL.md](BENCH_ONE_WHEEL.md) |
| ROS 2 and Gazebo | [ROS2.md](ROS2.md) |
| CAD mistakes fixed, hard parts; process and buying | [E6_MANUFACTURING.md](E6_MANUFACTURING.md), [E6_MAKE_OR_BUY.md](E6_MAKE_OR_BUY.md) |
| Map pack (option) | [E6_MAP_PACK.md](E6_MAP_PACK.md), [manual chapter 4](manual_e6/04_map_pack.md) |
| Teaching | [teaching_rules.md](manual_e6/teaching_rules.md) and the lessons beside it |

The three sensor rules in O2 and the sums beside them are new in this report. Everything else comes from the pages above.
