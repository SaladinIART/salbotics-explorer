# Explorer 6: what is missing (review of 2026-12-25)

A review of the whole project: documents, firmware, parts list and bench plan, plus new simulator runs of cases that
had never been tried. **A1 to A8 and A10 are done** (owner's go, 2026-12-25);
everything else still waits for the owner. "Simulated" means the real firmware
driving the MuJoCo robot (`sim/sil/`), 2026-12-25.

## In one paragraph

The design is well covered on paper. What is missing is **reality**: nothing on Explorer 6 is recorded as bought, built or
measured, and the bench results file is empty. Before money is spent, group A should be fixed, because it is free and
some of it would confuse or damage the first build. Then the cheapest useful test is **one wheel on the bench**, not
the whole robot.

## A. Fix before any hardware (software and text, no cost)

| # | What is missing or wrong | Evidence | Proposed fix |
|---|---|---|---|
| A1 | **Fixed 2026-12-25.** Turning on the spot was jerky, and programmed turns failed. `turn 90` turned 16 deg, `square 60` was not finished after 40 s | Simulated. Cause proven, section "The jerky turn" | Done: spin or arc is decided from the command, not from the speed loops' output (`rover2.h` `reachable`); tests in `test_e6_turns.py` and `test_rover2` |
| A2 | **Fixed 2026-12-25.** The steering set-up step gave `vel 0 0.01` as "wheels straight ahead", but it turns the corners to 46 / 43 deg. The same step asked each corner for 60 deg both ways, which no command can do | Simulated; `E6_COMMISSIONING.md` section 4, bench S3.2, S3.3, S7.4 | Done: `vel 0.01 0` for straight, `drive 20 -60 2000` / `drive 20 60 2000` for the full lock (`vel 0.2 2` typed once no longer reaches it since A1: 46 deg; held, it does). The check now asks for the angles the robot reaches, and the scale is measured between them (D-047) |
| A3 | **Fixed 2026-12-25.** False "Stuck" at the foot of a ramp: `go 250` was still at the foot of the 10 and 15 deg ramps after 25 s | Simulated. Two causes: a gentle ramp comes only 3.4 cm closer in 10 cm of driving (the limit was 4 cm), and the nose lifting holds the distance for a moment | Done: on Explorer 6 the laser reading is smoothed, the limit is 1.5 cm, and moving suspension arms count as climbing (`rover_stuck.h`). In 73 simulated drives over ramps of 1 to 20 deg, steps and stones, 73 had no false alarm (16 before). Spinning wheels are still caught, after 10 to 20 cm of wheel travel (10 before). Laser noise of 1.5 % is an Assumption; check it on the real lasers. Tests: `test_e6_stuck.py`, `test_rover_stuck` |
| A4 | **Fixed 2026-12-25.** A laser that died while driving read "nothing ahead", and the robot drove into a wall with no warning | Simulated (reading 65535); code: readings had no age check | Done: 0.25 s without a believable reading is a STOP that names the laser, and nothing moves before `reset`. After `reset` a person may drive on without it, as when the robot starts without one. 0.25 s is a Design choice; the owner confirmed the rule on 2026-12-25. Tests: `test_e6_sensor_faults.py` |
| A5 | **Fixed 2026-12-25.** A tilt sensor (IMU) that died while driving was not reported, and the tilt guard kept its last value | Code; Simulated with all-zero readings | Done: the same 0.25 s, a STOP, and `reset` is refused until the sensor answers, as start-up already does (confirmed by the owner, 2026-12-25). On a slope the robot then holds with its motors but cannot drive off. An IMU stuck on one believable value is still not noticed |
| A6 | **Fixed 2026-12-25.** The lasers had no set-up step and no bench check (only their cables), and the IMU had no bench row | `E6_COMMISSIONING.md`, `BENCH_2A_STAGES.md` | Done: bench steps S5.5 to S5.9 and S7.7, set-up section 11, fault cards C18 and C19. The laser steps and the tilt direction were tried in the simulator; the 10 % limits are Assumptions |
| A7 | **Done 2026-12-25: both new jobs passed on GitHub.** GitHub's automatic checks never built the drive board firmware and never ran the firmware-in-simulator tests | `.github/workflows/firmware.yml` | Two new jobs: `drive-board` (Linux) and `firmware-in-simulator` (Windows). The same steps pass on the owner's laptop. First GitHub run (564e468): both passed, 59 simulator tests. The older `base-station` job failed in that run because `test_e6_demo.py` did not skip itself on Linux; the skip rule was added after it |
| A8 | **Fixed 2026-12-25 (owner's OK).** Stones read as a tilt: in Flat, `go 250` once stopped with "tilted 31 deg" while the body leaned 2.5 deg, and all 8 stone layouts gave false "select Slope" warnings | Simulated. The guard smoothed the angle, which is never negative, so shocks from opposite sides added up | **Checked again on 2026-12-29:** over 60 new stone layouts driven at 0.5 m/s, 23 gave a false "select Slope" warning and none a false stop, the same before and after the steering clamps (D-051). So "1 in 8" was too kind; the test now covers 16 layouts (D-052). Done: the reading is smoothed first, then the angle is taken (`rover_chassis.h`). No false tilt stop in the simulated stone runs; 1 layout in 8 still warned once. A real tilt stops the robot within 20 ms of the old time. The 30 and 27 deg limits are unchanged. Not tried on a real robot. Tests: `test_e6_tilt_bumps.py`, `test_rover_chassis` |
| A9 | **Open, no fix yet (2026-12-25).** `go` over 30 to 40 mm stones stops with "a wheel stalled" on 3 of 12 stone layouts; the same drive by a held key never did (48 runs) | Simulated. The heading correction in `go` is the trigger: with none, 0 of 12 stopped, but the robot drifted 32 cm sideways on average in 2.5 m. Gentler corrections and steering from the asked arc did not solve it | Ideas: let the robot back off and try again after one stalled wheel, as it does when stuck; or no automatic moves on stones. Check on the real robot first: tyre grip here is assumed |
| A10 | **Fixed 2026-12-25 (owner's OK).** In Rough and Slope, `vel` at full speed lost the turn: `vel 0.5 0.5` drove straight on, and on the 20 deg ramp Up + Left turned the robot 4 deg in 2.5 s. An older fault, the same before the fix of A1. The phone's drive pad (`rc`) and programmed moves were not affected | Simulated. The setup's speed limit was applied after the left and right speed loops, so both sides reached the same ceiling and the difference that makes the turn was lost | Done: the limit is applied to the command, before the loops, and still to their outputs (`SalboticsRobot.cpp` `r2_setup_factor`). On the ramp it now turns 28 deg in the same time, no faster than before. A9 is unchanged: the same 3 of 12 stone layouts stop. Not tried on a real robot. Tests: `test_e6_turns.py` |
| A11 | **Fixed 2026-12-28 (owner's OK).** False "Stuck" beside walls and furniture: the wheels stopped with "the front laser shows no progress" while the robot moved normally | Simulated. Not one place, as first thought: 16 of 28 drives of 2.5 m past walls and furniture (107 stops), 6 of 7 in a corridor. Cause: the check took the nearest of the three front lasers, and the two side ones look 45 deg out, so along a wall their distance stays the same | Done: on Explorer 6 only the front laser can show "no progress" (`stuck_laser()` in `rover_stuck.h`). 73 drives: 0 false stops; 2 right ones, about 1 s after a tyre ran into the wall. Spinning wheels with something ahead: 21 of 21 still caught, after 20 to 35 cm of wheel travel, as before. **The price:** spinning wheels with something only at the side are no longer noticed (19 of 19; before, all were, but the robot said the same when it drove well). With nothing in view it never was noticed. The other robots in this firmware have the same check and are not changed. Tests: `test_e6_stuck.py`, `test_rover_stuck` |
| A12 | **Fixed 2026-12-29 (owner's OK).** Nobody could see how long the brain's scan takes. A sensor that hangs on its cable can hold it up for tens of milliseconds, and after 100 ms the drive board brakes the wheels without a reason being shown. `status` now shows the last and longest time from scan to scan (normal: 20 ms) and how many came late. Over 50 ms while moving, it says so on the phone and the console, at most every 10 s. It only warns: it stops nothing. Tried in the simulator with the brain held up for 70 and 150 ms. **The real scan time is still unknown:** read it on the bench with all sensors connected (`rover_scan_time.h`). |

## B. What the robot cannot sense (owner decisions)

| # | Gap | Evidence |
|---|---|---|
| B1 | **Fixed in the simulator for v1.1 (CP-N5), open on today's design.** With four floor sensors, Flat stops for blocks of 50 mm and up; Rough, Slope and Kerb only warn, so learners drive only in Flat (Owner, 2026-12-28): [E6_LOOKOUT_CHECKS.md](E6_LOOKOUT_CHECKS.md). **Low obstacles** without them: 60 and 100 mm high blocks never stop it; it hits them and climbs. A 150 mm block stops it at first, then drops out of the lasers' view, and with the key still held it drives on. From 180 mm it stops properly. It is built to climb 150 mm, but a foot or a pet is also that low | Simulated, Flat, 0.4 m/s |
| B2 | **Fixed in the simulator for v1.1 (CP-N5), open on today's design.** It stops before floor edges in every setup. **Drops** without the sensors: nothing looks for a step down or a stair edge. Driving off a 150 mm kerb already loads a wheel 9.2 to 21.8 times its standing load, against the 3 g design rule | No drop check in the firmware; `E6_SIM_SUMMARY.md` |
| B3 | **Fixed in the simulator for v1.1 (CP-N5), open on today's design.** Two rear sensors, 0.25 m/s at most. **Behind** without them: all three lasers face forward. In reverse it pushed into a wall at the 3 A limit | Simulated |
| B4 | **Narrow posts at the wheels.** A 30 mm post 250 mm off the centre line was touched before the robot stopped; at 200 mm, 12 mm was left | Simulated |
| B5 | **Dead motor: fixed 2026-12-28 in the firmware, simulated only.** It names every dead motor, half of the time within 7.5 s (about 1.3 s later since 2026-12-29, so that the first message is complete), and then allows only what it can still do safely: see "Dead motors (B5)" below. **Jammed steering servo: still open**, servos have no feedback (known, D-041) | Simulated |

**The optional map pack does not close any of these gaps** (D-049). Its lidar looks out flat, 320 mm above the floor, and no safety function uses it.

For now these can be operating rules: a person watches, slow speed, no stairs or table tops, look behind before
reversing.

## C. Safety items still open

| # | Item | Where |
|---|---|---|
| C1 | H10: it rolls away on a slope after the e-stop. Preferred direction: a spring-applied brake. **It does not fit on these motors (CP-N8);** it is a v2 item, chosen with the motor. No ready-made motor with a brake suits this version either (searched 2026-12-30; owner keeps today's motor) | `E6_SAFETY.md` section 6, [E6_BRAKE_STUDY.md](E6_BRAKE_STUDY.md) |
| C2 | Driving down a kerb is over the design load (see B2): needs a rule or a new design | `E6_SIM_SUMMARY.md` section 2 |
| C3 | A welded e-stop relay contact is not sensed; only the daily check finds it | `E6_SAFETY.md` section 4 |
| C4 | Battery: the safety page asks for a balance charger, but no list contains one. At the 3 A limit on all six wheels each cell gives 9 A (Calculated) through a hobby cell holder whose current rating was never checked. **Chosen by the owner (2026-12-30, D-054), not bought:** a made-up pack of high-current cells, a 30 A protection board and a balance charger | `rover2_bom.csv`, [E6_BATTERY.md](E6_BATTERY.md) |

## D. Needed before it can be built

| # | Item | Status |
|---|---|---|
| D1 | **Drive board rev 2 layout.** The schematic is done; the only board files are rev 1, marked "do not order" | needs routing |
| D2 | **Any measurement at all.** `bench_2a_results.json` is empty; motor, servo and knee values are supplier numbers or assumptions | needs the bench |
| D3 | **Real prices.** About half of the parts cost has a price that was actually seen; the rest is assumed | needs quotes |
| D4 | **Shop drawings for the turned and machined parts** (CP-E11) | todo |
| D5 | **Covers, bumpers, and any dust or rain protection** (CP-E7). No protection level is stated anywhere | todo |
| D6 | **CAD mistakes found on 2026-12-28:** the bogie sensor cap ran into its bearing, the balance bar's pivot bolt had no holes, countersinks were not drawn | **fixed 2026-12-28**, before and after in [E6_MANUFACTURING.md](E6_MANUFACTURING.md) |
| D7 | **The 7 mm wheel plate's bend may be too tight** (7 mm radius drawn, about 10.5 mm in a supplier's table), and few shops bend 7 mm aluminium | open: two quotes before any metal is cut, [E6_MAKE_OR_BUY.md](E6_MAKE_OR_BUY.md) |

## E. The question behind the project

**Answered. Owner, 2026-12-25 (no D-number): Explorer 6 is mainly a teaching robot.** People learn from it and
drive it. `E6_SAFETY.md` already called it "a teaching and research robot"; the first version of this review missed that
and said no document gave a purpose.

What follows from it (proposed, not decided):

- **Matters more:** safety around people. Low obstacles (B1), drops (B2) and nothing looking behind (B3) come before
  climbing better. The e-stop, `reset` and the setups are lessons in themselves.
- **Matters less for now:** a payload, rain protection, a camera, and `go` over stones (A9). For the record, with 6 kg
  added it still climbed 20 deg at 0.23 m/s and 1.76 A a wheel (Simulated), but the frame was only stress-checked at
  11.93 kg.
- **Useful before any hardware:** the simulator demo runs the real firmware, so lessons can start there.

**Learners (Owner, 2026-12-25):** polytechnic and university students first.

**What they should be able to do afterwards (Owner, 2026-12-25).** That is what counts as success:

1. Say what the obstacle stop, STOP and the e-stop each do, and restart the robot correctly after each.
2. Explain why the e-stop is the wrong first choice on a slope, and what a spring-applied brake would change.
3. Choose the right setup (Flat, Rough, Slope, Kerb) for a surface, with a reason.
4. Predict a result, measure it, and explain the difference (`manual_e6/fyp_experiments.md`).

## F. Documents that are out of date

- Corrected 2026-12-25: `docs/RISKS.md` (the failed drive, and the risks it was missing), `docs/SAFETY.md` (it still
  described the older legged test bed), the next decision number in `AGENTS.md`, and the test count in `README.md`.
- Five links point to files kept outside this repository.
- `ROS2.md`, `E6_DEMO_WINDOWS.md` and `E6_ROS2_FLOW.md` need the failed drive D:. ROS 2 waits for a new drive.

## Map pack (option, D-049): what is still open

Designed, programmed and tested in the simulator by 2026-12-28 ([E6_MAP_PACK.md](E6_MAP_PACK.md)). Nothing is bought.

| # | Open | How it is settled |
|---|---|---|
| L1 | **The lidar's data format** comes from the maker's driver for two sister models | MP5 and MP6 on the first real unit |
| L2 | **The robot's hotspot carries the phone's commands and the lidar's 18 kB/s.** The risk is needless stops, not danger | MP8; if it fails, the module gets a hotspot of its own |
| L3 | The lidar's starting current is not published; the regulator has 5 % to spare with an assumed 0.6 A | MP3, MP4 |
| L4 | A slow, level carry by hand is not simulated: could it stay `sure` at a wrong place? | MP11 |
| L5 | Glass, mirrors, sunlight and vibration are not in the simulator | the first drives in a real room |

MP = the bench checks at the end of that page.

## The jerky turn

When the robot turns on the spot, the left and right sides should push equally in opposite directions. Each side has
its own speed loop, so they are never exactly equal, and a few mm/s of forward speed is left over. The firmware used
that leftover to choose the wheel angles: under 5 mm/s it was a spin, over it an arc. The value wandered across
5 mm/s, so the corners swung back and forth between two sets of angles. PLC view: a selector driven by a noisy
analogue value with no deadband; it should be driven by the operator's command.

Simulated, 8 s of `vel 0 w`, and programmed moves:

| Command | Before | Fixed |
|---|---|---|
| 0.5 rad/s (asked 229 deg) | smooth | 241 deg |
| 0.8 rad/s (asked 367 deg) | 247 deg, jerky, 7 to 13 false tilt warnings | 380 deg, smooth |
| 1.2 rad/s (asked 550 deg) | 348 deg, jerky | 566 deg, smooth |
| 2.0 rad/s (asked 917 deg) | 499 deg, jerky | 943 deg, smooth |
| `turn 90` | 16 deg after 14 s, then the stuck recovery | 90 deg |
| `turn 180` | 14 deg after 14 s, then the stuck recovery | 180 deg |
| `square 60` | not finished after 40 s | closed within 5 mm |

The fix changes 2 firmware files (31 lines added, 4 removed). The older tests only spun at 0.5 rad/s, which is why this
was missed. New tests cover spins of 0.8, 1.2 and 2.0 rad/s, `turn` of 90, -90 and 180, `square 60`, and a slow tight
arc; 7 of these 8 fail on the old firmware. All 245 firmware unit tests pass and the ESP32 build succeeds. Not tried
on a real robot.

## Dead motors (B5): how it notices, and what it allows

A dead motor is dragged along by the others and its encoder still turns. Comparing the measured pack current with the expected sum
does not work: hot healthy motors draw about as much less (0.80 of the sum) as a robot with one dead motor (0.74 to 0.87). So the drive board
nudges one motor at a time by 0.5 A (up, down, down, up, 0.16 s) and looks whether the pack current follows
(`motor_check.h`). The nudges move the robot's speed by about 4 mm/s. All numbers here are Simulated.

| Check | Result |
|---|---|
| Healthy robots in 11 situations (flat, slopes, stones, kerb, spin), hot or mixed motors, restless servos | 0 false alarms in 32 runs |
| Long runs against a simple motor model, 180 h of driving, up to 0.5 A of restless servo current (Assumption) | 0 false alarms; an earlier batch of 180 h had 1 |
| One dead motor, 40 runs | 35 found: half within 7.5 s, the slowest 19 s, with the 1.2 s to count the others. 5 not found in the run (19 to 24 s): 2 on a 20 deg downhill, 3 with hot motors and 0.5 A of servo current |

An earlier version judged each motor by its own few answers only and gave 3 false alarms in 32 runs; the scatter is now taken from all six.

**What it can still do,** every combination of dead motors (left/right mirrored ones once), 4 s at 0.15 m/s or standing after STOP:

| Dead | Climbs 10 deg | Climbs 20 deg | Stands on 20 deg after STOP | After `reset` (Owner, 2026-12-28) |
|---|---|---|---|---|
| 0 | yes | yes | yes | normal |
| 1 or 2 | yes | yes | yes | 0.15 m/s |
| 3 | yes | hardly, or slips back | slips up to 80 mm in 4 s | 0.15 m/s, no climbing over 10 deg |
| 4 | some | no | **rolls away in the worst case, 4.2 m in 4 s** | no driving |
| 5 or 6 | no | no | **rolls away, up to 6.8 m in 4 s** | no driving |

**Found on the way and fixed:** while it waited for `reset` after any fault stop, the wheels were only braked, so on a 20 deg slope the robot crept
back 0.66 m in 5 s. Now the wheels hold their place (under 10 mm). After the e-stop they are still only braked until `reset`, so the
returning power moves nothing. With an empty battery or a silent drive board they are only braked too, so it still creeps then.

What the person does is in [manual_e6/what_to_do.md](manual_e6/what_to_do.md). To check on hardware: that the INA219 really shows a 0.5 A step
behind the drive board's capacitors, and that two motors on one driver are named together.

**Found while rehearsing lesson 4 (Simulated, 2026-12-28):** with 3 or 4 dead motors the first message missed one of them in 9 of 23 runs.
With 4 dead it then allows what is meant for 3, until it names the fourth, within about a second of driving on. **Improved 2026-12-29:** counting for
longer helped little (9 misses in 94 runs became 6 with 2.4 s and 4 with 3.6 s). The cause was that it reported while still in doubt about a wheel. Now
the drive board waits until every driven wheel is known to pull or not, 2 s at most (`motor_check.h`, `kTellScans`). On 96 new cases the first
message missed a motor once instead of 9 times (47 runs with four dead; none with one or three). The price: the stop comes about 1.3 s later (8.6 s on average, was 7.3).
It can still miss one, so the person still reads every new message again (`manual_e6/what_to_do.md`).

## The knee fault at 0: explained, no firmware change needed

The simulator never calibrates its knee sensors, so "fully down" sits at the very end of the sensor's range, where the
firmware rightly suspects a broken wire. After calibrating with `kpot` in the simulator, `knee 0` and `knee 1000` both
work with no fault (Simulated). The real robot is calibrated at commissioning. One thing to check on the bench (S7.5):
that the real sensor does not read within 1 % of its electrical end when the knee is fully down.

## Suggested order (for a teaching robot; proposed 2026-12-25)

1. Done 2026-12-25: the learners and what they should be able to do afterwards (E).
2. Done 2026-12-25: teaching rules for the gaps that have no fix yet (B1 to B4, C1, C2), agreed by the owner, in
   `manual_e6/teaching_rules.md`. They cover the gaps for lessons; they do not close them.
3. When the hardware hold lifts: **one wheel on the bench** (one motor, one motor driver, one Raspberry Pi Pico, the
   bench supply), following stage 2 of `BENCH_2A_STAGES.md`. It tests the numbers that everything else depends on
   (torque, current, heat, encoder) before the board or the frame is ordered. The drive-board firmware expects the brain and
   the servo board, so a small one-wheel Pico program avoids buying those first. Written 2026-12-25, not tried on
   hardware: [BENCH_ONE_WHEEL.md](BENCH_ONE_WHEEL.md).
4. D1, then C1 to C4. Sensing low obstacles, drops and behind (B1 to B3) was decided on
   2026-12-27 (D-048) and works in the simulator; before learners drive the real robot it needs a bench test of the sensors and their
   driver (S5.10 to S5.13; the driver is written, CP-N7), also on dark, shiny and sunlit floors.
5. A9 (`go` over stones) after the tyre grip is measured. A1 to A8 and A10 are done.
