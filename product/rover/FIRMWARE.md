# Rover base firmware: console and self-test (CP-7, D-021)

Code: [`firmware/lib/SalboticsRobot/`](../../firmware/lib/SalboticsRobot/) (the student library: pins, hardware, console,
dashboard; CP-P8), [`firmware/lib/rover_core/src/`](../../firmware/lib/rover_core/src/) (all logic, host-tested) and
[`firmware/src/rover/main.cpp`](../../firmware/src/rover/main.cpp) (the default firmware: 3 lines that call the library). Pin map:
[`BOM.md`](BOM.md). Evidence: **Calculated / Assumption**. Nothing has run on a real board yet; CP-9 tests it on the
prototype and sets the ranges below from measurements.

## Flash and connect

1. USB cable into the board's **COM** port (the UART port, not the one marked USB).
2. `pio run -d firmware -e rover -t upload`, then `pio device monitor -d firmware -e rover` (115200 baud).
3. The robot beeps once and prints `Salbotics robot, SalboticsRobot library 0.1.0. Type help.`

Two packs (D-025): the control pack runs the ESP32 and the sensors, the motor pack the wheels. At start-up the
console prints `Control pack: ok (8.xx V)`, `Motor pack monitor found (INA219 at 0x41, carrier socket U3).` and
`Motor pack: ok (8.xx V)`. With the control switch off the board runs from USB (`Control pack: no battery (USB power
only)`); with the motor switch off the robot stays on and refuses to move (`Motor pack: off (motor switch)`).

## Console commands

**Press Enter on an empty line to stop the motors.** That is the keyboard emergency stop.

| Command | What it does |
|---|---|
| `status` | battery volts and state, encoder totals, wheel rpm, the brain's scan time (last, longest, late scans), counts per wheel turn |
| `watch` | `status` 5 times a second; type `watch` again to turn it off |
| `service` / `service off` | service mode (CP-F6): robot on its stand; `test`, `cal`, `motor` and `strim <us>` only work in it; phones, ROS 2 and sketches may only watch and STOP; `service off` back to manual |
| `test` | self-test (below; service mode); wheels must be off the ground |
| `drive <speed> <turn> [ms]` | drive, -100..100 % of 7.2 V; turn > 0 turns right; runs 1,000 ms by default, 5,000 ms at most |
| `motor <fl\|rl\|fr\|rr> <percent> [ms]` | one motor only (service mode) |
| `rc <speed> <turn>` | for a program or remote: stops if the next `rc` does not arrive within 300 ms |
| `vel <m/s> <rad/s>` | speed control for ROS 2 (`/cmd_vel`): forward m/s, turn rad/s (+ = left); like `rc`, stops if not repeated within 300 ms ([ROS2.md](ROS2.md)) |
| `wstep <rpm> [ms]` | robot on its stand: all 4 wheels' speed loops step to this rpm (20-170, - = back) for 2 s (or `ms`, max 5000) and print `t_ms,target_rpm,fl_rpm,rl_rpm,fr_rpm,rr_rpm,fl_volts` every 20 ms (FYP guide experiment 1, [fyp/EXPERIMENTS.md](fyp/EXPERIMENTS.md)) |
| `zero` | encoder totals to 0 |
| `cal <wheel> <turns>` | counts per wheel turn from a hand turn (below; service mode), saved in the board |
| `stop` | stop |
| `resume` | after a STOP, let a student program (SalboticsRobot sketch) move the robot again |
| `lcal` | line pack: spins 4 s over the line to calibrate the 4 sensors (saved) |
| `lshow` | line pack: raw and 0-1 readings and the line position, 5 times a second |
| `lgo <speed>` | line pack: follow the line at 10-100 %; stops on Enter or when the line is lost for 0.5 s |
| `lpid <kp> <ki> <kd>` | line pack: steering gains, default 1.6 0 0.1 (saved) |
| `go <cm> [speed]` | closed loop (CP-P6): drive straight -300..300 cm at 10-100 % (default 50), holding the heading; stops on the mark |
| `turn <deg> [speed]` | closed loop: turn on the spot, + = left, -720..720 (default speed 40) |
| `square <cm>` | 4 x (`go`, `turn 90`): it should end where it started (the odometry test) |
| `pose` | x, y (cm) and heading (deg) since start or `home`, and whether the gyro is used |
| `home` | pose to 0, 0, 0 here |
| `laser` | FYP Pro: the 3 laser distances, 5 times a second |
| `obst <on\|off>` | FYP Pro: obstacle stop on forward moves (on at start) |
| `spid <kp> <ki>` | wheel speed gains, default 0.02 0.20 (saved) |
| `wifi` | phone dashboard: hotspot name, password, channel and number of phones |
| `wifi <on\|off>` | hotspot on or off (saved; on at first start) |
| `wifi pass <password>` | new hotspot password, 8-32 characters, no spaces, capitals kept (saved) |

## Safety stops

Every stop is immediate: no ramp, and the MDD3A brakes the motors.

| Stop | When | Message |
|---|---|---|
| Keyboard | Enter on an empty line, or `stop` | `STOP: stop command` |
| Command time over | a `drive` or `motor` command reaches its time | none (normal end) |
| Lost link | no `rc` for 300 ms | `STOP: link lost (no rc command for 300 ms)` |
| Motor pack cut-off | below 6.4 V (3.2 V per cell) for 2 s; stays off until the cells read above 7.0 V | `Motor pack: cut-off: motors off, charge the motor cells` + 3 beeps |
| Motor switch off | motor pack below 5.0 V (switch off, fuse blown) | `Motor pack: off (motor switch)`; moves answer `Motors off: motor pack off (motor switch) (0.00 V)` |
| Control pack cut-off | below 6.4 V for 2 s: the ESP32 is about to lose its supply | `Control pack: cut-off: motors off, charge the cells` + 3 beeps |
| Motor pack monitor lost | the INA219 (U3) stops answering for 0.1 s | `STOP: motor pack monitor (INA219, U3) not answering: check it, then restart` + 3 beeps; nothing moves until restart |
| Obstacle (FYP Pro) | a laser sensor sees something closer than 120 mm + 0.4 s of travel on a forward move (side sensors: 70 % of that) | `STOP: obstacle 180 mm ahead (front sensor)` + 2 beeps |
| Phone STOP | the STOP button on any connected phone | `STOP: STOP pressed on a phone` |
| Phone gone | the driving phone disconnects while the robot moves; or its drive pad lines stop for 300 ms (lost link) | `STOP: the driving phone disconnected` / `STOP: link lost (no rc command for 300 ms)` |
| Move time-out | a `go` or `turn` takes more than twice its planned time + 2 s | `STOP: move timed out: a wheel stuck, or the floor too slippery` |

Below 6.8 V for 2 s on either pack the robot beeps every 5 s and keeps driving (`Motor pack: low: charge the
motor cells soon` / `Control pack: low: charge soon`). Without an INA219 (an older carrier) the robot says so at
start-up and the motors follow the control pack reading, as before D-025.

**Motor pack current (D-025):** the INA219 reads the 0.01 ohm shunt R11 (1 mA per count, +-32 A range; logic in
`rover_power.h`, host tests `test_rover_power`). `status` shows `control 8.05 V (ok) | motors 7.92 V 0.42 A (ok)`;
the phone dashboard, the CSV log (`motor_a`, `control_v` columns) and the ROS 2 `battery_state` (voltage and current
of the motor pack) carry it too. `kMotorCurrentScale` in `rover_config.h` is set from a multimeter at CP-9.
Short dips during motor starts (under 2 s) do not trip anything.

**Motor voltage cap:** the motors are 6 V parts on a 2S battery (8.4 V full), so the firmware never gives them more
than 7.2 V on average: the PWM duty is at most 7.2 V divided by the measured motor pack voltage (86 % on a full
pack). Starts are soft: 0 to 7.2 V takes 0.5 s.

## Self-test

Put the robot on its stand (wheels off the ground), type `service`, then `test`, and watch each wheel as the
console names it (`service off` afterwards).
It starts after 3 s; any key cancels it. Each motor runs alone at 3.6 V, forward and then reverse, for 1 s
(0.4 s to spin up, 0.6 s measured). The test takes about 11 s.

| Check | Expected (Assumption until CP-9) | Why this range |
|---|---|---|
| motor pack at rest | 6.4 to 8.5 V | 2 cells between cut-off and full, plus 0.1 V for measuring error |
| each wheel, forward | 60 to 140 rpm | 170 rpm motor x 3.6 V / 6 V = 102 rpm (Calculated), +-40 % until measured |
| each wheel, reverse | -140 to -60 rpm | same |
| motor pack under load | not more than 0.8 V below the rest voltage | one motor at 3.6 V should barely load 2 good cells |

Example line: `PASS  front-left forward        101.8 rpm (expected 60.0 to 140.0 rpm)`. It ends with
`SELF-TEST PASS: 10 of 10 checks passed` (1 long beep) or `SELF-TEST FAIL` (3 short beeps).

### Fault cards (printed as `fix:` under a failed line)

| What the test saw | Likely cause | Fix |
|---|---|---|
| No battery | switch off, cells flat or missing, fuse blown | switch on, check cells and fuse; motor tests are skipped |
| Battery low | cells under 3.2 V each | charge both cells to 4.2 V |
| Battery high | wrong divider resistor | 100k on top, 33k to ground |
| No counts | motor not turning (wires, driver, power), or encoder not powered | if the wheel did not turn: motor wires and driver; if it turned: encoder 3.3 V, GND, A, B |
| Wrong wheel moved or counted (names the other wheel) | motor or encoder cables of two wheels swapped | watch which wheel turns; swap the cables back |
| Counted backwards | motor wires reversed, or encoder A and B reversed | wheel turned backwards: swap the 2 motor wires at the driver; wheel turned forwards: swap encoder A and B |
| Another wheel counted too (names it) | encoder wires crossed or touching between two ports | check the encoder cables of both wheels |
| Too slow | wheel rubbing, stiff gearbox, loose coupler, or wrong counts-per-turn | free the wheel; run `cal` |
| Too fast | 280 rpm motor fitted, or wrong counts-per-turn | check the motor label; run `cal` |
| Battery dropped too far | weak cells, loose battery wire, poor fuse holder contact | charge or replace cells; tighten the battery wiring |

## Counts per wheel turn (`cal`)

The encoder gives 11 pulses per motor turn (Assumption), the firmware counts 4 edges per pulse, and the gearbox
ratio of the 170 rpm motor is assumed to be 34, so the default is 11 x 4 x 34 = 1,496 counts per wheel turn.
Measure it once per robot:

1. Mark the wheel and the bracket with a pen; type `service` (robot on its stand).
2. Type `zero`.
3. Turn that wheel forward by hand exactly 10 turns.
4. Type `cal fl 10` (use the wheel you turned). The board saves the result and keeps it after power-off.

Accepted range: 200 to 20,000 counts per turn; anything else is refused, with the counts it saw.

## Host tests

`pio test -d firmware -e native -f "test_rover_*"`: 50 tests in five groups. They run in CI on every push.
- **drive:** skid-steer mixing, 7.2 V cap, MDD3A pins, soft start, motion hold, lost link, millis wrap,
  calibration.
- **battery:** divider, low warning, latched cut-off, short sag, USB only, switch-on reading.
- **self-test:** a simulated robot, healthy and with each wiring fault in the table above.
- **console:** commands, bad numbers, CR/LF line endings, line pack commands.
- **line (CP-10):** calibration and polarity, weighted position, lost-line stop, ADS1115 config word, and a
  simulated robot following the printed oval track both ways (lap 13.6 s at 40 %, Assumption).

## Closed-loop moves (CP-P6)

Logic in `rover_speed.h`, `rover_odom.h`, `rover_motion.h` and `rover_tof.h`; host tests in
`firmware/test/test_rover_motion` and `test_rover_tof`.

- **Speed control:** each wheel has its own PI loop on rpm, with feedforward (volts = rpm / 28.3 plus a 0.6 V start
  kick, Calculated from the 6 V 170 rpm motor and an Assumption for friction). The PI part covers load and battery
  sag. Top wheel speed on the floor about 173 rpm, 0.59 m/s (Assumption: 85 % of no-load).
- **Odometry:** left and right distance from the 4 encoders; heading 98 % from the IMU's gyro and 2 % from the
  encoders. Skid steering scrubs the wheels sideways in a turn, so the encoders over-count turns by a floor-dependent
  factor (1.5x assumed). The gyro's offset is re-learnt whenever the robot stands still: **keep it still for a
  second after start-up.**
- **Moves:** `go` ramps up at 0.5 m/s², cruises, ramps down to arrive at 0 speed, and steers to hold the start
  heading; `turn` does the same on the heading. Both finish on position (5 mm, 1.5 deg), never on time.
- **Simulated square (host test, 50 cm sides, 4 turns):** with the gyro the robot ends 2 mm from its start and
  0.3 deg off; on encoders only it ends 250 mm away and 39 deg off, because the simulated floor skids 1.7x while
  the firmware assumes 1.5x. Plant numbers are Assumptions until CP-9 on a real floor.
- **Laser sensors:** at start the firmware holds sensors 1 and 2 off (GPIO 0 and 3 pulled low), gives each sensor
  its own address in turn (0x2A front, 0x2B front-left, 0x2C front-right; 0x29 stays free for the floor sensors) and then only reads a sensor when it has a
  new result, so the scan never waits. A median of 3 readings ignores single bad echoes.
- **Floor sensors (Explorer 6 v1.1, `grid on`):** before the lasers start, the firmware closes the floor sensors' hub, so nothing else
  answers at 0x29. Then it loads each VL53L5CX's program (about 9 s for four) and reads them in short pieces, 2.5 ms of the loop at most.
  Not tried on a real sensor: [E6_GRID_SENSOR.md](E6_GRID_SENSOR.md).
- **Host tests on Windows:** see [`firmware/tools/zigcc/README.md`](../../firmware/tools/zigcc/README.md).

## Phone dashboard (CP-P7)

Page source `firmware/web/dashboard.html` (embedded by `firmware/web/embed.py`), server `firmware/lib/SalboticsRobot/src/web_server.cpp`
(ESP-IDF's built-in web server, Apache-2.0: no extra library), logic `rover_web.h`.

1. At start the console prints `Phone dashboard: join Wi-Fi Salbotics-AB12, password ...`. The name ends with the
   board's MAC address and the 8-letter password is made from it, so every robot is different (no 0/O or 1/l/I).
   Robots spread over Wi-Fi channels 1, 6 and 11.
2. Join that Wi-Fi on the phone and open `http://192.168.4.1`. No app and no internet are needed.
3. Tap **Take control**. The first phone to ask drives; other phones watch the same live data and can only press
   **STOP**. Control passes on when the driver taps **Release control** or disconnects.

The page has a drive pad (hold and drag; letting go stops; its Top speed opens at 45 %; it sends `rc` 20 times a second, so a lost link stops the
robot within 300 ms), STOP, `go` / `turn` / `square` / `home` buttons, live graphs (wheel rpm, battery, line
position, laser distances), the pose and its path, gain sliders for the wheel speed and line follower (saved on the
robot), the obstacle-stop switch, and **Download log.csv**: the last 10 minutes of the same data, 10 rows a second
(PSRAM; 2 minutes if the board has none). Not from a phone: the self-test, single motors, `cal`, servo trim
(`strim`) and Wi-Fi settings.

**Forklift from the phone (CP-F1 firmware, CP-F2 card):** a **Forklift** card, hidden until the telemetry shows
a lift or a bogie: fork height and bar, lift state, loop, load (with the lasers) and bogie angle; **Home**, presets
**Down** 0 mm, **Carry** 20 mm (above the 10 mm soft-stop height), **Top** 78 mm, and a 0-78 mm slider that sends
one `fork <mm>` when let go. Height controls stay off until homed and on phones without control. `fhome` and `fork <mm>` are allowed
from the phone that has control. STOP on any phone stops the lift, and so does the driving phone disconnecting or
releasing control while the lift moves. Lift messages (`Lift: forks homed ...`, `Lift refused: ...`, faults) also
reach every phone as the note. Telemetry adds `"lift"`: `null` without a forklift, else
`{"h": mm or null until homed, "homed", "loop": 1 closed, "load": 0 / 1 or null without the lasers, "st": state}`
(states: absent, locked, not homed, homing down, homing up, idle, moving, backing off, fault), and `"bog"`: the
bogie angle in deg or `null`. `log.csv` adds `fork_mm`, `load`, `bogie_deg`, empty when that part is missing.

## Student library (CP-P8)

[`SalboticsRobot`](../../firmware/lib/SalboticsRobot/README.md): `robot.go(50)`, `robot.turn(90)`, `robot.drive()`,
`robot.distance()`, `robot.x()`, `robot.logToSerial()` and more (owner's choice: blocking moves for beginners,
`startGo()` + `busy()` for advanced students). Works in the Arduino IDE (zip from
`python firmware/tools/make_arduino_zip.py`) and PlatformIO. Six examples: SquareDrive, WallFollow, ObstacleAvoid,
LineFollow, DataLog, Dashboard; CI builds every one (`firmware/tools/build_examples.py`). A person's STOP pauses
the student program until `resume`, so a `loop()` that keeps calling `drive()` cannot restart the robot.


## Forklift steering (CP-S4, D-024)

Logic in `rover_steer.h` (host tests `firmware/test/test_rover_steer`, 8 tests); wired into the library in
`SalboticsRobot.cpp`. At start-up the robot looks for the forklift pack's PCA9685 servo board on carrier plug J14
(I2C 0x40). If it answers, the console says "Forklift steering found" and the robot steers instead of skidding:

- **Kinematics:** the front wheels are a fixed axle, so the robot turns about a point on the front axle line. For a
  forward speed v and turn rate w the bogie points along the kingpin's motion (angle = atan2(-312 mm x w, v));
  v = 0 gives +-90 deg, a pivot about the front axle's centre. The 2 front wheels run at v -+ w x 100 mm, the 2
  bogie wheels at the kingpin's speed along the bogie -+ (w + the bogie's own turn rate) x 100 mm, so no wheel
  scrubs.
- **Coordinated swing:** the servo moves at 120 deg/s (Assumption). While the bogie is more than 20 deg from where it
  must point, the body waits (front wheels still) and the rear motors roll the bogie round at the servo's rate, so
  the servo only holds the angle (CP-S3: 0.66 kg·cm instead of 9.72, with D-025's control pack). The body speeds up as the bogie lines up.
- **Every move steers:** `go`, `turn`, `vel` (ROS 2) and the planner keep their meaning; `drive()`, `rc` and the
  console `drive` become closed-loop on the steering geometry. `turn` pivots about the front axle, not the body
  centre. Wheel speeds stay under the top speed by slowing the body, never the bogie's roll.
- **Odometry:** from the 2 front wheels over the real 200 mm track (no skid factor) plus the gyro; the body centre
  also slides sideways when the robot pivots about its front axle.
- **Safe stops:** any stop holds the bogie exactly where it is (it must not swing while the wheels are braked). If
  the servo board stops answering for 0.1 s, the robot stops and refuses to move until it is restarted.
- **Start-up:** the servo centres the bogie at power-on, dragging the tyres once: straighten the bogie by hand
  before switching on. Bench checks (CP-9): trim `kServoCentreUs` for a straight bogie and check `kSteerServoSign`
  (a longer pulse must turn the bogie left); both are Assumptions in `rover_config.h`.
- Student library: `robot.hasSteering()`, `robot.steeringAngle()`; `status` prints the bogie angle.
- **Servo trim (CP-S7):** `strim` shows the centre pulse and direction; `strim 1520` moves the centre (1300-1700 us),
  `strim 1520 -1` also flips the direction. Saved in flash, so no re-upload; the `rover_config.h` values are only the
  first defaults.
- **Heartbeat (CP-S7):** the servo board is written on every change and at least every 0.2 s, so a lost board stops
  the robot within about 0.3 s even when it drives straight.

## Who is in charge: modes (CP-F6)

Logic in `rover_modes.h` (host tests `firmware/test/test_rover_modes`). Five modes, named after the real ones
(VDA 5050 operating modes, ISO 3691-4; study `study/FORKLIFT_MODES.md`, owner 2026-11-14):

| Mode | Who is in charge | What works |
|---|---|---|
| start-up | nobody: checks after power-on | status, STOP |
| manual | a person: console, phone, ROS 2, a sketch | everything except the bench commands |
| auto job | the robot runs a pick-and-drop job (CP-F7) | STOP, pause, take over; no moves from anyone else |
| taken over | a person drives in the middle of a job; the job waits (CP-F7) | like manual; `job resume` hands back |
| service | a person at the bench, console only | `test`, `cal`, `motor`, `strim <us>` too; phones, ROS 2 and sketches only watch and STOP |

`service` needs the robot standing (wheels and forks still); refused commands print `Refused: <why>.` and reach the
phones as the note (any key still stops a move). The mode is in `status` (`| mode manual`), the telemetry
(`"opm"`), `log.csv` (`op_mode`) and the ROS 2 bridge (`Telemetry.op_mode`).

## Off-road pack: chassis, tilt and slip (CP-O3, D-026)

Logic in `rover_chassis.h` (host tests `firmware/test/test_rover_chassis`).

- **Chassis:** `chassis` shows the active one; `chassis offroad` / `chassis std` (service mode, saved) switch the wheel
  size (65 / 100 mm), the speed per volt (170 / 77 rpm gearbox at 6 V) and the default counts per wheel turn
  (1,496 / 3,432). Everything that turns rpm into m/s (speed loop, odometry, moves, `wstep`'s limit, the self-test's
  rpm window) uses it; each chassis keeps its own `cal` value. Off-road top speed about 0.41 m/s. After switching:
  `cal` and `test` again.
- **Tilt guard (FYP Pro IMU):** the accelerometer's gravity direction while standing after start-up is "level"; the
  tilt is the angle from it (filtered over 0.2 s, so the IMU may be mounted any way and a bump does not trip it).
  `Tilt warning: ...` and one beep at 20 deg (the off-road slope target); at 30 deg a move stops with
  `STOP: tilted 31 deg: rollover guard (stop at 30 deg)` and 3 beeps (the off-road robot tips at 45.5 deg at the
  earliest, `sim/offroad_check.py`). It works on every robot with the IMU. The stop is edge-triggered: you may drive
  away (downhill) again.
- **Wheel slip (warning only):** a wheel 30 % and 20 rpm faster than its partner on the same side, or (with the IMU)
  the encoders' turn rate 0.5 rad/s away from the gyro's, for 0.5 s: `Wheel slip: rear-left.` / `... the turn.`
- `status` adds `| tilt 4 deg (ok)`, `| slip 0x02`, `| chassis offroad`; telemetry `"tilt"` (null without the IMU),
  `"tst"`, `"slip"` (bits fl, rl, fr, rr, turn), `"chas"`; `log.csv` `tilt_deg`, `slip`; the phone shows a tilt chip
  (amber at the warning, red at the stop) and a slip chip; the ROS 2 bridge reads them; sketches
  `robot.tiltDegrees()`, `robot.wheelSlip()`.

## Keep moving: traction control and tipped over (CP-T1)

Logic in `rover_chassis.h` (`traction_limit`, `TipLock`; host tests in `test_rover_chassis`). Every wheel has its
own motor and speed loop, so a wheel that loses its grip or hangs in the air does not take drive from the others.

- **Traction control** (`traction` shows it, `traction on|off`, saved; on at first start): each scan, a wheel
  driven faster than its partner on the same side by more than 15 % + 10 rpm is slowed to that, so it stops digging
  in and wasting the motor pack. Not during the self-test, and not with the forklift's steered bogie (its rear
  wheels run off the front ones on purpose). `status` adds `| traction off` when it is off.
- **Tipped over** (FYP Pro IMU): above 60 deg from level the robot lies on its side or roof:
  `STOP: Tipped over: set me back on my wheels`, 3 beeps; the motors and the lift stay off, moves (console, phone,
  sketches, `job`) are refused with `Refused: tipped over: set me back on my wheels.` until it has been under 30 deg
  for 2 s (`Back on its wheels: moves allowed again.`); an Auto job fails (`tipped over`). `status` shows
  `| TIPPED OVER`.

## Keep moving: stuck and freeing itself (CP-T2)

Logic in `rover_stuck.h` (`StuckDetector`, `Recovery`; host tests in `test_rover_stuck`, on a simulated robot).
The encoders alone would say a robot with spinning wheels is moving, so stuck is read from other signs:

| Sign | Means | Needs |
|---|---|---|
| Stalled: every driven wheel gets 3 V or more but turns under 3 rpm, for 1 s | against a wall, wedged | every robot |
| No progress: the encoders count 10 cm forward, the front laser distance changes under 4 cm | beached on a hump, or dug in | FYP Pro lasers, something within 1.2 m ahead |
| No turn: the wheels turn the robot 30 deg, the gyro sees under a quarter of it | dug in while turning | FYP Pro IMU |
| Timed out: a go or turn takes twice its planned time + 2 s | any of these | every robot |

Thresholds are Assumptions (the 10 cm is the owner's) until the bench test. On the forklift the middle front laser
looks at the load, so only the two outer ones count. On Explorer 6 only the middle one counts: the outer ones look 45 deg
out, and beside a wall their distance stays the same while the robot drives well (E6_GAPS A11). Not checked in the self-test or service mode.

- **The robot driving itself** (`go`, `turn`, `square`, a sketch's moves, line following, the Auto job) tries to
  free itself, up to 3 times: `Stuck: <sign>. Try 1 of 3: back 10 cm, aim 20 deg left, carry on.`. Each try backs
  off 10 cm, aims 20 deg off the planned heading (left, right, left; a `go` only: a turn has its own target and
  the line sets the heading), carries on with the rest of the move measured along its planned line, then turns
  back to the planned heading. Stuck again during any of it is the next try. Freed: `Free again (try 2): carrying
  on.` (line following: after 5 s of following). After 3 tries: `Stuck: help me (<sign>; 3 tries did not free it).`,
  3 beeps, the move ends as not done; an Auto job goes retriable (`job resume` once it is free). `status` shows
  `| stuck: try 2 of 3` meanwhile. A key, STOP or a new move ends the recovery.
- **A person driving** (phone pad, `drive`, `rc`, ROS 2, a sketch's `drive()`): no recovery. The wheels stop so they
  do not dig in: `Stuck: <sign>: wheels stopped. Drive another way (back off or turn).`, 1 beep.

## Forklift Auto job (CP-F7)

Logic in `rover_job.h` (host tests `firmware/test/test_rover_job`: a simulated robot runs whole jobs). A step chain
with the VDA 5050 job states (study `study/FORKLIFT_MODES.md`, owner 2026-11-14):

`home` (if not homed) -> `lower` (forks 0) -> `approach` (up to the approach distance at 25 %, creeping near the
box; stops when `load yes`) -> `lift` (to Carry, 20 mm; the box must still read `load yes`) -> `back out` (15 cm)
-> `turn` -> `carry` (drop distance) -> `drop` (forks 0) -> `withdraw` (20 cm back; `load no`) -> done.

- **Start:** `job` (saved settings) or `job <approach cm> <turn deg> <drop cm>` (10-100, -180..180, 0-100; saved).
  Needs the forklift, the motors on and the robot standing; the mode goes to **auto job** (phones, ROS 2,
  sketches and the console's moves are refused). A beep and 2 s before the first move (start warning).
- **Obstacle** (a side laser, forward steps): **paused**, wheels stopped; it carries on (beep, 2 s) once the way has
  been clear for 3 s, from where it stopped. Still blocked after 30 s: **retriable**, waits for `job resume`.
- **Person:** `job pause` (retriable: waits for `job resume`); `job take` or touching the phone's drive pad:
  **taken over** (mode taken over, the person drives); `job resume` (robot standing) restarts the current step from
  where the robot now is. `job stop`, Enter, STOP on a phone, or any stop with a reason (battery, servo board) ends
  it (**stopped**). The driving phone disconnecting pauses it (retriable).
- **Checks with the lasers:** no box by the end of the approach, the box gone after the lift or during the carry,
  or still on the forks after the withdraw: **failed** + 3 beeps. Without the lasers the job runs open-loop (the
  approach drives the whole distance) and says so at the start.
- **Phone (CP-F8):** the Forklift card's **Auto job** part shows the mode and the job's step and state, the three
  settings (filled from the robot's saved ones), **Start job** (sends `job <a> <t> <d>`; manual mode, no job
  running), **Pause**, **Resume**, **Take over**, **Stop job**, each enabled only when the job's state allows it;
  the lift buttons are off during a job. Telemetry `"job"`: `null` without a lift, else
  `{"a", "t", "d", "step", "st"}`. Phones may send `job` (driver lock, as every move); `service` stays console-only.
- While the job runs, `job ...`, `status`, `help`, `laser`, `watch` and `pose` do not count as "any key stops";
  `status` adds `| job carry (running)`. Every change prints `Job: <note> (step ..., state)` and reaches the phones.

## Forklift lift and load (CP-S7)

Logic in `rover_lift.h` (host tests `firmware/test/test_rover_lift`, 15 tests). The H-bridge (MX1508 / DRV8833
class) is on pack header GPIO 41 / 42; the four drive motors use all 8 LEDC PWM channels, so the lift uses the
ESP32-S3's sigma-delta outputs (20 kHz), capped at an average 6 V from the motor pack's voltage. The two limit
switches, normally closed and in series, are on GPIO 47 with the pull-up on.

- **Found at start:** the loop reads closed: `Forklift lift found (limit loop closed): type fhome before fork.` If it
  reads open while the steering board answered (the forklift is fitted), the lift **locks** (owner): the forks were
  left on a switch or a wire is loose; wind them off by hand and restart. Open with no steering board: no forklift.
- **`fhome`:** lowers until the loop opens (bottom switch), then lifts until it closes again: that is 0 mm, the rest
  position just above the switch, so the loop reads closed at the next power-on.
- **`fork <mm>`:** 0-78 mm (2 mm short of the top switch), after `fhome`. No encoder: the height is counted from the
  run time at 10.4 mm/s (Calculated at 6 V; `kLiftMmPerS`, measure at CP-9). If the top switch opens first, the lift
  backs off until it closes and calls that the top (80 mm); if the bottom one opens on the way down, it homes again.
- **Stops:** the loop opening while standing, or not closing again within 2 s of backing off, is a loose wire:
  `Lift: the limit loop stays open: a switch wire is loose` + 3 beeps. Any run over 12 s stops (the N20's stall
  current is over the driver's rating). Every stop with a reason (Enter, STOP, battery, obstacle) stops the lift; the
  self-locking screw holds the load.
- **Soft stops with the forks raised:** above 10 mm, the normal end of a `drive` or `rc` ramps the wheels down
  (at most 0.5 s) instead of braking at once, so a load does not slide off (FORKLIFT.md rule 1). Safety stops are
  still immediate.
- **Load and obstacles (owner):** with the forklift, the front laser rides on the fork carriage and only senses the
  load: `load yes` once it reads under 90 mm for 0.5 s. The forward obstacle stop then uses the two 45 deg side
  lasers only, so the robot can drive up to a box (a thin post dead ahead between their beams is not seen).
- **Safety locks (CP-F5, owner, from `study/FORKLIFT_MODES.md`):** lift only when stopped: a `fork` / `fhome`
  while the wheels turn waits (`Lift waits: the robot is still moving ...`) and runs once every wheel is under
  5 rpm; a move while the forks run waits (`Waiting for the lift: ...`; one of each is kept, the newest wins; a
  stop with a reason drops both; a sketch's `liftTo()` waits up to 3 s for the wheels, then refuses). Above
  20 mm (`kCarryMm`) top speed and turn rate are 50 % in every move (`go`, `turn`, `drive`, the phone pad, `vel`).
  With the lift fitted and the front laser under 300 mm (a load ahead or on the forks: the front obstacle check is
  blind) forward speed creeps at 0.14 m/s (`kCreepMps`, Calculated from Assumptions, check at CP-9). A capped `go`
  does not time out (the planner counts progress-equivalent time).
- `status` adds `| fork 42 mm, loop closed, load no`. Student library: `robot.hasLift()`, `robot.homeLift()`,
  `robot.liftTo(mm)`, `robot.forkHeight()`, `robot.hasLoad()`.
- Bench checks (CP-9): `kLiftUpSign` (the forks must go down during `fhome`), `kLiftMmPerS` (time 78 mm), the
  H-bridge at 20 kHz pulses, `kForkLoadMm` with a real box.
