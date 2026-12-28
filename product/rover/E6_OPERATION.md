# Explorer 6: what the firmware does today (CP-V5, CP-V8a, CP-V8b)

Six flowcharts trace exactly what the firmware does, step by step, from the source. They describe the code as it is,
not as it should be. Every choice someone made on the owner's behalf is marked **?Qn** and listed in section 7 with
the value CP-V5 found and its evidence label; the owner's answers (D-045, 2026-12-05) are in its last column.
Section 8 lists what D-040 asks for and where it stands.

Charts 1, 2, 4 and 5 were redrawn on 2026-12-06 to the CP-V8a code (the D-042 and D-045 stops, latches and
permissives, `rover_safety.h`). Charts 3 and 6 were redrawn the same day to the CP-V8b code (the four surface setups,
`rover_setups.h`, and the six-wheel stuck detector). The setups themselves: `E6_MOTION.md`.

Two computers run Explorer 6:

- **Brain**: ESP32-S3, `firmware/lib/SalboticsRobot/src/SalboticsRobot.cpp` (Arduino), scan at 50 Hz. It runs the
  shared robot library: the same code drives the kit robots, so the six-wheel chassis is one setting (`chassis`,
  saved, value 3). The brain still thinks in a four-wheel "virtual skid robot" (FL, RL, FR, RR) and turns that into
  six wheel speeds and four corner angles for the drive board (`r2_output`).
- **Drive board**: RP2040, `firmware/drive_board/main.cpp` (pico-sdk) around `firmware/lib/rover_core/src/drive_core.h`
  `Board::step()`, scan at 100 Hz. It runs the six speed loops, the knees and the drive-side faults.

They talk over one UART (J18, 460800 baud, `drive_link.h`): Drive frames brain to board each brain scan, Status frames
board to brain at 100 Hz, Config frames at start-up, on change and every 2 s.

Nothing here has run on Explorer 6 hardware (it is not built). The logic is covered by host tests
(`firmware/test`).

## 1. Power-up and self-test

```mermaid
flowchart TD
  subgraph DB["Drive board: main()"]
    D1["PWM lines up first: MDD3A inputs low = braked<br/>(10 k pull-downs hold them until here)"] --> D2["ADC, UART, I2C, PCA9685 (a failed write -> kOutputFault), encoders"]
    D2 --> D3["Config = built-in defaults<br/>(4480 counts, 1500 us centres...)"]
    D3 --> D3W{"Restarted by the<br/>hardware watchdog?"}
    D3W -- yes --> D3F["kOutputFault until the brain's STOP"]
    D3W -- no --> D3A
    D3F --> D3A["Arm the watchdog: 100 ms"]
    D3A --> D4["100 Hz loop starts. No Drive frame yet:<br/>wheels braked, servos limp ?Q3,<br/>knees stopped"]
  end
  subgraph BR["Brain: core_setup()"]
    B1["Motor pins 0, encoders"] --> B2["Read saved settings: chassis, gains,<br/>trims, Wi-Fi (Preferences 'rover')"]
    B2 --> B3["I2C: INA219, line pack, IMU, lasers,<br/>steering board - each found or not, printed"]
    B3 --> B4["Six-wheel: load r2cfg and the self-test flag,<br/>open J18, send Config; knees HOLD until 'knee' ?Q2;<br/>reset needed (set at power-up)"]
    B4 --> B5["Wi-Fi access point (phone page)"]
    B5 --> B7["One beep. 50 Hz scan starts, mode Start-up"]
  end
  B4 -.->|"Config frame"| D4
  B7 --> G{"Every scan: drive board answering<br/>and IMU found? ?Q1"}
  G -- "no" --> GW["Stay in Start-up; the reason on every phone<br/>('waiting for the drive board', 'IMU not found')"]
  GW --> G
  G -- "yes" --> GL{"Any laser found?"}
  GL -- no --> GN["Warning on every phone;<br/>obstacle stop OFF"]
  GL -- yes --> M
  GN --> M["Mode: Manual"]
  M --> R{"'reset' on the console or<br/>Reset on the phone?"}
  R -- "refused: board silent or<br/>motor power still off" --> R
  R -- yes --> RD["Motion allowed"]
  RD --> S{"Owner types 'service', then 'test'<br/>(robot on its stand)"}
  S --> T["Six-wheel self-test (rover2.h WheelTest):<br/>each wheel forward, then back, at 40 rpm ?Q20"]
  T --> TC{"Right sign, within 30 %,<br/>the other five under 5 rpm?"}
  TC -- "all 12" --> TP["SELF-TEST PASS, one long beep;<br/>the flag cleared and saved"]
  TC -- "any fails" --> TF["FAIL with a hint per wheel; 3 beeps;<br/>the flag set and saved ?Q21"]
  TF --> TX["Motion refused (Service bench work and knee moves excepted)<br/>until a later test passes, across restarts"]
```

`service` also works in Start-up, so bench work can start before the gate passes; `service off` goes back to Start-up
until it has.

Traced to: `drive_board/main.cpp` `main()`, `pca_init()`; `drive_core.h` `Board::watchdog_restart()`;
`SalboticsRobot.cpp` `core_setup()`, `r2_setup()`, `scan()`; `rover_safety.h` `start_wait()`, `ResetLatch::reset()`;
`rover_modes.h` `ModeMachine::started()`, `ModeMachine::enter_service()`; `rover2.h` `WheelTest`;
`SalboticsRobot.cpp` `r2_output()` (runs the test).

## 2. Who is in charge: the mode state machine

```mermaid
stateDiagram-v2
  [*] --> StartUp
  StartUp --> Manual: six-wheel - drive board answering and IMU found ?Q1 (other chassis - setup() finished)
  StartUp --> Service: 'service' (bench work before the gate)
  Service --> StartUp: 'service off', gate not passed yet
  Manual --> Service: 'service', wheels still, lift idle
  Service --> Manual: 'service off' (stops everything)
  Manual --> AutoJob: job start (forklift only; refused on the six-wheel)
  AutoJob --> TakenOver: a person drives
  TakenOver --> AutoJob: job resume
  AutoJob --> Manual: job done, failed or STOP
  TakenOver --> Manual: job stopped
```

| Mode | Console | Phone / ROS 2 | Student sketch | Bench commands (`test`, `cal`, `motor`, setting `strim`, `ctrim`, `azero`, `bpid`, `kpot`, `kstroke`) |
|---|---|---|---|---|
| Start-up | STOP, status, help, settings shown, `service` | watch, STOP | no | no |
| Manual | everything but bench | drive | drive | no |
| Service | everything | watch, STOP | no | yes |
| Auto job | no motion | watch, STOP, pause | no | no |
| Taken over | drive | drive | drive | no |

STOP is accepted in every mode, from every source. The six-wheel settings change only in Service; shown without a
value they work anywhere ?Q22. `knee` moves work in Manual and Service.

On the six-wheel, four interlocks sit in front of every command that moves something, in every mode:

| Interlock | Refuses | Cleared by |
|---|---|---|
| Reset needed (power-up, motor power off) | every move, knee moves too | `reset` / phone Reset, with the board answering and the pack over 5 V |
| Tilt held (over 30 deg) | everything but `rc` and `vel` (the phone pad), which are capped at 20 % and go only the way off the tilt | the tilt under 27 deg |
| Self-test failed (saved) | every move except `test`, `motor` and `knee` in Service | a self-test that passes |
| `job` | always: "no Explorer 6 job yet" | - |

Traced to: `rover_modes.h` `ModeMachine`, `is_bench_cmd()`, `console_allows()`, `remote_may_move()`;
`rover_safety.h` `motion_refused()`; `SalboticsRobot.cpp` `handle_line()`.

## 3. Brain scan, 50 Hz

```mermaid
flowchart TD
  A(["scan(), every 20 ms ?Q4"]) --> P["Control pack (GPIO divider) and motor pack<br/>(from the drive board's Status, scaled 3S -> 2S) ?Q8"]
  P --> PO{"Motors allowed?<br/>(packs OK or Low)"}
  PO -- no --> PS["all_stop(reason): wheels, knees hold,<br/>job ends, 3 beeps"]
  PO -- yes --> R["r2_poll: read Status frames; STOP on a stall,<br/>knee, output or reversed-wheel fault;<br/>resend Config every 2 s ?Q19"]
  PS --> R
  R --> V["Rebuild the four virtual wheels' speed<br/>from the six measured ones"]
  V --> SW{"Start-up still waiting?<br/>(drive board, IMU)"}
  SW -- yes --> SWM["'Start-up: ...' message; no motion"]
  SW -- no --> FM
  SWM --> FM
  FM["Floor rule: a front laser reading at 90 % of the<br/>floor distance (knee height) or further = nothing there.<br/>Stall time changed (crawl on/off)? Config again"]
  FM --> I["IMU: gyro bias (learned at rest), odometry,<br/>tilt and slip, tilt hold (section 5)"]
  I --> H{"Held? reset needed, self-test failed,<br/>or tilt hold"}
  H -- "yes, a program drives" --> HS["all_stop: a program may not move now"]
  H -- "no, or a person drives" --> W
  HS --> W
  W{"What drives?"}
  W -- "self-test" --> WT["WheelTest: one wheel at a time"]
  W -- "go / turn / square" --> WP["Planner -> wheel speeds"]
  W -- "vel (phone, ROS 2)" --> WV["Twist -> wheel speeds (x 0.2 in a tilt hold);<br/>obstacle check ahead, not in Kerb ?Q10"]
  W -- "rc / drive / motor / sketch" --> WO["Percent -> volts;<br/>obstacle check ahead, not in Kerb ?Q10"]
  WP --> G
  WV --> G
  WO --> G
  G{"Hold timer still running?<br/>rc 300 ms, drive 1 s ?Q6"}
  G -- "ran out, rc" --> GL["all_stop('link lost')"]
  G -- "ran out, other" --> GS["all_stop (no reason)"]
  G -- yes --> T{"Tipped (over 60 deg)?"}
  T -- yes --> TZ["volts to 0"]
  T -- no --> ST["Stuck detector (section 6)"]
  ST --> SC["Setup speed cap: the faster virtual side at most<br/>the setup's speed; Flat over 12 deg: 0.25 m/s + warning"]
  TZ --> SC
  SC --> KW{"Kerb?"}
  KW -- no --> CR
  KW -- yes --> KC["Under 450 mm: 'Kerb close: keep straight' (once)"]
  KC --> KG{"Forward, front wheels not yet touching,<br/>tilt unknown or over 13.7 deg?"}
  KG -- yes --> KZ["volts to 0; 'Forward refused ... back off' (once)"]
  KG -- no --> CR
  KZ --> CR
  CR{"Tilt hold?"} -- yes --> CRC["each wheel at most 20 % of full volts,<br/>only the way off the tilt (nose up: reverse)"]
  CR -- no --> RA
  CRC --> RA
  RA["Soft-start ramp, 14.4 V/s ?Q7"]
  GL --> RA
  GS --> RA
  RA --> K["r2_output: virtual left / right -> Rover2::step with the<br/>setup's steering (spin / arcs only / straight only):<br/>corner angles, six wheel rpm, align pause ?Q11,<br/>traction ?Q12, brake flag, knee target"]
  K --> F["Drive frame to the drive board"]
  F --> L{"Drive board answered in the last 200 ms? ?Q5"}
  L -- no --> LS["all_stop('drive board not answering')"]
  L -- yes --> E(["end of scan"])
  LS --> E
  WT --> RA
```

The kerb gate counts the front wheels as touching when the middle front laser reads under 80 mm or a front wheel
draws over 2.5 A; it arms again after backing up, leaving Kerb, or standing still for 1 s. Picking a setup
(`setup <name>`, the four phone buttons) goes through one selector: Flat at power-up; while moving only a slower setup,
never Kerb; Kerb only when stopped with the corners within 2 deg of straight and the tilt known and at most 13.7 deg.
The setup's stall time goes to the drive board in Config (`wheel_stall_ms`); the inchworm crawl uses Kerb's.

Traced to: `SalboticsRobot.cpp` `scan()`, `r2_poll()`, `r2_virtual_encoders()`, `r2_output()`, `r2_request_setup()`,
`r2_send_config()`, `obst_on()`, `all_stop()`; `rover_setups.h` `Selector`, `speed_limit()`, `speed_cap_factor()`,
`floor_mask()`, `KerbGate`, `config_for()`; `rover_safety.h` `start_wait()`, `TiltHold`; `rover2.h` `Rover2::step()`,
`SteerTracker::step()`, `traction()`.

## 4. Drive board scan, 100 Hz

```mermaid
flowchart TD
  A(["main() loop, every 10 ms;<br/>feeds the 100 ms hardware watchdog"]) --> L["link_poll: Drive frame feeds the watchdog;<br/>Config frame replaces the settings"]
  L --> IN["Read: six encoders (right side sign flipped), three AS5600,<br/>INA219 pack volts and amps, two knee pots"]
  IN --> WD{"Drive frame in the last 100 ms? ?Q5"}
  WD -- no --> BR["kLinkLost; every wheel braked;<br/>servos hold their last angle ?Q3; knees stop"]
  WD -- yes --> OF{"PCA9685 write failed,<br/>or latched kOutputFault?"}
  OF -- yes --> BR3["kOutputFault: every wheel braked, knees stop;<br/>cleared when the brain asks all wheels 0<br/>and knees hold with a good write"]
  OF -- no --> BF{"Brake flag?"}
  BF -- yes --> BR2["Every wheel braked"]
  BF -- no --> SL["Per wheel: rpm (filtered) -> feed-forward + PI<br/>-> volts clamped to the 3 A model limit ?Q14"]
  SL --> STL{"2 V or more but under 2 rpm<br/>for 500 ms? ?Q13"}
  STL -- yes --> SO["That wheel off: kWheelStall,<br/>until the brain asks it for 0"]
  STL -- no --> REV{"Turning against its command<br/>(over 2 rpm) for 0.5 s?"}
  REV -- yes --> RO["That wheel off: kWheelReversed,<br/>until the brain asks it for 0"]
  REV -- no --> SV
  SO --> SV
  RO --> SV
  BR --> SV
  BR2 --> SV
  BR3 --> SV
  SV["Servos: limp before the first Drive frame,<br/>else centre + angle x 11.1 us/deg"] --> KN["Knees: each to its target from its pot;<br/>pot off its ends, no progress in 1 s, wrong way<br/>or 1.3 x stroke -> kKneeFault, both stop"]
  KN --> AN["Angles: raw - zero; a silent sensor -> kAngleSensor"]
  AN --> PK["Pack under 9.6 V -> kPackLow (a bit only) ?Q18"]
  PK --> OUT["Write the twelve PWM lines; PCA9685: servos,<br/>knees, heartbeat LED 1 Hz (5 Hz with a fault);<br/>its result is the next scan's outputs_ok"]
  OUT --> ST["Status frame to the brain"]
  ST --> A
```

Traced to: `drive_board/main.cpp` `main()`, `link_poll()`, `pca_write()`; `drive_core.h` `Board::step()`, `WheelLoop::step()`,
`Knee::step()`, `servo_us()`, `angle_cdeg()`; `drive_link.h` `Watchdog`.

## 5. Faults, stops and watchdogs

Every source of a stop and what the firmware does with it (CP-V8a code).

```mermaid
flowchart LR
  subgraph SRC["What happens"]
    S1["STOP: Enter on the console,<br/>phone STOP, ROS 2 stop"]
    S2["Motor power off: e-stop (K1 open)<br/>or pack switched off: pack under 5 V"]
    S2b["Motor pack cut-off or absent<br/>(brain's own levels)"]
    S3["Drive board silent 200 ms"]
    S4["Brain silent 100 ms"]
    S4b["Drive board scan hung 100 ms"]
    S5["rc not repeated in 300 ms"]
    S6["Tilt over 30 deg ?Q9"]
    S7["Tipped over 60 deg"]
    S8["Obstacle inside the stop gap"]
    S9["Wheel stall, wheel turning against<br/>its command (board) ?Q13"]
    S10["Knee fault (board)"]
    S10b["PCA9685 write failed, or the board<br/>restarted by its watchdog"]
    S11["Current limit, angle sensor,<br/>board pack low"]
    S12["A laser, a floor sensor or the IMU lost;<br/>a wheel motor not pulling (motor_check.h)"]
  end
  subgraph ACT["What the firmware does"]
    A1["all_stop(reason): targets 0, wheels braked,<br/>knees hold, job ends, message on every phone"]
    A1R["... and RESET NEEDED: every move refused,<br/>wheels braked, knees hold"]
    A1H["... and RESET NEEDED, but the wheels<br/>hold their place (the power never left)"]
    A2["Drive board brakes every wheel by itself,<br/>servos hold, knees stop"]
    A2b["RP2040 restarts: PWM braked from the first line;<br/>kOutputFault reported"]
    A3["Volts 0 every scan until under 30 deg"]
    A3T["Held: a person's rc / pad moves at up to 20 %;<br/>no self-driven, recovery or knee moves"]
    A4["The board stops that wheel or both knees;<br/>the brain STOPs the robot"]
    A4b["The board brakes every wheel and stops the knees;<br/>the brain STOPs and resends Config"]
    A6["Printed only"]
  end
  S1 --> A1
  S2 --> A1
  S2 --> A1R
  S2b --> A1
  S3 --> A1
  S4 --> A2
  S4b --> A2b
  A2b --> A4b
  S5 --> A1
  S6 --> A1
  S6 --> A3T
  S7 --> A1
  S7 --> A3
  S8 --> A1
  S9 --> A4
  S10 --> A4
  S10b --> A4b
  A4 --> A1
  A4b --> A1
  S11 --> A6
  S12 --> A1
  S12 --> A1H
```

What clears each one:

| Stop | Cleared by | Note |
|---|---|---|
| STOP, obstacle, link lost | the next motion command | no latch |
| Motor pack cut-off | the pack back over 10.5 V (3S) | latched until recharged (`rover_battery.h`) |
| Motor power off (e-stop) | release the e-stop, RESET on the robot (the K2 relay latch, hardware), then `reset` or phone Reset | software latch too, also set at power-up; `reset` is refused while the pack still reads under 5 V (`kMotorPowerOffMv`) |
| Laser or floor sensor lost | `reset`; a lost floor sensor then limits the speed to 0.15 m/s that way | the wheels hold their place while it waits |
| Wheel motor not pulling | `reset`: 1 or 2 dead 0.15 m/s; 3 dead also no climbing over 10 deg; 4 or more: `reset` is refused until a repair and a restart (Owner, 2026-12-28) | the limit goes when the motor answers again; [what to do](manual_e6/what_to_do.md) |
| Tilt held | the tilt under 27 deg (`kTiltReleaseDeg`) | while held, only `rc` / `vel` at up to 20 % (`kTiltCreep`), only the way off the tilt (`tilt_creep`) |
| Tipped | back under 30 deg | |
| Wheel stall, wheel reversed | the brain's STOP asks every wheel for 0 | the robot stops; the next command drives again |
| Knee fault | `knee hold` once the pot reads in range | the robot stops too |
| Output fault (`kOutputFault`) | the brain's STOP (all wheels 0, knees hold) with a good PCA9685 write | |
| Self-test failed | a later self-test that passes | saved across restarts |
| Brain watchdog on the board | the next Drive frame | |

The drive board's RP2040 hardware watchdog (100 ms, `kHwWatchdogMs`) restarts a hung scan; the PWM lines come up
braked first. The brain has no hardware watchdog of its own: a hung brain stops its Drive frames, so the board brakes
in 100 ms.

Traced to: `SalboticsRobot.cpp` `all_stop()`, `scan()`, `tilt_and_slip()`, `r2_poll()`, `r2_output()`;
`rover_safety.h` `new_stop_faults()`, `ResetLatch::update()`, `TiltHold::update()`; `rover_power.h` `motors_allowed()`;
`rover_battery.h` `BatteryMonitor`; `drive_core.h` `Board::step()`.

## 6. Stuck recovery

```mermaid
flowchart TD
  A(["Every brain scan, unless: tipped, a self-test, Service,<br/>an inchworm or a knee move is running"]) --> D["StuckDetector ?Q15"]
  D --> D1{"Stalled: of the six real wheels, 2 or more at 3 V<br/>or more (the board's applied volts), all under 3 rpm, for 1 s"}
  D --> D2{"No progress: 10 cm of travel (measured body speed),<br/>the middle front laser's distance hardly changed (floor rule applied)<br/>and the suspension arms still"}
  D --> D3{"No turn: the measured body twist says 30 deg,<br/>gyro sees under a quarter"}
  D --> D4{"Timed out: a go / turn took<br/>2 x its time + 2 s"}
  D1 -- yes --> W
  D2 -- yes --> W
  D3 -- yes --> W
  D4 -- yes --> W
  W{"Who drives? ?Q16"}
  W -- "a person (rc, vel, drive)" --> RP["Wheels stop; 'Stuck: drive another way'"]
  W -- "the robot (go, turn, square,<br/>line following, job)" --> T{"Try number ?Q17"}
  T -- "1" --> T1["Back 10 cm, aim 20 deg left,<br/>carry on with the move"]
  T -- "2" --> T2["Knees fully up (belly lift),<br/>wait for them, back 10 cm, carry on"]
  T -- "3" --> T3["Inchworm forward, up to 4 cycles<br/>(about 12 s each), then carry on"]
  T -- "stuck again after 3" --> GU["Give up: knees to drive height,<br/>'Stuck: help me', 3 beeps; a job pauses"]
  T1 --> F{"Stuck again?"}
  T2 --> F
  T3 --> F
  F -- yes --> T
  F -- no --> OK["Free again: carry on"]
  T3 -.->|"two cycles under 2 cm,<br/>or a knee fault"| GU
```

On Explorer 6 the detector reads the six real wheels: their measured rpm from the Status frame, and the volts the
drive board applies, rebuilt from its model current as V = I R + Ke rpm (`link::MotorModel`). Travel and twist are
the body speed and turn rate fitted to the six measured wheels (`Rover2::v()`, `w()`) ?Q15.

Note for the owner: the drive board's own stall trip (2 V, under 2 rpm, for the setup's stall time, 500 ms in Flat)
comes before this 1 s "stalled" sign, and the brain STOPs on it (CP-V8a). So on Explorer 6 "stalled" will rarely
start a recovery; "no progress" and "no turn" still will. CP-V11 (the simulator) is where to settle it.

Traced to: `rover_stuck.h` `StuckDetector` (`StuckInputs::wheels`, `twist_given`), `stuck_response()`, `Recovery`;
`SalboticsRobot.cpp` `scan()` step 3e, `recover_stuck()`, `recover_apply()`, `recover_give_up()`, `stuck_report()`;
`rover2.h` `Inchworm`, `Rover2::v()`, `w()`.

## 7. The "?" steps: choices made for the owner

| ? | Step | Value found (CP-V5) | Label | Source | D-045 |
|---|---|---|---|---|---|
| Q1 | Start-up ends and Manual begins whatever was found: no drive board, IMU or lasers does not stop it | always Manual | Design | `rover_modes.h` `started()` | change: no motion until the drive board answers and the IMU is found; no lasers = warning, obstacle stop off; **done (CP-V8a)** |
| Q2 | Knees hold at power-up until a `knee` command | hold | Design | `r2_setup()` | keep |
| Q3 | Servos limp before the first Drive frame; on link loss they hold the last angle (powered) | limp, then hold | Design | `drive_core.h` `Board::step()` | keep |
| Q4 | Scan rates: brain 50 Hz, drive board 100 Hz | 20 ms / 10 ms | Design | `kTickMs`, `kLoopHz` | keep |
| Q5 | Link loss: brain stops after 200 ms without Status; board brakes after 100 ms without Drive | 200 / 100 ms | Design | `kLinkLostMs`, `kTimeoutMs` | keep |
| Q6 | Hold timers: a remote (rc) must repeat every 300 ms; a console `drive` / `motor` runs 1 s | 300 ms / 1 s | Design | `kRemoteHoldMs`, `kDriveDefaultMs` | keep |
| Q7 | Soft start: the brain ramps its (virtual) volts at 14.4 V/s, 0 to full in 0.5 s | 14.4 V/s | Design | `kRampVoltsPerS` | keep |
| Q8 | Motor pack levels (3S, scaled from the 2S constants): warn 10.2 V, cut-off 9.6 V, recover 10.5 V, absent 7.5 V | as listed | Design (3.4 / 3.2 V a cell) | `rover_config.h`, `pack_as_2s()` | keep |
| Q9 | Tilt: warn 20 deg, stop 30 deg once as it crosses (not held), tipped 60 deg, upright again 30 deg | as listed | Owner (20 deg target) / Calculated (45.5 deg tip) | `rover_config.h`, `tilt_and_slip()` | change: held stop over 30 deg; a person's moves at up to 20 % only; full speed under 27 deg; **done (CP-V8a)** |
| Q10 | Obstacle stop: 120 mm plus 0.4 s at the current speed, forward only, any front laser | 120 mm + 0.4 s | Design / Assumption | `kStopBaseMm`, `kStopTimeS` | keep |
| Q11 | Steering: corner angles estimated at 5 rad/s (no feedback); wheels slow when a corner is over 5 deg from its target, stop at 25 deg | 5 rad/s, 5 / 25 deg | Assumption / Design | `rover2.h` `SteerTracker` | keep |
| Q12 | Traction: a wheel faster than the fitted body speed by 15 % + 10 rpm is held back | 15 % + 10 rpm | Assumption | `traction()` | keep |
| Q13 | Wheel stall on the board: 2 V or more and under 2 rpm for 500 ms, that wheel only; the brain prints and drives on | 500 ms | Owner (D-041) / Assumption | `drive_core.h`, `r2_poll()` | per surface setup (CP-V7); the brain now STOPs on it (CP-V8a); **per setup, done (CP-V8b)** |
| Q14 | Current limit 3 A a motor, from the motor model (not measured) | 3 A | Supplier-published (MDD3A) / Calculated | `current_limit_ma`, `MotorModel` | keep |
| Q15 | Stuck: stalled = 2 or more wheels at 3 V, all under 3 rpm, 1 s; read from four virtual wheels on Explorer 6 | 3 V, 3 rpm, 1 s | Design | `rover_config.h`, `StuckDetector` | change: the six real wheels and the board's volts; **done (CP-V8b)** |
| Q16 | Self-recovery only while the robot drives itself; a person driving gets a stop and a message | as listed | Owner (CP-T2) | `stuck_response()` | keep |
| Q17 | Recovery: 3 tries (back 10 cm + aim 20 deg; knees up + back; inchworm up to 4 cycles) | as listed | Owner (CP-T2, CP-R10) | `Recovery` | keep |
| Q18 | Drive board pack low (9.6 V) is a status bit only; the brain's own levels decide | bit only | Design | `Board::step()` | keep |
| Q19 | Config resent every 2 s, so a drive board reset gets its settings back | 2 s | Design | `kR2ConfigEveryMs` | kept (not asked) |
| Q20 | Self-test: 40 rpm, within 30 %, the others under 5 rpm | as listed | Design | `rover2.h` `kTestRpm` | kept (not asked) |
| Q21 | A failed self-test blocks nothing | no gate | Design | `r2_output()` | change: a failure blocks motion until a test passes (saved); **done (CP-V8a)** |
| Q22 | Six-wheel settings and knee moves are allowed in Manual, not only in Service | Manual | Design | `is_bench_cmd()` | change: setting changes in Service only; **done (CP-V8a)** |

## 8. Gaps against D-040 (for CP-V6 and CP-V8)

| Gap | D-040 / D-042 asks | Found (CP-V5) | D-045 |
|---|---|---|---|
| E1 | E-stop sensed, and motion only after a software reset too (D-042) | the e-stop reads as "motor pack absent": an all_stop. The relay latch needs the RESET button, but the firmware has no `reset` of its own: once power is back, the next command moves the robot, at once if a phone joystick is still sending | CP-V8 (D-042); **done (CP-V8a)** |
| E2 | Four operator-selected surface setups: Flat, Rough, Slope, Kerb | none: one set of speeds, guards and stall times | CP-V7; **done (CP-V8b)** |
| E3 | The brain stops on kWheelStall and kKneeFault (CP-V3) | it prints and drives on; kCurrentLimit, kAngleSensor and board pack low are printed only | CP-V8 (STOP on stall and knee fault; the others stay messages); **done (CP-V8a)** |
| E4 | RP2040 hardware watchdog (CP-V3, H5) | none on either chip | CP-V8; **done (CP-V8a)**, drive board |
| E5 | A wheel turning against its command for 0.5 s is stopped (CP-V3, H8) | not checked | CP-V8; **done (CP-V8a)** |
| E6 | A failed PCA9685 write is a fault (CP-V3, H15) | the write result is ignored; only the heartbeat LED stopping shows it | CP-V8; **done (CP-V8a)** |
| E7 | An Explorer 6 task for the Auto job | the Auto job is the forklift's pick-and-drop job | `job` refused on the six-wheel (CP-V8); **done (CP-V8a)** |
| E8 | Tilt stop held while over the limit | fires once, as the tilt crosses 30 deg (Q9) | held stop with a 20 % creep (CP-V8); **done (CP-V8a)** |
| E9 | Commissioning gaps G1 to G7 (`E6_COMMISSIONING.md` section 9) | open | all seven fixed (CP-V8c); **done (CP-V8c)** |
