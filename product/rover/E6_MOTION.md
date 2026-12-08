# Explorer 6: motion and the four surface setups (CP-V7, built in CP-V8b)

How Explorer 6 is moved on each surface: four setups the operator selects, what each one limits, and the guards that
slow it down, warn or stop it. Decided by the owner in D-040 (four setups, operator selects, robot guards) and D-046
(2026-12-06: power-up setup, changes while moving, the kerb gates, starting values).

The firmware follows this design since CP-V8b: the table is one data table in
`firmware/lib/rover_core/src/rover_setups.h`, and `E6_OPERATION.md` charts 3 and 6 trace the code. Every value has its
label. CP-V11b settled them on the simulated robot through the real firmware (section 6, `E6_SIL_CHECKS.md`); the
bench rechecks them on the robot.

## 1. The four setups

| Setting | Flat | Rough (grass, gravel) | Slope (to 20 deg) | Kerb (to 150 mm, straight on) |
|---|---|---|---|---|
| Speed limit | 0.50 m/s (Owner) | 0.35 m/s (Calculated: about where a 30 mm bump stays inside the 30 % wheel-load shift rule; a straight line through CP-R2's 45 % at 0.50 and 64 % at 0.66 m/s gives 0.37, rounded down) | 0.25 m/s (Simulated: a powered stop down 20 deg in 23 mm; the e-stop coast is H10, open) | 0.15 m/s (Owner: 0.1-0.2 m/s over kerbs) |
| Steering | arcs and spin on the spot | arcs and spin on the spot | arcs only, no spin (a spin on a slope skids sideways) | straight only: corners locked at 0, no spin |
| Current limit a motor | 3 A (Supplier-published: MDD3A continuous) | 3 A | 3 A | 3 A |
| Knee position | drive height, 500 per mille (D-029) | drive height | drive height | drive height |
| Wheel stall time (`wheel_stall_ms`) | 500 ms (Owner, D-041) | 800 ms (Simulated: stones gave a 10 ms longest pause) | 500 ms | 1500 ms (Simulated: a good climb's longest stall-like run is 780 ms; the inchworm uses it too) |
| Tilt warn / stop | warn at 12 deg (Simulated: a hard stop reads 10 deg): "select Slope", speed capped to Slope's / stop 30 | 20 / 30 | 20 / 30 (Owner: the 20 deg design slope) | 20 / 30, plus the 13.7 deg kerb gate |
| Obstacle stop | on | on | on | off; a warning under 450 mm on the laser (Simulated: it reads a 150 mm kerb's top at 405-450 mm, never nearer) |

Kept in every setup (D-045): the held tilt stop over 30 deg with a 20 % creep, the 60 deg tip lock, link-loss stops,
the start-up gate and the stuck recovery. Tipping needs 56.8 deg (Calculated, `sim/rover2_check.py`).

**Lasers and the floor.** The three front lasers tilt 3 deg up; the lower edge of each 25 deg cone meets the floor.
On the simulated robot (CP-V11b) that is 0.54 m with the knees fully down (0), 1.29 m at drive height (500), and out
of range with them raised: raising pitches the nose up 7 deg (CP-V2b, `rover2_checks.json`, had the two ends
swapped). The obstacle rule ignores any reading past 90 % of a line under that reach: 0.45 m at 0, 1.07 m at 500,
1.57 m at 1000 (Simulated), straight between, so the floor is never read as an obstacle. The lasers sit 145 mm behind
the front tyres, so the six-wheel adds that to every gap (Calculated, CP-V11c): the 120 mm is the clearance at the
tyre.

**Knees low (under 400, Owner, F5 2026-12-08).** In Gazebo (CP-V14) the knees-down body sits 7.9 deg nose down and
the cones met the floor at 0.49-0.53 m, as near as 0.449 m when driving fast: inside the old 0.57 m line, so the
floor tripped the stop. The line at 0 is now 0.45 m (ignored from 0.405 m). The largest gap on the laser at full
speed, 145 + 120 mm + 0.4 s at 0.50 m/s = 0.465 m, no longer fits there, so with the knees under 400 the speed is
capped to 0.15 m/s in every setup (Owner): 145 + 120 + 60 = 0.325 m, inside. The brain says once "Knees low: speed
capped to 0.15 m/s", and the Flat tilt warning is off meanwhile (the knees' pitch plus braking read 13 deg on a flat
floor). Checked in Gazebo at knees 0 / 250 / 400: nearest floor 0.53 / 0.74 / 0.97 m against 0.405 / 0.684 / 0.851 m.

## 2. One selector input

```mermaid
flowchart LR
  P["Phone page:<br/>four setup buttons"] --> R
  C["Console:<br/>setup flat / rough / slope / kerb"] --> R
  A["Later: automatic detector<br/>(autonomy stage)"] -.-> R
  R["request_setup(source, setup)<br/>one function, one input"] --> G{"Gates (section 3)"}
  G -- pass --> S["Active setup:<br/>limits applied this scan;<br/>stall time sent in Config;<br/>shown on every phone"]
  G -- refused --> W["Stays as it was;<br/>the reason shown to the source"]
```

Every source calls the same request, and the gates do not care who asked. An automatic detector added later is
just one more source. It gets no special path and no way around the gates. The phone's buttons send the console
line `setup <name>`, so both arrive the same way; a refusal is printed on the console and shown on every phone.

## 3. Selecting a setup, and changing it while moving

```mermaid
flowchart TD
  S(["request_setup(new)"]) --> PU{"Power-up?"}
  PU -- yes --> F["Flat (not saved across restarts)"]
  PU -- no --> M{"Robot moving?<br/>(any wheel over 0.5 rpm)"}
  M -- yes --> SL{"New speed limit<br/>lower than now?"}
  SL -- no --> R1["Refused: stop first to pick<br/>a faster setup or Kerb"]
  SL -- yes --> K1{"New = Kerb?"}
  K1 -- yes --> R1
  K1 -- no --> AP["Apply; speed ramps down<br/>at the soft-start rate (14.4 V/s)"]
  M -- no --> K2{"New = Kerb?"}
  K2 -- no --> AP2["Apply at once"]
  K2 -- yes --> KG{"Corners within 2 deg of straight,<br/>tilt known and 13.7 deg or less?"}
  KG -- no --> R2["Refused: 'straighten the wheels first',<br/>'the tilt is not known yet' or<br/>'too steep for a kerb (over 13.7 deg)'"]
  KG -- yes --> AP2
```

## 4. Guards, every scan

```mermaid
flowchart TD
  A(["Brain scan, after the drive command is built"]) --> T{"Tilt over 30 deg?"}
  T -- yes --> TS["STOP held; a person's moves at up to<br/>20 % only, until under 27 deg (D-045)"]
  T -- no --> TW{"Over the setup's warn angle?"}
  TW -- yes --> TWA["Warn on every phone;<br/>in Flat (over 12 deg): speed capped to Slope's 0.25 m/s"]
  TW -- no --> SP
  TWA --> SP["Cap speed to the setup's limit"]
  SP --> ST{"Steering allowed?"}
  ST -- "Slope: spin asked" --> SN["Spin refused: an arc of the<br/>tightest radius instead, message once"]
  ST -- "Kerb: any turn" --> SK["Corners held at 0; turn part dropped"]
  ST -- ok --> OB
  SN --> OB
  SK --> OB
  OB{"Obstacle stop on?<br/>(not in Kerb)"}
  OB -- yes --> OD{"A front laser under 120 mm + 0.4 s x speed,<br/>and nearer than 90 % of the floor distance?"}
  OD -- yes --> OS["STOP: obstacle"]
  OD -- no --> OUT
  OB -- "no (Kerb)" --> KW{"Under 450 mm?"}
  KW -- yes --> KWA["Warn: kerb close, keep straight"]
  KW -- no --> OUT
  KWA --> OUT
  OUT(["Drive frame: capped speeds, corners;<br/>Config carries the setup's stall time"])
```

What each guard does: **slows** (the speed cap, the Flat tilt cap, the spin-to-arc swap), **warns** (the tilt warn
angle, kerb close) or **stops** (the tilt stop, the obstacle stop, plus every D-045 stop).

How the code applies them: the speed cap scales both virtual sides together so the faster one stays at the limit
(the turn keeps its shape). The tightest arc in Slope goes forward at the turn rate asked for times the tightest
radius, no faster than the faster side asked for. In Kerb the turn part is dropped and the corners stay at 0. Each
warning shows once each time it comes on.

## 5. The kerb approach

```mermaid
flowchart TD
  S(["Robot stopped in front of the kerb"]) --> SEL["Operator selects Kerb"]
  SEL --> G{"Corners straight,<br/>tilt 13.7 deg or less?"}
  G -- no --> R["Refused, reason shown:<br/>straighten, or move to flatter ground"]
  G -- yes --> AL["Operator lines up square to the kerb<br/>(straight on is the only case designed)"]
  AL --> D["Drive forward at up to 0.15 m/s"]
  D --> NEAR{"Laser under 450 mm?"}
  NEAR -- yes --> W["Warn: kerb close, keep straight"]
  W --> GATE
  NEAR -- no --> D
  GATE{"Tilt still 13.7 deg or less<br/>before the front wheels touch?"}
  GATE -- no --> RF["Forward refused: front wheels would lift<br/>(CP-R2 limit); back off"]
  GATE -- yes --> C["Front, then middle, then rear wheels climb;<br/>the pitch rises and falls (no tilt gate once climbing)"]
  C --> STL{"A wheel stalled for 1.5 s?"}
  STL -- yes --> SS["That wheel stops (drive board), then STOP (D-045);<br/>operator backs off or picks Kerb again"]
  STL -- no --> UP["All six wheels up, level again"]
  UP --> STAY(["Stays in Kerb until the operator<br/>picks another setup"])
```

"Before the front wheels touch" is read from the drive board: a front wheel's current goes over 2.5 A against the
kerb face (Simulated, CP-V11b: a start from rest peaks at 1.6 A, 2.0 A 10 deg uphill, and the face pushes it to the
3 A limit 0.14 s after the touch; the old 1.5 A fired on every start and disarmed the gate), or the middle front
laser reads under 80 mm (Design; it never does on a 150 mm kerb, whose top it reads at 0.35-0.45 m). After that the climb pitches the body on purpose, so the 13.7 deg gate stops applying. The 30 deg held stop
still applies. The gate arms again after backing up, leaving Kerb, or standing still for 1 s (Design), so a second
approach is checked again. While the tilt is not known yet, forward is refused in Kerb.

## 6. Settled on the simulator (CP-V11b)

The real firmware drove the MuJoCo robot (sim/sil); the detail and the numbers are in `E6_SIL_CHECKS.md`, generated by
`sim/sil/e6_sil_checks.py`.

| Value | Starting value | Settled | How |
|---|---|---|---|
| Rough speed | 0.35 m/s | 0.35 m/s (Calculated, kept) | not settled: a 30 mm bump's 10 ms load peak is several times a wheel's share at every speed; the contact sets it, so the bench bump test decides |
| Slope speed | 0.25 m/s | 0.25 m/s (Simulated) | a powered STOP down 20 deg stops in 23 mm and then holds (CP-V11c); the e-stop coast stays H10 |
| Kerb stall time | 1500 ms | 1500 ms (Simulated) | a good 150 mm climb's longest stall-like run is 780 ms |
| Rough stall time | 800 ms | 800 ms (Simulated) | 40 mm stones: 10 ms |
| Flat tilt warn | 10 deg | 12 deg (Simulated) | a hard stop from 0.50 m/s reads 10 deg on the accelerometer |
| Floor-distance rule | 90 %, 1.33 m / 0.54 m | 90 %, 0.45 m at 0 (CP-V14 F5) / 1.07 m at 500 / 1.57 m at 1000 (Simulated) | the lasers' cones at nine knee positions; Gazebo at 0 / 250 / 400 |
| Knees-low speed | none | 0.15 m/s under 400 (Owner, F5) | the full-speed stop gap no longer fits inside the knees-0 floor line |
| Kerb touch signal | 1.5 A or laser under 80 mm | 2.5 A (laser 80 mm kept, never fires) | the current at a start against the push on the face |

Fixed in CP-V11c (logic): the obstacle gap counts the 145 mm the tyres sit ahead of the lasers (F1); the stuck test's
laser sign is off in Kerb (F2), so a wall too high to climb is ended by the 30 deg tilt hold, whose 20 % creep now goes
only the way off the tilt; parked after `reset`, each wheel holds its count (F3).
