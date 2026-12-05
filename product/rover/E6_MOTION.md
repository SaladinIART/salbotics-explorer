# Explorer 6: motion and the four surface setups (CP-V7, built in CP-V8b)

How Explorer 6 is moved on each surface: four setups the operator selects, what each one limits, and the guards that
slow it down, warn or stop it. Decided by the owner in D-040 (four setups, operator selects, robot guards) and D-046
(2026-12-06: power-up setup, changes while moving, the kerb gates, starting values).

The firmware follows this design since CP-V8b: the table is one data table in
`firmware/lib/rover_core/src/rover_setups.h`, and `E6_OPERATION.md` charts 3 and 6 trace the code. Every value is a
starting value with its label. The simulator settles them in CP-V11, and the bench rechecks them on the robot.

## 1. The four setups

| Setting | Flat | Rough (grass, gravel) | Slope (to 20 deg) | Kerb (to 150 mm, straight on) |
|---|---|---|---|---|
| Speed limit | 0.50 m/s (Owner) | 0.35 m/s (Calculated: about where a 30 mm bump stays inside the 30 % wheel-load shift rule; a straight line through CP-R2's 45 % at 0.50 and 64 % at 0.66 m/s gives 0.37, rounded down) | 0.25 m/s (Assumption: a short coast after an e-stop, which lets the wheels coast, D-042) | 0.15 m/s (Owner: 0.1-0.2 m/s over kerbs) |
| Steering | arcs and spin on the spot | arcs and spin on the spot | arcs only, no spin (a spin on a slope skids sideways) | straight only: corners locked at 0, no spin |
| Current limit a motor | 3 A (Supplier-published: MDD3A continuous) | 3 A | 3 A | 3 A |
| Knee position | drive height, 500 per mille (D-029) | drive height | drive height | drive height |
| Wheel stall time (`wheel_stall_ms`) | 500 ms (Owner, D-041) | 800 ms (Assumption: a wheel may pause on a stone) | 500 ms | 1500 ms (Assumption: a wheel pushes against the kerb's face; the inchworm uses it too) |
| Tilt warn / stop | warn at 10 deg: "select Slope", speed capped to Slope's / stop 30 | 20 / 30 | 20 / 30 (Owner: the 20 deg design slope) | 20 / 30, plus the 13.7 deg kerb gate |
| Obstacle stop | on | on | on | off; a warning under 300 mm |

Kept in every setup (D-045): the held tilt stop over 30 deg with a 20 % creep, the 60 deg tip lock, link-loss stops,
the start-up gate and the stuck recovery. Tipping needs 56.8 deg (Calculated, `sim/rover2_check.py`).

**Lasers and the floor.** The three front lasers tilt 3 deg up. They meet the floor at about 1.33 m with the knees at
drive height and about 0.54 m with the knees fully up (Calculated, CP-V2b, `rover2_checks.json` sensors). The
obstacle rule ignores any reading past 90 % of the floor distance for the knees' present position, interpolated
straight between those two points and carried on along the same line below drive height (Assumption), so the floor
is never read as an obstacle. The largest stop gap,
120 mm + 0.4 s at 0.50 m/s = 0.32 m, stays inside 90 % of 0.54 m = 0.49 m, so the guard still works with the knees up.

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
  TW -- yes --> TWA["Warn on every phone;<br/>in Flat: speed capped to Slope's 0.25 m/s"]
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
  OB -- "no (Kerb)" --> KW{"Under 300 mm?"}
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
  D --> NEAR{"Kerb under 300 mm?"}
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

"Before the front wheels touch" is read from the drive board: a front wheel's current goes over 1.5 A against the
kerb face (Assumption: half its 3 A limit), or the middle front laser reads under 80 mm (Design: about the bumper's
reach). After that the climb pitches the body on purpose, so the 13.7 deg gate stops applying. The 30 deg held stop
still applies. The gate arms again after backing up, leaving Kerb, or standing still for 1 s (Design), so a second
approach is checked again. While the tilt is not known yet, forward is refused in Kerb.

## 6. What the simulator must settle (CP-V11)

| Value | Starting value | How it is settled |
|---|---|---|
| Rough speed | 0.35 m/s | the 30 mm bump case: wheel-load shift at most 30 % |
| Slope speed | 0.25 m/s | coast distance after an e-stop, down the 20 deg slope |
| Kerb stall time | 1500 ms | a good 150 mm climb never trips it; a jammed wheel still does |
| Rough stall time | 800 ms | a wheel pausing on a stone does not trip |
| Flat tilt warn | 10 deg | a ramp the operator should notice |
| Floor-distance rule | 90 %, linear in knee position | laser rays on the simulated floor at three knee positions |
| Kerb touch signal | front wheel over 1.5 A or laser under 80 mm | which one fires first, and reliably |
