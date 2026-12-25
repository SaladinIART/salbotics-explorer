# Chapter 2: Set up and test the Explorer 6

**What you will have at the end:**
- an Explorer 6 that drives, steers its four corners and spins on the spot;
- knees that lift its body;
- a robot that frees itself when it gets stuck.

**Time:** about 2 hours (Assumption).
**Tools:** the chapter 1 tools, a USB-C cable, a phone, a 150 mm kerb or a stack of boards, a tape measure.
**Before you start:** chapter 1's hand checks all pass. Both packs are charged. Lift the robot onto a box so the
wheels turn in the air for the first tests.

## 2.1 Why: a brain and a drive board

The kit robot's ESP32-S3 brain drives four motors itself. The Explorer 6 has six motors at 12 V, four steering
servos, two knee actuators and three angle sensors. A second board, the **drive board**, does that fast and
wiring-heavy work. The brain keeps the Wi-Fi, the phone, the lasers, the IMU and every driving mode.

The two talk 100 times a second over one cable: the brain sends the wheel speeds, the steering angles and the knee
targets; the drive board sends back what it measured. If the brain goes quiet for 0.1 s, the drive board brakes
every wheel and stops the knees. If the drive board goes quiet for 0.2 s, the brain stops too.

Steering follows one rule: the middle wheels do not steer, so every turn is about a point on the middle axle's line.
- **Arcs:** the corners turn so that every wheel rolls around that point.
- **Tight turns:** a turn tighter than the 60° lock allows is opened up to the tightest arc, 0.40 m.
- **Spin:** a turn with no forward speed is a spin on the spot.
- **Steering first:** while the corners swing to a new angle, the wheels wait.

## 2.2 Wiring

The boards' connectors are on the drive board. Each arm cable also has one inline plug, on the bracket inside the body
(chapter 3).

| Plug | Goes to |
|---|---|
| J1 (XT60) | the motor pack (3S2P, 9.0-12.6 V), through its 20 A switch |
| J18 | the brain's pack header J18 (5 V, GND, TX, RX): the link |
| J10-J15 | encoders: rear-left, middle-left, front-left, rear-right, middle-right, front-right |
| J6-J9 | the four motor drivers' inputs |
| J2-J5 | the four motor drivers' power |
| J19-J21 | angle sensors: balance bar, left bogie, right bogie |
| J29, J30 | the left and right knees' position sensors |
| J23-J26 | steering servos: rear-left, front-left, rear-right, front-right |
| J27, J28 | the 6 V servo supply's output and input |

The left knee actuator connects to the fourth motor driver's M1 terminals and the right one to its M2, so each
knee moves on its own. Each actuator's position wires go to J29 (left) and J30 (right): the drive board reads the
knee's real position from them. There is no home switch.

The cables, their plugs and how to make them are in [chapter 3](03_wiring.md).

## 2.3 First power-up

1. Control pack on. On the console (USB, 115200), type `service`, then `chassis sixwheel`, then restart the brain.
2. The console shows `Six-wheel: drive board link on J18`. Switch the motor pack on: `drive board answering`, then
   `Start-up done: manual`. Start-up waits for the drive board and the IMU; without the lasers it still starts, but
   says `No lasers found: the obstacle stop is OFF`.
3. Type `reset`: `Reset: motion allowed`. Nothing moves before it, after every power-up and every time the motor
   power was off (the e-stop). On the phone, the Reset button does the same. Then type `status`. The six-wheel line shows the balance bar, both bogies (about 0° on a flat floor), the knees, the
   corners and the motor pack.
4. Settings change only in service mode, so type `service` first. On a flat floor, type `azero`: the balance bar
   and both bogies now read 0°. Then set each corner straight
   with `ctrim fl 1500` (and `fr`, `rl`, `rr`), adjusting the number until the wheel points straight ahead. Still
   on the flat floor and hands off, type `level`: the robot saves this as level, so a later start on a slope still
   reads the slope. With nothing running, `izero` zeroes the motor pack current. The settings are saved and sent to
   the drive board. (`cscale` and `asign` fix a servo with an unusual scale or an angle sensor that reads
   backwards: see the fault cards.)
5. Teach the drive board where the knees' ends are (once, and again after changing an actuator). Robot on its
   stand, wheels off the ground:
   - `kpot reset`, then `knee down`. Both knees run down to their ends; after about a second there the board stops
     them and the console says `knees stopped`. That is expected here.
   - `kpot down`, then `knee hold` (clears the stop).
   - `knee up`, wait for `knees stopped`, then `kpot up` and `knee hold`.
   - `kpot` shows both pots' ends. If it says `NOT calibrated`, an end was not reached, or a pot reads backwards
     (see the fault cards).
6. Type `knee drive`. The knees go straight to mid-stroke: about 3 s from the bottom. Nothing moves until you ask:
   a fresh start never drops the body.
7. Still in service mode, run the self-test (first row of the test table), then type `service off` for the rest.
   If the self-test fails, the robot refuses to move until a later self-test passes, even after a restart.

## 2.3a Surface setups

Pick the setup for the ground before you drive: `setup flat`, `setup rough`, `setup slope` or `setup kerb` on the
console, or the four buttons under Drive on the phone. `setup` alone shows the active one; every phone shows it too.
It starts in Flat after every power-up.

| Setup | Top speed | Turning | Obstacle stop |
|---|---|---|---|
| Flat | 0.50 m/s | arcs and spins on the spot | on |
| Rough (grass, gravel) | 0.35 m/s | arcs and spins on the spot | on |
| Slope (up to 20°) | 0.25 m/s | arcs only: a spin becomes the tightest arc | on |
| Kerb (up to 150 mm, straight on) | 0.15 m/s | straight only: the corners stay straight | off: `Kerb close: keep straight` under 300 mm |

- While moving you can only pick a slower setup, never Kerb. Stop first for a faster one.
- Kerb needs the robot stopped, the wheels straight and the body at 13.7° or less. In Kerb, forward is refused if the
  body tilts over 13.7° before the front wheels touch the kerb: back off and try from flatter ground.
- In Flat, a tilt over 10° says `select Slope` and holds the speed to 0.25 m/s.
- The lasers ignore the floor ahead, so a long clear view is not read as an obstacle.

## 2.4 Test table

| Test | Command | Expected | Measured |
|---|---|---|---|
| Self-test, wheels in the air | `test` | each wheel forward then backward at 40 rpm: 12 of 12 checks pass | |
| Wheels in the air, straight | `drive 30 0` | all six wheels forward, the corners straight | |
| Spin on the spot | `vel 0 1` | the corners swing to about 46° (front) and 43° (rear), then the wheels turn | |
| Tight arc | `drive 20 -60 2000` (left), `drive 20 60 2000` (right) | the front corner inside the turn stops at 60°: the arc is opened to 0.40 m | |
| Knees up | `knee up` | the body rises about 29 mm | |
| Knees down | `knee down` | the body sits down about 34 mm | |
| Knees back | `knee drive` | driving height | |
| Setups | `setup` with each name, robot standing | `Setup kerb: up to 0.15 m/s, straight only` (and so on); the phone shows the same | |
| Faster while moving | `setup slope`, `drive 30 0`, then `setup flat` at once | `Setup flat refused: stop first to pick a faster setup or Kerb` | |
| Slope: no spin | `setup slope`, `vel 0 1` | the tightest arc forward instead; `Slope: no spin on a slope` | |
| On the floor: kerb | `setup kerb`, then `go 60` straight toward a 150 mm kerb | `Kerb close: keep straight`, then it climbs at 0.15 m/s; the bogie turns about 35° as the front wheel goes up | |
| Top speed | `setup flat`, `drive 100 0` for 3 s | about 0.50 m/s (the Flat limit) | |
| Link lost | unplug J18 while driving | the wheels brake at once; the console says `drive board not answering` | |

## 2.5 When it gets stuck (FYP Pro)

The robot tries three times, cheapest first:
1. **Quick:** back off 10 cm, aim 20° to one side, carry on.
2. **Belly lift:** knees up, then the same back-off and carry on.
3. **Inchworm:** the rear wheels brake while the middle and front wheels roll forward and the knees go down; then
   the middle and front wheels brake while the rear wheels roll and the knees go up. Up to 4 cycles, about 6 cm and
   12 s each. It stops early if two cycles gain less than 2 cm.

If all three fail it stops, beeps and the phone shows `Stuck: help me`. The knees go back to driving height. Once it
is free, the console says `Free again (try` with the try that worked.

## 2.6 Fault cards

| The console or phone says | Likely cause | Fix |
|---|---|---|
| `drive board NOT answering` | J18 unplugged or swapped, or the drive board has no power | check the cable; the drive board's LED blinks once a second when it runs |
| `a wheel is held to its 3 A limit` | a wheel is blocked or a motor stalled | clear the wheel; check the wheel turns freely by hand |
| `an angle sensor does not answer` | J19-J21 unplugged, or a sensor cap off | plug it in; seat the cap over the magnet |
| `knees stopped: a knee pot reads off its ends...` (outside `kpot`) | a knee's position wire is loose or broken (J29 / J30), an actuator jammed, or a knee ran the wrong way | check the J29 / J30 plugs and both actuators move freely; then `knee hold`. A knee that ran the wrong way: its motor wires are swapped at the driver (body went down for `knee up`) or, during `kpot`, its pot reads backwards |
| `a wheel had drive but did not turn for` ... `the robot stopped` | a wheel is jammed, or its motor or encoder cable is off | clear the wheel; check its plugs; drive again |
| `a wheel turned against its command` | a motor's or an encoder's leads are swapped, or the wheel was pushed back down a slope | run the self-test on the stand: the wheel that runs backwards has swapped leads |
| `drive board outputs fault` | the drive board lost its servo and knee chip, or restarted | check the drive board's LED blinks; if it stays dark or the fault comes back, the board needs repair |
| `motor power off (e-stop)` / `RESET NEEDED` | the e-stop was pressed or the motor pack switched off | release the e-stop, press RESET on the robot, then `reset` (or Reset on the phone) |
| `front laser not answering` (or `front-left`, `front-right`) | that laser's plug on the brain carrier is loose (its J15 to J17), or the laser is broken | check the plug, then restart. `reset` alone lets you drive on without that laser: slowly, and watch ahead yourself |
| `tilt sensor (IMU) not answering` | the IMU's board or wiring is loose | nothing moves until it answers: check it, then restart |
| `tilted` ... `held; drive it off by hand` | the body tilted over 30° | drive it off with the phone pad or `rc` at up to 20 %; full speed returns under 27° |
| `saved settings are from an older firmware` | the brain's firmware was updated past a settings change | the defaults are in use: do 2.3 steps 4 to 7 again |
| a bogie angle goes the wrong way (front wheel up should read negative) | its sensor board is fitted the other way | `service`, `asign left reversed` (or `right`, `bar`), then `azero` |
| `deg off the saved level` at start-up | started on a slope (fine), or the IMU was moved | on a flat floor: `service`, `level` |
| `the last self-test FAILED` | a wheel failed the self-test | fix it, then `service` and `test` until it passes |
| `Setup ... refused: stop first to pick a faster setup or Kerb` | a faster setup or Kerb was picked while moving | stop, then pick it again |
| `Setup kerb refused: straighten the wheels first` | a corner is more than 2° off straight | drive a little straight ahead, stop, pick Kerb again |
| `Setup kerb refused: too steep for a kerb` / `Forward refused: too steep for the kerb` | the body tilts over 13.7° | back off to flatter ground, line up square to the kerb |
| `Tilt ... select Slope` | in Flat on ground over 10° | pick Slope: the speed is held to 0.25 m/s until you do |
| `Inchworm: two cycles gained under 2 cm` | the wheels dig in, or the belly is fully grounded | free it by hand; avoid that ground |
| `Another wheel moved` (self-test) | a motor or encoder cable is in another wheel's plug | match the plugs to the wiring table |
