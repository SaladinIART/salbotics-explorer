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
(below).

| Plug | Goes to |
|---|---|
| J1 (XT60) | the motor pack (3S2P, 9.0-12.6 V), through its 20 A switch |
| J18 | the brain's pack header J18 (5 V, GND, TX, RX): the link |
| J10-J15 | encoders: rear-left, middle-left, front-left, rear-right, middle-right, front-right |
| J6-J9 | the four motor drivers' inputs |
| J2-J5 | the four motor drivers' power |
| J19-J21 | angle sensors: balance bar, left bogie, right bogie |
| J22 | the knees' home switch, closed when the knees are fully down |
| J23-J26 | steering servos: rear-left, front-left, rear-right, front-right |
| J27, J28 | the 6 V servo supply's output and input |

Both knee actuators connect together to the fourth motor driver's M1 terminals, because the drive board drives them
as one pair. Their position wires stay free for now: a later drive board reads them. Until then the board estimates
the knees' position from time, after finding the home switch.

![The left side's cables](img/e6_routes.png)

**The plugs on the two brackets.** Each side's arm cables run through its hollow pivot shaft, in one piece, to the bracket
beside the battery tray. There each ends in a latching 3 mm pitch plug, and a short tail runs on to the boards. Every kind of cable
has its own size of plug (the design intends that no two kinds fit each other: check this on your parts):

| Cable | Plug | Pins in order |
|---|---|---|
| Wheel motor and encoder (3 a side) | 6-way, two rows | M+, M-, encoder GND, encoder 5 V, encoder A, encoder B |
| Steering servo (2 a side) | 3-way | GND, 6 V, signal |
| Knee actuator (1 a side) | 5-way | M+, M-, position -, position signal, position + (the last three end capped) |
| Bogie angle sensor (1 a side) | 4-way | GND, 3.3 V, SDA, SCL |
| Knee home switch (left side only) | 2-way | switch, GND |

1. Pull a cable through the shaft first, then crimp its plug: the plugs do not pass the shaft with the other cables.
2. Use silicone wire no thicker than 1.85 mm over its insulation: 20 AWG for power, 24 AWG for the other wires.
3. Put the pin contacts on the arm cable and the socket contacts on the tail, so no live pin is bare when a plug is out.
4. Tie each tail's half to the bracket. Label both halves: two motor plugs on one side fit each other.
5. Switch the robot off before you pull a plug. The plugs are rated for about 30 matings.

## 2.3 First power-up

1. Control pack on. On the console (USB, 115200), type `service`, then `chassis sixwheel`, then restart the brain.
2. The console shows `Six-wheel: drive board link on J18`. Switch the motor pack on: `drive board answering`.
3. Type `status`. The six-wheel line shows the balance bar, both bogies (about 0° on a flat floor), the knees, the
   corners and the motor pack.
4. On a flat floor, type `azero`: the balance bar and both bogies now read 0°. Then set each corner straight
   with `ctrim fl 1500` (and `fr`, `rl`, `rr`), adjusting the number until the wheel points straight ahead. The
   settings are saved and sent to the drive board.
5. Type `knee drive`. The knees first go down to the home switch, then up to mid-stroke: about 3 s up from the
   bottom. Nothing moves until you ask: a fresh start never drops the body.

## 2.4 Test table

| Test | Command | Expected | Measured |
|---|---|---|---|
| Self-test, wheels in the air | `test` | each wheel forward then backward at 40 rpm: 12 of 12 checks pass | |
| Wheels in the air, straight | `drive 30 0` | all six wheels forward, the corners straight | |
| Spin on the spot | `vel 0 1` | the corners swing to about 46° (front) and 43° (rear), then the wheels turn | |
| Tight arc | `vel 0.2 2` | the outer corners stop at 60°: the arc is opened to 0.40 m | |
| Knees up | `knee up` | the body rises about 29 mm | |
| Knees down | `knee down` | the body sits down about 34 mm | |
| Knees back | `knee drive` | driving height | |
| On the floor: kerb | `go 60` toward a 150 mm kerb | climbs it; the bogie turns about 35° as the front wheel goes up | |
| Top speed | `drive 100 0` for 3 s | about 0.52 m/s | |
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
| `knees stopped: a move took too long` | an actuator stalled, or the home switch is not closing | check both actuators move; check J22; then `knee hold` |
| `Inchworm: two cycles gained under 2 cm` | the wheels dig in, or the belly is fully grounded | free it by hand; avoid that ground |
| `Another wheel moved` (self-test) | a motor or encoder cable is in another wheel's plug | match the plugs to the wiring table |
