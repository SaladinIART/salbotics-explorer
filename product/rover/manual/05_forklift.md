# Chapter 5: Forklift pack

**Draft (CP-S6, firmware CP-S7): nobody has built the forklift yet.** Every step and test below runs on today's
firmware; the expected readings are Calculated or Assumptions until the first build measures them.

**What you will have at the end:** a forklift that lifts a 300 g box 80 mm, steers its rear wheels like a real
forklift and senses the load with the laser on its forks.
**Time:** about 150 minutes (Assumption).
**Tools:** chapter 1 tools, a multimeter, a small Phillips screwdriver (servo horn), a 1.5 mm hex key (coupler grub
screws, Assumption: check yours), light machine oil, a kitchen scale, a book about as thick as the scale, a 300 g load
(a small box with coins, taller than 30 mm).
**Before you start:** the base passes the chapter 3 self-test 10 of 10. If the line follower pack is fitted, take it
off: the line bracket and the forklift mast use the same holes on the front flange.

## 5.1 Why it works

**The lead screw is a ramp wrapped round a rod.** Every turn of the screw lifts the nut by its lead, 2 mm. The motor
turns many times for a small lift, so a small motor gives a large force: lifting the forks and a 300 g box needs only
4.86 N·mm at the screw, and the motor can give 212 N·mm before it stalls (43.5x, Calculated). Most of the motor's
work goes into thread friction (the screw is 36 % efficient, Calculated). That friction is also why the forks stay
up with the motor off: the friction angle (8.8°, 5.9° well oiled) is bigger than the thread's lead angle (5.2°), so
the load cannot push the nut back down the ramp. That is called **self-locking**.

**Why the limit switches are normally closed and in series.** Both switches are closed while the forks are between
the top and the bottom. They are wired one after the other to GPIO 47, which the ESP32 pulls up to 3.3 V. The pin
reads low while the loop is closed and high if either switch opens **or any wire breaks**. A broken wire therefore
stops the lift instead of hiding a limit. If you have wired an emergency-stop circuit in a machine, it is the same
idea: the safe state is the one you get when something comes loose.

**Centre of mass and tipping.** A forklift tips forward about its front wheels. The load on the forks pulls the nose
down; the robot's own weight behind the front axle holds it back. With the steering bogie, most of the extra 892 g
(CAD) sits far behind the body and works as a **counterweight**, like the heavy block on the back of a real forklift:

| | Without the bogie | With the bogie |
|---|---:|---:|
| Centre of mass behind the front axle, 300 g load | 29.8 mm | 95.5 mm |
| Static tipping margin (holding moment / tipping moment) | 2.19 | 5.76 |
| Load that would tip it at rest | 1177 g | 3816 g |

All Calculated from the CAD (`sim/forklift_check.py`). **Braking** pushes forward at the centre of mass, which is
high up when the load is raised, and that is why real forklifts brake gently. This one cannot tip on a hard stop:
lifting the rear wheels needs 16.14 m/s², and the tyres can only grip about 6.87 m/s² before they slide (Calculated).

**Steering instead of skidding.** The base turns like a tank: the left and right wheels run at different speeds and
the tyres drag sideways. A forklift keeps its front wheels on a fixed axle and steers its rear wheels, so the whole
robot turns about a point on the front axle's line and every wheel rolls on its own circle without scrubbing. The
bogie's angle comes from where its kingpin has to go:

```
bogie angle = atan2(-L x w, v)        L = 312 mm (front axle to kingpin), v = forward speed, w = turn rate
```

Driving straight (w = 0) gives 0 deg. Turning on the spot (v = 0) gives +/-90 deg: the bogie stands across the robot
and the body pivots about the middle of its front axle. Because nothing scrubs, the drive motors need 3.72 kg·cm
each with the loaded forklift instead of 7.76 kg·cm as a skid-steer (Calculated).

**Why the rear motors help the servo.** Turning the bogie with its wheels standing still means twisting two rubber
tyres on the floor: the servo alone would need 9.72 kg·cm, close to its 10.2 kg·cm stall (Supplier-published). So
whenever the bogie has to swing, the firmware runs the two rear motors in opposite directions so the wheels roll it
round. The servo then only sets and holds the angle: 0.66 kg·cm (Calculated). That is also why a stop holds the bogie
exactly where it is: it must not swing while the wheels are braked.

**The laser on the forks.** The mast stands in front of the deck bracket's front laser and blocks it, so with the
forklift that sensor rides on the carriage, between the forks, 29 mm above the fork tops (CAD). Driving up to a box,
its reading falls; while the forks carry the box, it stays short. The robot can tell "carrying" from "empty".

## 5.2 Parts

Lift (`FORKLIFT.md`; steel from the CP-3 quote, DXFs in `cad/rover/out/quote/`):

| Part | Qty | Evidence |
|---|---:|---|
| Mast, 2 mm mild steel, 2 bends (flat 248.7 x 64 mm) | 1 | CAD |
| Fork carriage, 2 mm mild steel, forks bent forward (flat 153.3 x 100 mm) | 1 | CAD |
| Nut bracket, 2 mm mild steel (flat 57.1 x 24 mm) | 1 | CAD |
| 8 mm smooth rod, cut to 178 mm | 2 | CAD length; rod Assumption |
| SC8UU linear bearing block | 2 | Assumption |
| 8 mm shaft collar | 4 | Assumption |
| T8 lead screw, 2 mm lead, cut to 114 mm, with brass nut | 1 | CAD length; screw Assumption |
| 3 mm to 8 mm flexible coupler | 1 | Assumption |
| N20 6 V 320 rpm gear motor (Cytron) and its bracket | 1 | Supplier-published (motor) |
| Dual H-bridge module (MX1508 or DRV8833 class) | 1 | Assumption |
| Micro limit switch, normally closed contacts used | 2 | Assumption |
| M3 x 10 bolt, nut, 2 flat + 2 spring washers (mast to flange, as the line bracket) | 4 sets | from the bolt set |
| M4 bolts (bearing blocks to carriage) | 8 | from the bolt set |

Steering (D-024; sizes of the bought parts are Assumptions from typical listings, measure yours first):

| Part | Qty | Evidence |
|---|---:|---|
| Steering arm, 2 mm mild steel (on the rear flange) | 1 | CAD, 404 g |
| Bogie plate, 2 mm mild steel, 104 x 168 mm | 1 | CAD, 269 g |
| Lazy-susan bearing, 4 in (100 mm) | 1 | Assumption |
| Steering servo, 10 kg·cm metal gear (MG996R class), with a round horn | 1 | Assumption |
| PCA9685 16-channel servo board | 1 | Supplier-published |
| LM2596 module, set to 6.0 V | 1 | Supplier-published |
| M3 brass standoff 10 mm (bogie to brackets) | 4 | CAD |
| M3 brass standoff 8 mm (servo on the arm) | 4 | CAD |
| M3 brass standoff 6 mm (the two boards) | 8 | CAD |
| M3 brass standoff 3 mm (horn spacers) | 2 | CAD |
| M3 x 10 bolt (arm to flange 4, brackets to standoffs 4, plate to standoffs 4) | 12 | CAD |
| M3 x 8 screws (bearing 8, servo tabs 4, boards 8, horn 2) | 22 | Assumption: check against your bearing and servo |

Cables (pre-made, `WIRING.md`): `MOT-RL-FK`, `MOT-RR-FK` (500 mm, replace `MOT-RL` and `MOT-RR`), `SRV-PWR`,
`SRV-6V`, `I2C-SRV`, the longer `LAS-F` (450 mm, FYP Pro), and the pack's lead to the `PACK` ribbon.

The lift pack weighs 714 g and the steering adds 892 g (CAD). With the control pack (D-025) and a 300 g load the robot weighs about 4.42 kg.

## 5.3 Build the lift

![Forklift pack](img/forklift_pack.png)

1. **Mast to the front flange.** Flat against the outside of the flange, arms pointing forward. Four M3 x 10 mm
   bolts in the pack grid (the line bracket's holes): head, spring washer, flat washer on the mast; flat washer,
   spring washer, nut inside the flange.
2. **Bearing blocks to the carriage.** Two SC8UU blocks on the back of the carriage plate, 4 M4 bolts each. Leave
   them finger-tight for now.
3. **Rods.** Slide each 8 mm rod down through the mast's top arm, through its bearing block, into the bottom arm.
   One collar above and one below each arm. Push the carriage up and down by hand: tighten the block bolts only where
   it slides freely over the whole travel. If it sticks, the rods are not parallel: loosen the collars and re-align.
4. **Nut bracket and nut.** The bracket bolts to the carriage, the brass nut to the bracket.
5. **Screw, coupler, motor.** N20 motor on its bracket on the top arm, shaft down. Coupler on the motor shaft with its
   grub screw **on the shaft's flat**; the screw into the coupler from below, through the nut. Turn the coupler by
   hand: the carriage must move along the whole 80 mm without binding. One drop of oil on the screw.
6. **Limit switches.** One at the bottom of travel (opens when the forks reach 5 mm above the floor) and one at the
   top (opens at 85 mm). Use each switch's common (C) and normally closed (NC) tabs.
7. **H-bridge module** on foam tape on the deck, near the front.
8. **FYP Pro: front laser to the carriage.** Move the front laser from the deck bracket to the carriage: upright
   between the forks, facing forward, 2 M3 x 10 bolts in the two vertical slots. Its beam must clear the fork tops
   (29 mm above them in the CAD). Use the pack's longer `LAS-F` (450 mm) with a loop for the lift, tied so the forks
   cannot pinch it.

### Lift wiring (pack header J18 on the carrier, `PACK` ribbon)

| From | To |
|---|---|
| H-bridge VM (motor supply), GND | `PACK` VBAT_PACK, GND (the motor pack, fused on the carrier) |
| H-bridge IN1, IN2 | `PACK` GPIO41, GPIO42 |
| H-bridge OUT1, OUT2 | N20 lift motor |
| Bottom switch C | `PACK` GPIO47 |
| Bottom switch NC | top switch C |
| Top switch NC | `PACK` GND |

The ribbon's red stripe marks pin 1; the full pin list is in [`WIRING.md`](../WIRING.md).

**Check the limit loop now (no firmware needed).** Both switches off, `PACK` ribbon unplugged at the carrier. Multimeter on
resistance between the GPIO47 wire and GND at the pack end:

| Forks | Expected |
|---|---|
| Halfway | near 0 ohm (both switches closed) |
| Press the bottom switch by hand | open (OL) |
| Press the top switch by hand | open (OL) |

## 5.4 Build the steering bogie

![Steering bogie](img/steering_bogie.png)

1. **Take the rear drive off the base.** Unplug `MOT-RL` and `MOT-RR`. Remove the rear wheels, then the two rear
   brackets with their motors still on (keep the bolts). Keep `MOT-RL` and `MOT-RR` for when the forklift comes off.
2. **Standoffs under the bogie plate.** Four 10 mm standoffs, M3 x 10 bolts down through the plate.
3. **Brackets onto the bogie, turned over.** Each rear bracket upside down, its foot against the standoffs, M3 x 10
   bolts up into them. Upside down, the axle stays at 32.5 mm above the floor, as on the base (CAD). Wheels back on;
   tighten the coupler set screws on the shaft's flat.
4. **Lazy-susan bearing.** Its lower plate to the bogie plate (4 M3), centred on the kingpin hole.
5. **Arm to the rear flange.** Four M3 x 10 bolts into the rear flange's pack grid, nuts inside. The arm's tab sits
   4.5 mm clear of both power switches (CAD): if it touches a switch, it is in the wrong row of holes.
6. **Bearing to the arm.** The bearing's upper plate to the arm (4 M3). The bogie now turns under the arm.
7. **Servo on the arm.** Four 8 mm standoffs on the arm, the servo upside down on them, spline through the arm's
   16 mm hole.
8. **Horn to the bogie.** Straighten the bogie by hand. Two 3 mm spacers on the bogie plate; the round horn on them
   (2 M3). Push the horn onto the servo spline without turning the servo, then fit the servo's own horn screw
   through the plate's access hole. A small error is trimmed in 5.6.
9. **Boards on the arm.** PCA9685 and the 6 V module on four 6 mm standoffs each.
10. **Set the 6 V module before anything is connected to its output.** `SRV-PWR` from J19 to the module's input,
    **motor** switch on (J19 is fed by the motor pack), multimeter on the output, turn the module's screw to **6.0 V** (the servo's highest rated voltage,
    Assumption from MG996R class listings). Motor switch off.
11. **Cables** (`WIRING.md`, forklift pack cables):
    - `MOT-RL-FK` and `MOT-RR-FK` from J10 and J12 up through the bogie plate's 16 mm hole and the bearing's centre,
      along the arm, over the deck's rear edge. Leave the loop above the bearing slack: the bogie turns it +/-90 deg.
    - `SRV-6V` from the module's output to the PCA9685 V+ terminal.
    - `I2C-SRV` from J14 to the PCA9685 header. VCC is 3.3 V logic: never 6 V on this lead.
    - The servo's own lead into the PCA9685's channel 0 (brown or black wire to GND).
12. **Swing check by hand.** Both switches off. Turn the bogie slowly from one end to the other (+/-90 deg). Nothing may
    touch: the CAD keeps at least 4 mm between the bogie and the body or arm. Watch the motor cables follow without
    pulling.

## 5.5 First power-up and servo trim

1. **Straighten the bogie by hand** before switching on: at power-on the servo centres it and drags the tyres once.
2. Both switches on, USB cable in, console open. Expected line at start:
   `Forklift steering found (servo board on J14): bogie straight, the rear wheels steer.`
3. Type `status`. Expected: `| bogie 0 deg` at the end of the line.
4. **Trim the centre** (a service job: type `service` first, robot on its stand, then `service off` after step 5's
   direction check is set). Look down from above: the bogie plate's sides must be parallel to the body's sides. If the
   bogie points a few degrees off, move the servo's centre with the console: `strim 1500` is the start (Assumption),
   about 11 us per degree (2000 us for 180 deg, Assumption), for example `strim 1520`. Repeat until it is straight.
   `strim` alone shows the setting; it is saved and kept after power-off. A longer pulse turns the bogie left.
5. **Check the direction**, on the floor, hand on Enter: type `drive 0 30 1000` (in `drive`, a positive turn is to
   the right). The bogie must swing **anticlockwise seen from above** until its wheels point to the robot's left
   (`status`: about `bogie 90 deg`), and the body then pivots right about the middle of its front axle. If the bogie
   swings the other way, the servo fights the motors and it judders: stop, type `service`, flip the direction
   with `strim 1520 -1` (your centre, then -1), and `service off`.
6. **Home the lift.** Expected line at start: `Forklift lift found (limit loop closed): type fhome before fork.`
   Type `fhome`: the forks run down until the bottom switch opens, then up until it closes again; the console says
   `Lift: forks homed (0 mm, just above the bottom switch)`. That is the forks' rest position: the loop reads closed
   at the next power-on. If the start-up line says `lift locked`, the forks were left on a switch (or a wire is
   loose): switch off, turn the coupler by hand until the forks are off the switch, switch on again.
7. **From the phone.** At start the console prints `Phone dashboard: join Wi-Fi Salbotics-..., password ...`: join
   that Wi-Fi on the phone and open `http://192.168.4.1` (no app, no internet). With the forklift fitted, a
   **Forklift** card appears under the drive pad: the fork height, the lift's state (`not homed`, `idle`,
   `moving` ...), the limit loop, `load yes` / `load no` (FYP Pro lasers) and the bogie angle. Tap **Take control**,
   then **Home**; once homed, **Down** (0 mm), **Carry** (20 mm: just raised, so stops ramp down) and **Top**
   (78 mm), or drag the **Height** slider and let go. Lift messages and refusals show at the top of the page. STOP
   on any phone stops the lift; so does the driving phone leaving. Servo trim stays on the console.

## 5.6 Test: is the pack right?

**Steering:**

| Check | Expected |
|---|---|
| Start-up | `Forklift steering found` |
| `status`, robot standing | `bogie 0 deg` |
| `go 100` | drives 100 cm straight; the bogie stays at 0 deg; no crabbing sideways |
| `turn 90` | the bogie swings to -90 deg in about 0.75 s (120 deg/s, Assumption), then the robot pivots 90 deg left about the middle of its front axle |
| `square 50` | ends near where it started (odometry from the front wheels and the gyro) |
| A figure of eight from the phone dashboard | no rubber marks and no scuffing sound while the bogie swings |
| Unplug `I2C-SRV`, then `turn 30` | stops within 0.1 s of the bogie starting to move: `STOP: steering servo board not answering (J14): check the cable, then restart` |
| Unplug `I2C-SRV` while driving straight (`go 100`) | stops within about 0.3 s: the board is written at least every 0.2 s |
| Any stop | the bogie stays at its angle |

**Weight on the rear wheels (no firmware needed, predict then measure).** Robot on a flat table, the 300 g load on
the lowered forks. The bogie wheels on the kitchen scale, a book of the same height under the front wheels so the
robot stands level. Predicted rear axle load: **13.27 N, a scale reading of about 1.35 kg** (Calculated, 31 % of the
weight). Write your reading and explain the difference in your report.

**Lift:**

| Check | Expected |
|---|---|
| Limit loop by multimeter (5.3) | closed halfway, open at either switch (no firmware needed) |
| Push down on the raised forks with both switches off | they do not move: self-locking (no firmware needed) |
| `fhome` | the forks run down until the bottom switch opens, then just above it: `forks homed (0 mm ...)` |
| `fork 78` | the forks rise 78 mm in about 7.5 s at 6 V (Calculated: 10.4 mm/s); `status`: `fork 78 mm, loop closed` |
| `fork 78` with the 300 g load | the same time within about 10 %; the robot does not lean forward |
| `fork 0` | back down to home in about 7.5 s |
| Pull the GPIO47 wire off during `fork 78` | the lift stops, backs off for 2 s, then `Lift: the limit loop stays open: a switch wire is loose` and 3 beeps |
| Motor running against a jammed carriage | the lift stops after its time-out: `Lift: the lift ran 12 s without arriving ...` |
| Phone: **Take control**, **Home**, then **Carry** | the card shows `forks 20 mm`, `idle`, `loop closed`; the slider reads 20 mm |
| `fork 60` typed during `drive 30 0 3000` | `Lift waits: the robot is still moving ...`; the forks rise only once the robot has stopped |
| `go 50` with the forks at 60 mm | drives at half its usual speed: above 20 mm the top speed is 50 % |
| `go 50` towards the box, forks down | within 300 mm of the box the robot creeps at about 0.14 m/s (Assumption: check it) |
| `drive 40 0 1000` with the forks at 60 mm | the robot slows to a stop over about half a second at the end, not at once |
| `laser`, forks empty, then the box on the forks | the front reading drops to the box and stays short; after 0.5 s `status` says `load yes` |
| Drive up to the box with the forks down | the robot does not stop for it: with the forklift the front laser senses the load, and only the two 45 deg side lasers stop the robot (a thin post dead ahead between their beams is not seen) |

## 5.7 Fault cards

| You see | Likely cause | Fix |
|---|---|---|
| Carriage sticks on the way up or down | rods not parallel | loosen the collars and the block bolts, slide the carriage, tighten where it runs free |
| Lift stops halfway | a limit-switch wire is loose: the fail-safe working | check the loop with the multimeter (5.3) |
| Motor hums, nothing moves | coupler grub screw not on the motor shaft's flat | turn it onto the flat and tighten |
| Forks creep down with the motor off | screw over-oiled or the nut worn | wipe the screw; replace the nut if it rattles |
| Limit loop reads open with the forks halfway | a switch wired C to NO instead of C to NC | move the wire to the NC tab |
| No `Forklift steering found` at start | `I2C-SRV` not plugged into J14, or SDA and SCL swapped | check the lead; restart |
| The bogie turns the wrong way, the robot judders on `turn` | servo direction | `strim <your centre> -1` (5.5) |
| The robot crabs sideways driving straight | servo centre off | trim it with `strim` (5.5) |
| The bogie judders while swinging, tyres scuff | `MOT-RL-FK` and `MOT-RR-FK` swapped left for right: the rear motors fight the servo | swap them at J10 and J12 |
| The servo buzzes and the module gets hot | module not at 6.0 V, or `SRV-6V` wired backwards | motor switch off; re-set the module (5.4 step 10) |
| `steering servo board not answering` | `I2C-SRV` loose, or the board lost its power | re-seat the lead; restart (the robot refuses to move until restarted) |
| A rear motor cable pulls tight at full swing | cable loop above the bearing too short | re-route with more slack through the bearing's centre |
| `lift locked` at start | the forks were left on a switch, or a switch wire is loose | wind the forks off the switch by hand, check the loop (5.3), restart |
| `fhome` ends with `the bottom switch was not reached` | the lift motor runs the wrong way (the forks went up), the switch is not wired, or the coupler slips | watch the forks during `fhome`; if they rise, swap the two lift motor wires at the H-bridge |
| `Lift refused: lift not homed` | `fork` before `fhome`, or the lift was stopped while homing | type `fhome` |
| `Lift waits: the robot is still moving` | a lift command while the wheels turn: the forklift rule is lift only when stopped | stop the robot (Enter, or let the move end); the forks then move by themselves |
| `Waiting for the lift: ...` | a move while the forks run | wait: the move starts when the forks stop |
| The robot crawls with a box on the forks | the front laser sees the box (under 300 mm), so the robot creeps at about 0.14 m/s: its front obstacle check is blind | expected (a real driverless truck slows down the same way); lower the box and drive away to go faster |
