# Chapter 7: Off-road pack

**Draft (CP-O5): nobody has built the off-road pack yet.** Every step uses today's firmware; the expected readings are
Calculated or Assumptions until the first build measures them.

**What you will have at the end:** a robot on 100 mm tyres whose front axle rocks so all four wheels keep the
ground on rough paths, short grass and gravel, with a taller deck, a dry-weather cover, and (FYP Pro) a tilt guard
that stops it before it could roll over.
**Time:** about 120 minutes (Assumption).
**Tools:** chapter 1 tools, a 10 mm spanner for the M6 pivot nut, a protractor or a phone level app, a kitchen scale,
a ruler, wooden boards or books for steps (20 mm and 25 mm), a 40 mm kerb or a stack of boards, and a ramp you can
set to 20 deg (a plank on bricks).
**Before you start:** the robot passes the chapter 3 self-test 10 of 10. The off-road pack replaces the line
follower and the forklift (all three use the front of the robot): take them off first.

## 7.1 Why: keep every wheel on the ground

On a flat floor a rigid four-wheel body is fine. On rough ground one wheel drops into a dip or climbs a stone, and
a rigid body lifts the wheel diagonally opposite off the ground: that wheel spins, and a skid-steered robot loses
half its grip in turns. Farm tractors and many 4 x 4 trucks solve it with a **pivoting front axle**: the front
wheels sit on a beam that rocks about one bolt along the vehicle, so the front pair follows the ground on its own
while the rear pair carries the body. All four wheels keep pushing.

| | Today's body | With the off-road pack |
|---|---|---|
| Wheels | 65 mm | 100 mm off-road tyres |
| Ground clearance | 14 mm | 27.5 mm (lowest bolt heads; Calculated, CAD) |
| Front axle | fixed | rocks +/-10 deg on stop bolts (each front wheel +/-18 mm, Calculated) |
| Motors | 170 rpm gearbox (1:34) | 77 rpm gearbox (1:78): more torque for the bigger wheels |
| Top speed | about 0.49 m/s | about 0.41 m/s (Calculated) |
| Mass | about 2.51 kg | about 3.18 kg (Calculated, CAD) |

**Why the slower gearbox.** A 100 mm wheel needs 1.5 times the torque of a 65 mm wheel for the same push. Turning on
the spot on paving is the hardest load: each motor needs 8.58 kg·cm at stall (Calculated, `sim/offroad_check.py`,
with the kit's safety factors). The 170 rpm gearbox gives about 6.0 kg·cm (Supplier-published seller table: too
weak); the 77 rpm gearbox about 12.0 kg·cm.

**Why the pivot sits high.** The axle cradle rocks on an M6 bolt 29 mm above the axle, carried by two hangers under
the deck. A sheet-metal hole must sit at least 6 mm from a bend, which sets that height. A high pivot swings the
tyres' tops inward as the axle rocks, so the plate is narrower by the front wheels and the deck cover is narrower
than the deck.

**Steps: what it can climb (Calculated, D-026).** Driving straight at a step, the rear wheels push the front wheels
up almost a whole wheel radius, but then only the front wheels' grip pulls the rear wheels over the edge. The robot
climbs about **22 mm straight on** (27 mm with soft tread, 16 mm on grass). Bigger wheels hardly help. Driving
at a kerb at an angle, one wheel at a time, with three wheels pushing, it may climb more: we measure that (7.6),
we do not promise it.

**Tipping (Calculated).** With the axle rocking, the robot stands on a triangle (the two rear wheels and the pivot),
like a tractor. It would tip at about 45.5 deg at the earliest (nose down). The firmware warns at 20 deg and stops a
move at 30 deg (FYP Pro: the IMU measures the tilt).

## 7.2 Parts

| Part | Qty | Evidence |
|---|---:|---|
| Off-road bottom plate, 2 mm steel (windows under the front motors, narrowed by the front tyres) | 1 | CAD |
| Axle cradle, 2 mm steel, 4 bends (both front motors bolt into it) | 1 | CAD |
| Pivot hanger, 2 mm steel, 1 bend | 2 | CAD |
| Deck cover, 1 mm steel, 3 bends | 1 | CAD |
| JGA25-370 encoder gear motor 6 V, 77 rpm gearbox (1:78) | 4 | Supplier-published table, price Assumption |
| 100 mm off-road rubber tyre with hex hub (on the kit's 4 mm brass couplers) | 4 | Assumption: check the hub |
| M3 brass standoff 70 mm (deck columns) | 6 | CAD length |
| M6 x 55 bolt, nylock nut, 2 washers | 1 | CAD |
| Flanged bushing 6 x 8 x 6 mm (bronze) | 2 | Assumption |
| M6 spacer (3 mm and 7 mm) | 2 | CAD |
| M3 x 35 stop bolt, 2 nuts | 2 | CAD |

You keep from the base: the deck and everything on it, the rear brackets, the batteries and boards on the plate,
all the cables. Left over: the old bottom plate, the two front brackets, the four 170 rpm motors, the 65 mm wheels
and the 40 mm columns (keep them to turn the robot back into the standard one).

## 7.3 Build

![The front axle on its pivot](img/offroad_axle.png)

1. **Strip the base.** Battery switches off, cells out. Unplug the motor cables at the carrier. Take off the deck
   (with the carrier on it), then the wheels, motors and brackets, then everything bolted to the bottom plate.
2. **Move the plate's parts.** Bolt the battery holders, protection boards, the IMU (FYP Pro) and the switches
   onto the off-road plate in the same holes as on the old plate. The rear brackets go back on the same way as in
   chapter 1, with two 77 rpm motors.
3. **Front motors into the cradle.** Each motor's face bolts to a side wall of the cradle with its 2 M3 screws, like
   a bracket: shafts outward, motor bodies inside, the two motor ends meeting in the middle under the ears.
4. **70 mm columns.** The six columns into the plate's column holes, as in chapter 2 but taller.
5. **Hangers under the deck.** Turn the deck over. Each hanger's foot bolts under the deck with 2 M3 bolts into the
   pack grid: the rear one at the holes 40 mm ahead of the deck's centre, the front one at 80 mm, both 20 mm either
   side of the middle, uprights facing each other.
6. **Pivot.** Lower the cradle with its motors onto the plate (the motors' outer ends sit over the windows). Lower
   the deck onto the columns, with the cradle's ears between the hangers. Push the M6 bolt in from the front:
   front hanger, 7 mm spacer, the front ear (its bushing faces inward), the rear ear and its bushing, 3 mm spacer,
   rear hanger, washer and nylock nut. Tighten only until the cradle has no play along the bolt but still rocks freely by hand.
7. **Stop bolts.** Two M3 x 35 bolts down through the deck's grid holes over the cradle's top bar (80 mm ahead of
   the centre, 60 mm either side), a nut above and below the deck. Set each tip **27 mm below the deck's underside**
   (Calculated: the bar meets it at 10 deg), then lock both nuts.
8. **Tyres.** The 100 mm tyres onto the brass hex couplers on all four shafts.
9. **Cables.** Plug the four motor cables back in. The two front ones need a loop of slack where they leave the
   cradle: rock the axle from stop to stop by hand and check nothing pulls tight.
10. **Cover.** Over the deck, the open side at the back (USB and cables). The CAD has no fixing for it yet
    (Assumption: 2 cable ties through deck grid holes); write down how you held it in the build log.

![The finished off-road robot](img/offroad_robot.png)

## 7.4 Tell the firmware

The robot now has bigger wheels and a different gearbox, so its speeds and distances change. On the USB console,
robot on its stand:

1. `service` (chapter 6). Then `chassis offroad`. Expected:
   `Chassis: offroad (100 mm wheels, 77 rpm gearbox at 6 V, 3432 counts per wheel turn, top speed 0.41 m/s). Saved; run cal and test for the new wheels.`
2. `zero`, turn the front-left wheel 10 turns by hand, `cal fl 10` (chapter 3). Expected about 3,432 counts per
   turn (Calculated: 11 x 4 x 78). The off-road chassis keeps its own value; `chassis std` brings back the old one.
3. `test`. The self-test's speed window follows the motor: about 27-63 rpm instead of 60-140.
4. `service off`. `status` now ends with `| chassis offroad`.

To go back to the standard robot: rebuild it, then `service`, `chassis std`, `service off`.

## 7.5 Tilt and slip (what the robot tells you)

- **Tilt (FYP Pro):** after start-up, standing still for half a second, the robot learns which way is level. The
  phone shows a `tilt` chip: amber at 20 deg (`Tilt warning: 20 deg, warning at 20.` and one beep), red at 30 deg:
  a move stops with `STOP: tilted 31 deg: rollover guard (stop at 30 deg)` and 3 beeps. You may still drive away
  downhill. Start the robot on level ground, or the tilt is measured from a slope.
- **Wheel slip (warning only):** a wheel turning much faster than its partner on the same side, or (FYP Pro) the
  wheels' turn not matching the gyro's: `Wheel slip: rear-left.` and a `slip` chip on the phone. On loose gravel
  that is normal: slow down.

## 7.6 Test: is the pack right?

| Check | Expected |
|---|---|
| Rock the front axle by hand, switches off | it swings about 10 deg each way and stops on the stop bolts; nothing rubs, no cable pulls |
| Ground clearance | about 27 mm under the lowest bolt heads (Calculated, CAD) |
| Mass, finished, cells in | about 3.18 kg (Calculated, CAD; 3.0-3.4 kg) |
| One front wheel on a 15 mm block, paper under each rear wheel | all four wheels touch: both rear wheels grip the paper |
| `status` | the line ends with `chassis offroad` |
| `cal fl 10` | about 3,432 counts per wheel turn (Calculated) |
| `drive 100 0 2000` on a smooth floor | about 0.75 m (Calculated: 0.41 m/s for 2 s less the soft start) |
| `go 100` | drives 100 cm and stops on the mark (odometry with the 100 mm wheels) |
| A 20 mm board, straight on, `go 50 30` | climbs it with all four wheels (Calculated limit about 22 mm) |
| A 25 mm board, straight on | write it down: may not climb with normal grip (Calculated 22 mm; 27 mm with soft tread) |
| A 40 mm kerb at 30-45 deg, `go 50 30` | write it down: measured, not promised (D-026) |
| A 20 deg ramp, `go 80 40` up it (FYP Pro) | climbs; `tilt` chip about 20 deg, `Tilt warning: ...` |
| Tilt the robot by hand past 30 deg during `drive 20 0 3000` (on its stand) | `STOP: tilted ... rollover guard (stop at 30 deg)`, 3 beeps |
| Gravel or sand, `drive 60 0 3000` | `Wheel slip: ...` may appear: write which wheels |

## 7.7 Fault cards

| You see | Likely cause | Fix |
|---|---|---|
| The front axle does not rock, or rocks stiffly | M6 nut too tight, or a spacer missing | loosen the nylock nut until it swings by hand with no end play |
| The axle swings further than 10 deg, a tyre rubs the plate | stop bolts too short below the deck | set the tips 27 mm below the deck (7.3 step 7) |
| A front motor cable pulls tight at full swing | no slack loop | re-route with a loop where it leaves the cradle |
| `Refused: type service first (robot on its stand).` on `chassis offroad` | changing the chassis is bench work | `service` first (chapter 6) |
| `go 100` drives much less or much more than 100 cm | still on the standard chassis, or the old `cal` value | `chassis` shows the setting; redo `cal` |
| Self-test: every wheel `too slow` | the 170 rpm motors still fitted, or `chassis offroad` not set | check the motor labels and `chassis` |
| `tilt` chip shows 10 deg on the level | the robot started on a slope | restart it on level ground |
| `STOP: tilted ...` on a slope you meant to climb | steeper than 30 deg, or a big bump | take a gentler line; the guard is there so it does not roll |
| Stalls at a step straight on | over the straight-on limit (about 22 mm) | approach at an angle, one wheel at a time |
| `Wheel slip: ...` all the time on a floor | a tyre loose on its coupler | tighten the coupler's grub screws on the shaft's flat |

## 7.8 Keep moving: traction control, stuck and tipped over

Off the floor a robot meets three new problems: a wheel loses grip and spins, the robot gets stuck, or it falls
over. The firmware handles each one. PLC view: three interlocks, each with a clear trip condition and a clear reset.

- **Traction control** (every robot, on at first start). Every wheel has its own motor and speed loop, so a wheel
  that spins in the air or on sand does not take drive from the others, but it digs in and wastes the motor pack.
  Each scan, a wheel turning more than 15 % + 10 rpm faster than its partner on the same side is slowed down to
  that. `traction` shows it, `traction off` / `traction on` sets it (saved):
  `Traction control on: a wheel spinning faster than its partner is slowed to the partner's speed.` Turn it off
  only to measure slip (FYP experiment 10).
- **Stuck.** The wheel counters alone would say a robot with spinning wheels is moving, so the robot reads other
  signs: **stalled** (every wheel given 3 V or more turns slower than 3 rpm for 1 s: against a wall), **no
  progress** (FYP Pro: the counters show 10 cm forward but the front laser distance changes less than 4 cm: beached
  or dug in), **no turn** (FYP Pro: the wheels turn the robot 30 deg but the gyro sees less than a quarter of it),
  and **too long** (a `go` or `turn` takes twice its planned time + 2 s). The thresholds are first guesses until the
  bench build measures them.
  - **When the robot drives itself** (`go`, `turn`, `square`, your sketch's moves, `lgo`, the forklift's job) it
    tries to free itself, up to 3 times: back 10 cm, aim 20 deg off its line (left, then right, then left; for
    a `go` only), carry on with the rest of the move, turn back to the planned heading.
    `Stuck: the wheels get power but do not turn. Try 1 of 3: back 10 cm, aim 20 deg left, carry on.` then
    `Free again (try 2): carrying on.`, or after 3 tries
    `Stuck: help me (the wheels get power but do not turn; 3 tries did not free it).` and 3 beeps. It backs off
    without looking behind: keep 15 cm clear behind it.
  - **When you drive** (phone pad, `drive`, `rc`, ROS 2), it does not take over: the wheels stop so they do not dig
    in, `Stuck: the wheels get power but do not turn: wheels stopped. Drive another way (back off or turn).` and one
    beep. You decide where to go.
- **Tipped over** (FYP Pro). Leaning more than 60 deg, the robot lies on its side or roof: motors and lift off,
  `STOP: Tipped over: set me back on my wheels`, 3 beeps. Every move is refused
  (`Refused: tipped over: set me back on my wheels.`) until it has stood under 30 deg for 2 s:
  `Back on its wheels: moves allowed again.` It cannot right itself (no shell; a study looked at one).

### Test: does it keep moving?

With FYP Pro the obstacle stop would refuse moves toward the wall and the brick: type `obst off` before these
checks and `obst on` after them.

| Check | Expected |
|---|---|
| `traction` | `Traction control on: a wheel spinning faster than its partner is slowed to the partner's speed.` |
| `traction off`, switch off and on, `traction` | still off (saved); `status` shows traction off. Then `traction on` |
| On the stand, `drive 40 0 3000`, slow the rear-left wheel with a gloved hand | the front-left wheel slows down with it; with `traction off` it keeps its speed |
| Robot touching a wall, `go 100` | after about 1 s `Stuck: the wheels get power but do not turn. Try 1 of 3: ...`; 3 tries, then `Stuck: help me (...)` and 3 beeps |
| A brick in front of the robot's left half, `go 100` | try 1 (aims left) hits it again, try 2 (aims right) passes: `Free again (try 2): carrying on.`, ends on its planned heading |
| Robot touching a wall, `drive 60 0 3000` | after about 1 s `Stuck: ...: wheels stopped. Drive another way (back off or turn).`, one beep, no backing off |
| FYP Pro: a 35 mm board under the belly, a wall within 1 m ahead, `go 50 30` | `Stuck: the wheels turn but the front laser shows no progress. Try 1 of 3: ...` |
| FYP Pro: robot still, lay it gently on its side | `STOP: Tipped over: set me back on my wheels`, 3 beeps; `go 20` gives `Refused: tipped over: ...` |
| Set it back on its wheels | after 2 s `Back on its wheels: moves allowed again.` |

### Fault cards

| You see | Likely cause | Fix |
|---|---|---|
| `Stuck: the wheels get power but do not turn` at the start of every `go` on grass | a tyre rubs, or the thresholds are too tight for your ground | check every wheel turns freely (`test`); write it in the build log |
| `Stuck: the wheels turn but the front laser shows no progress` while it clearly moves | the laser sees something that moves with it (a cable, your hand, a person walking ahead) | `laser` shows the readings; clear the view |
| `Stuck: the wheels turn but the gyro shows no turn` turning on wet grass | the tyres really slide; or the IMU board is loose | turn on drier ground; tighten the IMU |
| It backs into something during a try | it does not look behind (no rear sensor) | keep 15 cm clear behind it when it drives itself |
| Never `Back on its wheels`, though it stands upright | it was switched on standing on a slope, so level is wrong | switch it on standing level (7.5) |
| A wheel still spins freely on sand | `traction off` is saved | `traction on` |

Next: the FYP guide's off-road experiments 9 to 11 ([`fyp/EXPERIMENTS.md`](../fyp/EXPERIMENTS.md), CP-O6).
