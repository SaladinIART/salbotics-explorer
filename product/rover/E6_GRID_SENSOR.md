# Explorer 6 v1.1: the grid sensors in the simulator (CP-N2, D-048)

**Status: Simulated only.** No sensor has been bought or tried. The robot's firmware acts on them
since CP-N4; the driver for the real sensor is CP-N7. **Read this page as the first study:** CP-N5 drove the real firmware and moved the
sensors ([E6_LOOKOUT_CHECKS.md](E6_LOOKOUT_CHECKS.md)). The final position is below; the view and speed tables are the first choice's.
Numbers come from `sim/out/e6_grid_check.json`; run `sim/e6_grid.py` to make them again (about a minute).

## In short

- The grid sensors see low things and floor edges that today's three lasers miss.
- **In a room, on a dark grey floor, 0.50 m/s is too fast for a floor edge.** The sums allow about 0.41 m/s forwards and
  0.37 m/s in reverse, so the agreed 0.25 m/s in reverse fits.
- **In daylight on that floor, about 0.15 m/s in both directions.** The sensor's guaranteed range is much shorter there.
- **Two sensors at the back, four in all (Owner, 2026-12-27, D-048 update).** One in the middle misses a 50 mm block in front
  of a tyre; two see it.
- **Flat keeps 0.50 m/s (settled in CP-N5).** The real firmware also stops when it is unsure, which comes sooner than these sums.
  No pass limit has been changed.

## The sensor

ST VL53L5CX. Think of 64 analogue distance inputs, each with a "quality good" bit.

| What | Value | Label |
|---|---|---|
| View | 45 x 45 deg, 8 x 8 zones (or 4 x 4, set by software) | Supplier-published (DS13754 rev 13) |
| Frames | 15 a second with 8 x 8 | Supplier-published |
| Guaranteed range on a 17 % grey card, no daylight | 900 mm inner zones, 600 mm corner zones | Supplier-published (table 20) |
| The same in 5 klux of daylight | 600 mm inner, 400 mm corner | Supplier-published (table 20) |
| Error past 200 mm, 8 x 8, grey card | 5 % without daylight, 11 % in daylight | Supplier-published (table 21, 2.7 sigma) |
| Distance reported | straight ahead, not along the slant | ST staff on the ST forum; check it on the bench |
| Two things in one zone, closer than 600 mm | merge into one reading | Assumption (given for the sister part VL53L8CX) |

A floor seen at a slant sends back much less light than a card held square to the sensor. The model counts this, together with
distance and reflectance (Assumption: a matt surface). An indoor room is taken as "no daylight" (Assumption: lamps give little
of the infrared the sensor uses); a sunny window is not.

## Where they sit

Best of 162 mountings tried at each end: no robot part in view, then the furthest worst case, with the bracket up to 2.5 deg off.

| First choice (CP-N2) | Front pair | Rear pair |
|---|---|---|
| Ahead of / behind the body's centre | 197 mm | 186 mm |
| Left and right of the middle | 80 mm | 30 mm |
| Height above the floor | 225 mm | 195 mm |
| Turned outwards | 5 deg | 15 deg |
| **Tilted down** | **27.5 deg** | **35 deg** |

**The final position (CP-N5, and 3 to 4 mm further out for the brackets of CP-N6):**

| Final | Front pair | Rear pair |
|---|---|---|
| Ahead of / behind the body's centre | 200 mm | 190 mm |
| Left and right of the middle | 20 mm | 30 mm |
| Height above the floor | 225 mm | 195 mm |
| Turned outwards | 27 deg | 25 deg |
| Tilted down | 30 deg | 35 deg |

Why it moved: driving showed that a 50 mm block at the outer side of a tyre was seen too late, because CP-N2 had only tried 50 and
225 mm from the middle. And 20 mm out is the free strip between the lasers' windows in the front wall (5 to 34 mm); the first choice
left less room for them. In the final position the rear arm's side plate fills the top outer corner of each rear view, which the firmware leaves
out, and a front tyre steered to 60 deg comes into view, which the firmware knows.

For the first choice: with the knees at both ends and the wheels steered 60 deg both ways, no wheel or arm comes into view. Those were places
in the simulator; the real brackets are next.

## On the real robot (CP-N6)

Drawn in the CAD, not made. `cad/rover/electronics_layout.py`, joints J35 to J37.

| What | How | Label |
|---|---|---|
| Brackets | One printed bracket outside each end wall, 2 M3 screws, a seat for each sensor | Design |
| Clear of | e-stop, RESET, both switches, the three lasers' views, arms and tyres: no clash in any of 81 poses | Calculated |
| Clear view | With the arms level: nothing of the robot in the zones the firmware uses, at every knee and steering end | Calculated |
| Address | All four start at 0x29, so a **hub** (TCA9548A, address 0x71) on the floor opens one sensor at a time | Design |
| Front-right laser | It used 0x29 too. The firmware now moves it to 0x2C, so 0x29 is free | Design |
| Signal cable | Hub to the spare plug J14 on the brain board (`FLR-BUS`); one 4-core cable a sensor (`FLR-FL` ...) | Design |
| Power | 5 V from the brain board's J18, not 3.3 V: four sensors take 0.38 A, 0.6 A at most | Supplier-published (95 mA typical, 130 mA maximum, +20 mA peak each) |

**Before the brain board is ordered: its fuse F4 must grow.** With the sensors the control pack gives up to 1.15 A when nearly empty
(Calculated: 0.6 A more on the 5 V side); F4 holds 1.1 A. Use a 1.85 A hold type and check that it fits the holes. The parts list has it. Without
this change the fuse could cut the brain's power on a warm day.

**Order of starting up** (for the driver, CP-N7): close all hub channels first, give the three lasers their addresses, then open the
hub one channel at a time. After a restart of the brain alone the hub may still be open, which would put two devices on 0x29.

Check on the bought parts: the carrier must be at most 13 mm wide, with its own 3.3 V regulator (both Assumptions). A wider one hides a laser's window.

## What they see

The gap from the leading tyre at which two zones of one sensor first tell of something, in mm (Simulated, dark grey floor, worst
case across the tyres' width, bracket up to 2.5 deg off):

| | Room: floor edge | Room: 50 or 100 mm block | Daylight: floor edge | Daylight: block |
|---|---|---|---|---|
| Front | 240 | 380 | 120 | 220 |
| Rear | 220 | 400 | 120 | 220 |

What is needed (Calculated: 50 mm left, braking, two frames that agree, one frame on its way, one scan): 280 mm at 0.50 m/s and
165 mm at 0.25 m/s. Turned round, that is the speed each view allows:

| | Room | Daylight |
|---|---|---|
| Front | 0.41 m/s | 0.15 m/s |
| Rear | 0.37 m/s | 0.15 m/s |

- **Low knees:** the front pair sees an edge at 180 mm in a room. The 0.15 m/s limit for low knees needs less.
- **High knees in daylight:** the front pair does not see a floor edge at all, because the nose points up. In a room it does.
- **False alarms:** none in 6 x 10 minutes of sensor noise on a level floor, robot standing still. Driving is CP-N5.
- **4 x 4 zones** would answer faster (230 mm needed at 0.50 m/s, 140 mm at 0.25 m/s) and reach further in daylight, but the big
  zones blur a low block into the floor: 140 mm at worst in a room. 8 x 8 stays.

## How the model was checked

- **Hand sums:** level floor, a wall and a floor 150 mm lower, one ray a zone. The largest difference is under 0.1 mm.
- **Datasheet range:** a big grey card is lost at the guaranteed range in inner and corner zones, both light levels, both modes.
- **The robot's own parts:** a sensor aimed at a wheel or an arm sees it.
- A plain yardstick (shorter or longer than the level floor, beyond noise and 2 deg of lean) compared the mountings. The
  robot's own logic is CP-N3 and may do better or worse.

## Not known until a real sensor is on the bench

- Black, shiny and wet floors, and carpet. They can be worse than the dark grey card.
- Direct sun, which is far brighter than the 5 klux in the datasheet.
- A cover window, which costs range, and sensors that see each other's light.
