# Explorer 6 v1.1: the floor logic (CP-N3, D-048)

**Status: Simulated only.** The logic is written and tested, but the robot does not act on it yet (CP-N4), and no sensor has been
bought. Code: `firmware/lib/rover_core/src/rover_floor.h`. Numbers: `sim/out/e6_floor_check.json`; run `sim/e6_floor.py` to make
them again (under a minute).

## In short

- Each grid sensor's 64 distances become one answer, 15 times a second: **floor, low thing, floor edge, unsure** or **sensor fault**.
  It works like a PLC block that turns raw analogue inputs into clear signals.
- **No ramp up to 20 deg is ever called an edge**, up, over the top or down, forwards or in reverse.
- **"Unsure" is an honest fourth answer.** From further away, the top of a ramp and a real drop look the same: the far zones go
  blank. The logic says so and does not guess. Closer in, it knows.
- **What this means for driving is the owner's choice (open, before CP-N4):** outside Flat the robot can only be sure of an edge at
  about 90 mm in a room, so it must already be going slowly there.

## How it decides

Each of the 8 columns is read outwards from the tyre, nearest zone first. A floor may bend by up to 23 deg from one zone to the
next (a 20 deg ramp plus a little). So from the last piece of floor there is a cone where floor can be:

| The next zone reads | Answer |
|---|---|
| above the cone | low thing (or a wall, when it goes on above the view) |
| inside the cone | floor; the walk goes on from there |
| more than 50 mm down and below the cone | edge |
| nothing, though even the steepest allowed ramp would have answered | edge |
| nothing, where a level floor would have answered but a ramp might not | unsure |
| nothing, where a level floor would not have answered either | no news |

Two columns side by side and two frames running must agree, so one mad zone changes nothing.

- **Flat is stricter for low things.** There the floor may rise by only 10 deg, so a 50 mm block is told sooner. A steep ramp in
  Flat therefore counts as a thing.
- **Knees:** the body's height and tilt at each knee position are in the code (Simulated, checked at five positions).
- **Zeroing:** over a level floor in Flat, each zone slowly learns its own small error, at most 12 mm. It cannot learn away a foot.
- **The edge check rests** while the nose is over 22 deg up, or over 11 deg in Kerb, where a climb passes through 12 to 26 deg.
- **Fault:** covered (16 zones nearer than 80 mm) or frozen (5 identical frames, 0.33 s). A sensor that sees nothing at all is an
  edge, not a fault, because after `reset` a fault may be crawled on and an edge may not.

## Results

60 runs of each scene with sensor noise, dark grey floor (17 %), the sensor's guaranteed ranges. "Room" has no daylight, "daylight" is
5 klux. Gaps are from the leading tyre when the answer first comes, worst run, in mm (Simulated).

| Scene | Room, front | Room, rear | Daylight, front | Daylight, rear |
|---|---|---|---|---|
| 50 mm block, worst place | 262 | 239 | 97 | 123 |
| 100 mm block, worst place | 361 | 370 | 163 | 156 |
| Wall | 525 | 420 | 262 | 272 |
| Floor edge: unsure from | 361 | 255 | 163 | 173 |
| Floor edge: sure from | 97 | 90 | **not in time** | **not in time** |

- **Ramps of 10, 15 and 20 deg:** 0 false edges in 720 drives. "Unsure" comes at every ramp top.
- **Level floor:** no false answer of any kind with straight brackets, at five knee heights, 8 x 10 minutes for each sensor and setup.
  With a bracket 2.5 deg off, 5 false low things in all, only in daylight with the knees high.
- **150 mm kerb in a room:** no false edge while climbing; the far edge is sure 144 mm before the tyre.
- **30 mm stones:** never an edge, sometimes a short "unsure".

What is needed to stop with 50 mm left (Calculated, CP-N2): 280 mm at 0.50 m/s, 165 mm at 0.25 m/s and 119 mm at 0.15 m/s.
Turned round:

- **Flat, room:** if "unsure" also stops the robot, an edge allows 0.50 m/s, and a 50 mm block about 0.46 m/s. CP-N5 settles it.
- **Outside Flat, room:** to stop only when sure, the robot must slow to about 0.08 m/s while it is unsure.
- **Daylight on a dark floor:** it is sure of an edge too late at any speed. Only stopping at "unsure" is safe there, which also
  stops it at ramp tops. A 50 mm block at the tyre's outer side allows only about 0.10 m/s.

## Limits

- Lighter floors should do better. Black, shiny and wet floors need the real sensor.
- The sideways edge of a ramp or a table, met at an angle, has not been tried. Nor has turning on the spot (CP-N5).
- The memory of the floor just passed assumes straight driving. The firmware must call `forget()` when the robot turns (CP-N4).
- The sensor must report how bright the daylight is, so the logic knows its reach (CP-N7).
