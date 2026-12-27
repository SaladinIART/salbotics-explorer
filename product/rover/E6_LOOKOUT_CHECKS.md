# Explorer 6 v1.1: the robot acts on its floor sensors (CP-N4 and CP-N5, D-048)

**Status: Simulated only.** The robot's real firmware drives the simulated robot, with sensor noise. No sensor has been bought. The
driver for the real sensor is written (CP-N7) but not tried on one. Numbers: `sim/out/e6_lookout_checks.json`; run
`sim/sil/e6_lookout_checks.py` to make them again (about 5 minutes), or add group names such as `1 3 x2`.

## In short

- **Every pass limit of D-048 holds in a room**, in 163 drives. None was changed. Flat keeps its 0.50 m/s.
- **The thinnest margin is 65 mm** where 50 mm is asked: a low block at full speed in Flat. It was 62 mm before the robot's model
  got its new weight (11.98 kg), so read it as about 60. In the extra checks, a floor edge met at an angle leaves exactly 50 mm.
- **The time the bus needs is included** since CP-N7: every picture arrives 66 ms after the sensor has it ready, the worst found in
  the driver's test. Before that, the drives assumed no delay there; it cost 1 to 5 mm.
- **It is made for indoors.** In daylight on a dark floor it holds itself to 0.10 m/s, and it refuses ramps.
- The sensors are off until `grid on` is typed once. Without them the robot drives exactly as v1.0.

## What the firmware does

Code: `firmware/lib/rover_core/src/rover_lookout.h`, called at the one place where every way of driving becomes wheel speeds. It can
only stop the robot or lower its speed, never raise it.

| What it sees, on the side it drives towards | Flat | Rough, Slope | Kerb |
|---|---|---|---|
| Sure floor edge | STOP; only straight back | the same | the same |
| Unsure, in a room | STOP | 0.05 m/s | 0.05 m/s |
| Unsure, in daylight | STOP | STOP | STOP |
| Low thing | STOP, 50 mm left | message only | message only |
| Wall behind | STOP | STOP | message only |
| Sensor lost, covered or missing | STOP; after `reset` 0.15 m/s that way | the same | the same |
| Reversing | 0.25 m/s at most | the same | the same |
| Strong daylight, forwards | 0.10 m/s at most | the same | the same |

**The two "unsure" rows and the daylight row are the owner's decision (D-048, update 2026-12-28).** Their numbers are Simulated, so the real sensor may change them. From far away a ramp top
and a drop look the same; outside Flat the robot slows and goes nearer, until it is sure.

## Results

Pass limits, written down in D-048 before any run. A room, dark grey floor, 3 noise seeds.

| Check | Passed | Worst gap left |
|---|---|---|
| 1. 50 and 100 mm blocks at 7 places across the track, Flat, 0.50 m/s | 42 of 42 | 65 mm |
| 2. Floor edges of 150 mm and 1 m, each setup at its top speed | 24 of 24 | 113 mm |
| 3. Reverse at 0.25 m/s: wall, 50 mm block, edges | 36 of 36 | 67 mm |
| 4. Level floor, 10 minutes, straight and turning: no false stop | 12 of 12 | |
| 5. Ramps of 10, 15 and 20 deg in Slope, up, over and down, both ways | 18 of 18 | |
| 6. 150 mm kerb: climbs it, then stops before the far edge | 3 of 3 | 125 mm |
| 7. A sensor goes silent, freezes or is covered: STOP in 0.5 s, then 0.15 m/s | 12 of 12 | |
| 8. A sensor missing at power-up: 0.15 m/s at most | 4 of 4 | |
| 9. The same with `rc`, `drive` and `go` | 12 of 12 | 76 mm |

In check 7, 0.155 m/s counts as 0.15 (steady speed). While speeding up it peaks at about 0.17 m/s for a moment.

Not asked for in D-048, but told all the same:

| Extra | Result |
|---|---|
| Floor edge met at 20 and 45 deg | 12 of 12, 50 mm left |
| Brackets 1 deg crooked, sideways or up and down, both ends | 36 of 36, 55 mm left |
| Level floor, tight turns and spins, three knee heights | 14 of 14 |
| Daylight, dark floor, forward, asked for 0.10 to 0.50 m/s | 30 of 30, 58 mm left |
| Daylight, reverse | 27 of 27, 66 mm left |
| **Daylight: level floor, ramps, kerb** | level floor 3 of 3 without a false stop; **both ramps refused, and it stops on top of the kerb** |
| **Over square stones under one track at a time, Rough, 0.20 m/s, both ways** | **6 of 12**: 50 mm stones 6 of 6; on 75 mm stones a wheel stalls, with or without the floor sensors (gap A9) |

## Limits

- **Daylight on a dark floor.** The sensor reaches less than half as far, so the robot holds itself to 0.10 m/s, refuses ramps at the
  foot and stops on top of a kerb. So lessons with
  the real robot stay indoors, away from sunny windows, until a real sensor has been tried.
- **Outside Flat a 50 mm block gives no message**, only 75 mm and more does, because stones of 30 to 40 mm are normal there.
- **Straight drives only for the blocks.** With the wheels steered to the full 60 deg, a tyre covers part of a view.
- **One side on a ledge of 100 mm or more: it refuses to reverse** ("floor edge behind") and lets you drive forwards. A safe stop, but
  not a real edge. The rear arm, tilted that far, also covers the outer column of the rear sensor beside it.
- **Bracket accuracy matters.** Sideways, 1 deg either way is proven. A design angle 1.5 deg wider left only 14 mm for a block in the
  middle.
- Black, shiny and wet floors, carpet and direct sun need the real sensor.

## What the proof runs found, and what was changed

| Found | Cause | Change |
|---|---|---|
| A 50 mm block at the tyre's outer side was hit | CP-N2 had only tried 50 and 225 mm from the middle | Front sensors 20 mm from the middle, 27 deg outwards, 30 deg down (were 80 mm, 5 deg, 27.5 deg); rear 25 deg outwards (was 15 deg) |
| The next front position hid the side lasers' windows | seen only when reading the CAD | 20 mm out is the free strip between the windows; it also gave the best margin |
| A block on the middle line was then seen late | each sensor sees half of it | The two middle columns confirm each other |
| False "low thing" at raised knees, "wall behind" on ramps | the rear arm's side plate half fills three corner zones and mixes with the floor | These corner zones are masked, like a light curtain's |
| A false stop about 4 m from the start | **My sensor model:** a range cut-off also deleted the floor there | Cut-off removed; CP-N2 and CP-N3 numbers made again |
| The same edge still left 49 mm once, 1 mm short | the brackets needed room anyway | Sensors 3 to 4 mm further out (CP-N6): 54 mm at worst |
| An edge met at 20 deg left 43 mm; in daylight a block was run over at 0.35 m/s | crept too fast while unsure; the short reach in strong light | 0.05 m/s while unsure (was 0.08); 0.10 m/s at most in strong light |
| "10 minutes on a level floor" was really about 3 | **My script:** turns sent in degrees, the firmware takes radians, so it refused | Units fixed; a refused command or a robot that stands still now fails the check |
