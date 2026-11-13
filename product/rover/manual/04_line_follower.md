# Chapter 4: Line follower pack

**What you will have at the end:** the robot following a black line round the test track, with a measured lap
time and steering gains you tuned yourself.
**Time:** about 90 minutes (Assumption).
**Tools:** chapter 1 tools, the printed or taped [test track](track_oval_a4.pdf), the PC with the console.
**Before you start:** the base passes the chapter 3 self-test 10 of 10.

## 4.1 Why it works

**Seeing the line.** Each IR module shines infrared light at the floor and measures what comes back. White paper
reflects most of it; black tape absorbs most of it. The module turns that into a voltage between 0 and 3.3 V.
Some modules read high over black, some read low; the calibration finds out which.

**Why four sensors and an average.** With one sensor you only know "on the line" or "off". With four sensors
20 mm apart, a 19 mm line usually covers one sensor fully and its neighbour partly. The weighted average

```
position = (n0 x 30 + n1 x 10 + n2 x (-10) + n3 x (-30)) / (n0 + n1 + n2 + n3)      [mm, left positive]
```

gives the line's position between the sensors, smoothly, not in 20 mm jumps. `n` is each sensor's reading
scaled to 0 (white) .. 1 (black).

**Why calibrate.** No two modules read the same, and the numbers change with the room's light, the paper and
the sensor height. Calibration measures each sensor's own lowest and highest reading while the robot spins over
the line, then scales every later reading into that span. If you have met analogue inputs in a PLC, it is the
same job: raw counts in, a 0-100 % value out.

**Why a separate converter (ADS1115).** The ESP32-S3 can only measure voltages on GPIO 1 to 20, and the base
already uses every one of those that is free to use. The pack header gives you the I2C bus (two wires that can
carry many devices) and three digital pins. The ADS1115 measures the 4 sensor voltages and sends the numbers over
I2C. Reading all 4 takes about 5 ms, so every 20 ms control scan sees fresh values.

**Steering with PID.** The error is the line's position: 0 when the line is in the middle of the bar.
- **P (proportional):** steer harder the further the line is from the middle. Too little and the robot runs wide
  in curves; too much and it snakes from side to side.
- **D (derivative):** steer against how fast the error is changing. It damps the snaking, like a driver easing
  off the steering wheel before the car is straight.
- **I (integral):** adds up a small error that never goes away. A line follower rarely needs it, so it starts at
  0.

The firmware also slows down when the error is large, so curves are taken slower than straights.

**Why it stops when the line is lost.** If the line has not been seen for 0.5 s, the robot does not know where it
is. Driving on would be guessing, so it stops: `STOP: line lost (not seen for 0.5 s)`. For the first 0.5 s it
turns towards the side where it last saw the line, which usually finds it again on a tight curve.

## 4.2 Parts

| Part | Qty | RM | Evidence |
|---|---:|---:|---|
| Sensor bracket, 2 mm mild steel, one bend (flat 78.3 x 84 mm, 8 holes) | 1 | with the steel quote | CAD `cad/rover/build_line_pack.py`, DXF `cad/rover/out/quote/line_bracket_flat.dxf` |
| IR line tracking module, analogue output (Cytron) | 4 | 7.60 | Supplier-published, 10 Nov 2026 (RM 1.90 each) |
| 4-channel ADS1115 ADC module (Cytron) | 1 | 19.50 | Supplier-published, 10 Nov 2026 (backorder only: order early) |
| M3 x 10 bolt, nut, 2 flat + 2 spring washers (bracket to flange) | 4 sets | from the bolt set | CAD |
| M3 x 8 bolt, nut, flat + spring washer (modules to bracket) | 4 sets | from the bolt set | CAD |
| Jumper wires and double-sided foam tape | | about 3.00 | Assumption |
| 19 mm black electrical tape (if you tape the track) | 1 roll | about 3.00 | Assumption |

The pack weighs about **138 g** (CAD: bracket 103 g, modules, converter, bolts, wires). With it fitted the robot
needs 4.65 kg·cm of torque per motor (sizing re-run with the CAD mass and the control pack); the motors give about 8.3 (Assumption).

## 4.3 Build

![Line follower pack](img/line_pack.png)

1. **Bracket to the front flange:** the upright goes flat against the **outside** of the front flange, shelf
   pointing forwards and down. Four M3 x 10 mm bolts through the grid holes at 20 mm left and right of the middle,
   upper and lower rows: head, spring washer, flat washer on the bracket side; flat washer, spring washer, nut
   inside the flange. Reach the nuts from the side of the robot, under the deck,
   between the front and rear wheels (a 5.5 mm nut driver helps).
2. **Modules under the shelf:** each module hangs under the shelf, component side down, sensor heads at the front.
   M3 x 8 mm bolt down through the shelf and the module's hole, nut underneath. Module 0 is the **leftmost** when
   you stand behind the robot looking forwards.
3. **ADS1115** on foam tape on the front of the bracket's upright.
4. **Check the height:** robot on a flat table, ruler from the table to the sensor heads: **6.4 mm** (CAD). The
   module works from about 5 to 10 mm; bend nothing, add a washer under the module if it is too low.

### Wiring (pack header J18 on the carrier, `PACK` ribbon)

| From | To |
|---|---|
| each module VCC | 3.3 V (never 5 V: the ADS1115 runs on 3.3 V) |
| each module GND | GND |
| module 0 (leftmost) AO, module 1 AO, module 2 AO, module 3 AO | ADS1115 A0, A1, A2, A3 |
| ADS1115 VDD, GND | `PACK` ribbon pin 6 (3.3 V), pin 3 or 4 (GND) |
| ADS1115 SDA, SCL | `PACK` ribbon pin 7 SDA (GPIO 39), pin 8 SCL (GPIO 40) |
| ADS1115 ADDR | GND (address 0x48) |

Leave each module's DO pin unconnected. The ribbon's red stripe marks pin 1; the full pack header pin list is in [`WIRING.md`](../WIRING.md).

Restart the robot with the USB cable in. Expected new line at start:
`Line pack found (ADS1115 at 0x48), not calibrated: put it on the track and type lcal.`

## 4.4 The track

Print [`track_oval_a4.pdf`](track_oval_a4.pdf) at 100 % (check the 100 mm bar on each sheet) and tape the tiles
together, or lay 19 mm black electrical tape on white card using page 1's dimensions: two 600 mm straights joined
by half circles of 250 mm radius. Lap length 2,771 mm.

## 4.5 Calibrate and check the sensors

1. Put the robot on the track with the line under the middle of the sensor bar. Battery on.
2. Type `lcal`. The robot spins on the spot for 4 s so every sensor sees white and black. Expected:
   ```
     sensor 0: 2950 to 21080, line reads high: ok
     ...
   Line calibration saved.
   ```
   Your numbers will differ: what matters is `ok` on all four. The calibration is kept after power-off.
3. Type `lshow`. Slide the robot slowly sideways across the line by hand.

| Check | Expected |
|---|---|
| Line under the middle of the bar | `line at` between -3 and +3 mm |
| Robot slid to the **right** (line now under the left sensors) | position rises towards +30 mm |
| Robot slid to the left | position falls towards -30 mm |
| All sensors over white | `no line` |
| Every `0-1` value over white / over black | below 0.1 / above 0.9 |

Type `lshow` again to stop the stream.

## 4.6 First laps and tuning

**Predict first.** The firmware's simulation of this robot on this track (Assumption until you measure it) gives,
with the starting gains `lpid 1.6 0 0.1`:

| Speed | Simulated lap time | Worst distance of the bar from the line |
|---:|---:|---:|
| `lgo 40` | 13.6 s | 14 mm |
| `lgo 50` | 11.3 s | 15 mm |
| `lgo 60` | 9.8 s | 18 mm |
| `lgo 70` | 7.9 s | 21 mm |

The simulation has no wheel slip in the curves and no dust on the track, so expect your laps to be slower.

1. Put the robot on the start mark, line under the bar. Type `lgo 40`. Press Enter to stop it.
2. Time 3 laps with a phone stopwatch. Write the time per lap.
3. Then change one thing at a time and fill in the table:

| Try | Command | Lap time | What you saw (snaking? running wide? lost the line?) |
|---|---|---:|---|
| 1 | `lpid 1.6 0 0.1`, `lgo 40` | | |
| 2 | `lpid 0.8 0 0.1`, `lgo 40` | | |
| 3 | `lpid 3.2 0 0.1`, `lgo 40` | | |
| 4 | `lpid 1.6 0 0`, `lgo 40` | | |
| 5 | `lpid 1.6 0 0.2`, `lgo 40` | | |
| 6 | your best gains, `lgo 50`, then 60, 70 | | |

What to look for: lower `kp` runs wide in the curves; higher `kp` snakes on the straights; `kd` 0 snakes more;
too much `kd` makes the steering twitchy. The fastest speed that still finishes 3 clean laps is your robot's
limit for those gains.

## 4.7 Test: is the pack right?

| Check | Expected |
|---|---|
| Pack found at start | `Line pack found (ADS1115 at 0x48)` |
| Sensor height | 6.4 mm |
| `lcal` | all 4 sensors `ok` |
| Line centred | position within ±3 mm |
| `lgo 40`, 3 laps | no `line lost`; lap time near 13.6 s (expect slower) |
| Lift the robot off the track during `lgo 40` | stops within about 0.5 s: `STOP: line lost (not seen for 0.5 s)` |
| Press Enter during `lgo` | stops at once: `STOP: line mode stopped` |

## 4.8 Fault cards

| You see | Likely cause | Fix |
|---|---|---|
| `Line pack not found` | SDA and SCL swapped, ADS1115 not powered, ADDR not to GND | check the 4 wires to the pack header; restart |
| One sensor `FAIL (too little difference)` in `lcal` | module not powered, AO in the wrong ADS1115 input, sensor too high | check its wires; measure the height |
| Position goes the wrong way when you slide the robot | modules wired in the wrong order (A0 must be the leftmost) | swap the AO wires to match the table |
| Position jumps between two values | one module's AO wire loose | re-seat it |
| Robot turns away from the line and loses it | left and right swapped (A0-A3 reversed) | A0 = leftmost module |
| Snakes on the straights | `kp` too high or `kd` too low | lower `kp` or raise `kd` |
| Runs wide and loses the line in curves | `kp` too low, or speed too high | raise `kp`, slow down |
| Works on one table, not on another | lighting or surface changed | run `lcal` again on the new track |
| Stops with `line lost` on the start mark | robot started off the line | put the line under the middle of the bar |
