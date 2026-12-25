# Explorer 6, lesson 3: teacher's guide

Goes with [the student sheet](lesson_3_simulator.md). **All driving results below are Simulated (2026-12-25), and the sums are
Calculated. The lesson has not been tried with students, so the times are estimates.** The PC set-up is the same as in
[lesson 1](lesson_1_teacher.md). Students need a stopwatch and a calculator.

## How to run it

- Part 1 is all calculation. Let pairs work on it together, and check the 20 degree column before they go on.
- Short of time? Give them the 32 degree column of Part 1, and keep Parts 2 and 3.
- **Leave PgUp and PgDn alone.** The simulator's knee sensors are not calibrated, so PgUp ends in a knee fault. That is a
  known limit of the simulator.
- The message of this lesson: **"strong enough" is not the same as "safe enough".**

## What students should see

### Start

1. STOP. It brakes and holds.
2. For example: anything behind it, a drop, a low block.

### Part 1

| | 20 degree ramp | 32 degree ramp |
|---|---|---|
| Force along the slope | 40 N | 62 N |
| Torque for each wheel | 0.43 N·m | 0.67 N·m |
| Share of the motor's maximum | 18 % | 27 % |
| Grip needed | 0.36 | 0.62 |

1. On dry concrete (1.0) there is enough grip for both. On wet grass (0.3) there is not enough for either.
2. Yes, with a lot to spare. (The robot limits each motor to 3 A, a little over half of its maximum. That is still enough.)
   That makes Part 3 a surprise.

The sums leave out rolling resistance and gearbox losses, and assume that the six wheels share the load equally.

### Part 2

| Setup | Calculated time | Measured time | What it says |
|---|---|---|---|
| Slope | 10.0 s | about 10.5 s | "Tilt warning: 20 deg" |
| Rough | 7.1 s | about 7.5 s | "Tilt warning: 20 deg" |
| Flat | 5.0 s | about 10.5 s | "Tilt 12 deg: select Slope. Speed capped to 0.25 m/s." |

- **Flat is the odd one.** The firmware sees more than 12 degrees of tilt, asks for Slope and slows the robot to 0.25 m/s.
  The calculation was right, but its input was wrong.
- **Why Slope and not Rough:** slower means a shorter stop and more time to react. Slope also refuses to turn on the spot,
  which can make the wheels skid sideways down the hill. Rough allows it. The driver must choose; the robot does not suggest
  Slope in Rough.
- **PLC view for technicians:** the setup is a recipe with its own limits, and the 12 degree rule is an interlock on top.

### Part 3

- It may stop at the foot first, because the lasers see the steep ramp as an obstacle. Fresh presses bring it onto the ramp.
- Then: "STOP: tilted 30 deg: held; drive it off by hand". It may say 31.
- **Up:** it does not climb. It says "Stuck: the wheels get power but do not turn". In this state the firmware allows only 20 % of the
  speed that was asked for. **Down:** it drives back down, and is free again under 27 degrees.
- **Why it refuses:** it protects against tipping, not against weak motors.
- **Tipping angle:** about 58 degrees sideways. (The lowest tipping angle in any direction is 56.8 degrees.) The 30 degree stop
  leaves room for bumps, a wheel in a hole, sensor error, a load on top and the time it takes to stop.

### Part 4

- The body tilts to about **26 degrees**, only 4 below the stop.
- If the ground already slopes, that adds up and could pass 30 degrees. The firmware refuses to start a kerb climb when the
  robot is already tilted more than 13.7 degrees.
- **Coming down:** no warning about the edge, and no stop. It drops off, one pair of wheels after the other. It may only warn
  about the tilt. Nothing on this robot looks for edges.
- **The rule:** never drive the real robot off a kerb. Switch off and lift it down with both hands under the body. See the
  [teaching rules](teaching_rules.md).

### Before you go

| Place | Answer | Why |
|---|---|---|
| 15 degree dry concrete ramp | Slope | under 20 degrees, and enough grip |
| 25 degree dry concrete ramp | refuse | over the 20 degree limit, even though the motors and grip would do |
| 15 degree bank of wet grass | refuse, or test the grip first | it needs 0.27 and wet grass may give less |
| 18 degree ramp with a 100 mm step | refuse | already over 13.7 degrees, so no kerb climb |
| 10 degree ramp to an open edge | refuse, unless the edge is fenced off | it does not see edges |

Accept other answers with a good reason. "Refuse" is a full answer, not a failure.

To measure on the real robot: tyre grip on the real floor, motor torque and current, the real mass and its height, and what
the tilt sensor reads on a known slope.

## Did it work?

Success means that most students can do these without help: explain why a robot with strong enough motors still refuses the
32 degree ramp, and give two places where they would refuse to drive. Note what confused them, and change this lesson.
