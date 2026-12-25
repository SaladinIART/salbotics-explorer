# Explorer 6, lesson 2: teacher's guide

Goes with [the student sheet](lesson_2_simulator.md). **All results below are Simulated (2026-12-25). The lesson has not been
tried with students, so the times are estimates.** The PC set-up is the same as in [lesson 1](lesson_1_teacher.md). Students
need a stopwatch and a calculator.

## How to run it

- Keep to the order: calculate, predict, try, explain.
- Short of time? Leave out Part 3. Parts 2 and 4 matter most.
- **Stay in Flat for Parts 1, 2 and 5,** because the numbers below are for Flat.
- A true story for the class: while this lesson was being prepared, the robot refused to turn at full speed in Rough and Slope.
  The speed limit was applied in the wrong place, and it hid the turn (A10 in [E6_GAPS.md](../E6_GAPS.md)). It is fixed.
  Somebody found it by predicting, measuring and asking why.

## What students should see

### Start

1. STOP, because it brakes and holds. The e-stop lets the robot roll.
2. Find out why it was pressed, release the e-stop, reset, then a new drive command.

### Part 1

- **Calculated:** 6.28 / 0.5 = 12.6 s. **Measured:** about 12 s (12.2 s in the rehearsal). Reaction time with a stopwatch is a
  few tenths of a second, so 11.5 to 13 s is a good result.
- The front wheels point inwards and the rear wheels point the other way, about 45 degrees each. Every wheel must roll along
  a circle around the middle of the robot. A wheel that points elsewhere is dragged sideways.

### Part 2

| | Calculated | Measured |
|---|---|---|
| Size across | 2.0 m | about 2.3 m |
| Time for one circle | 12.6 s | about 17 s |

- The outer wheels run on a circle of 1.0 + 0.25 = 1.25 m, so they would need 1.25 x 0.5 = **0.625 m/s**. The limit is
  0.50 m/s. The robot cannot do what was asked, so it turns more slowly and makes a wider circle.
- **The lesson behind it:** a command is not a result. Check the limits of the slowest or fastest part before you trust a
  calculation.
- **PLC view for technicians:** the setpoint is above what the axis can reach, so the actual value never gets there.

### Part 3

| Setup | What it does | What it says |
|---|---|---|
| Flat | turns on the spot | nothing special |
| Slope | drives a tight circle, about 0.8 m across; a quarter turn in about 11 s | "no spin on a slope; the tightest arc instead" |
| Kerb | does not move | "steering locked straight" |

- On a slope, turning on the spot can make the wheels skid sideways, down the slope.
- At a kerb the wheels must stay straight, so that both front wheels meet it together.

### Part 4

- It drives into the box at full speed, pushes and stays there. There is no STOP message, only "a wheel is held to its 3 A
  limit". It may also give a tilt warning from the bump.
- All three lasers look forward. Nothing looks behind.
- It drives over the stones without stopping. In other simulator runs, blocks of 100 mm or lower never stopped it.
- Good answers for the classroom: feet, bags, cables, a pet, anything behind it, a stair edge, thin chair legs.
- The driver looks behind before reversing, keeps the floor clear, and has a second person watching. These are in the
  [teaching rules](teaching_rules.md).

### Part 5

A scripted run took about 25 seconds. Expect one to three minutes from students. The robot parks itself about 0.4 m from the
box, by its front laser. The usual mistake is turning too close to the box, or reversing without a plan.

### Before you go

1. No single right answer. Look for a reason. A rear distance sensor that stops the robot closes the gap from Part 4. A sensor
   that looks down in front closes the one for stairs. A warning only helps if the driver has time to react.
2. Usually the circle in Part 2, because the outer wheels reach their limit.
3. For example: "Look behind you before you reverse."

## Did it work?

Success means that most students can do these without help: explain why the measured circle was bigger, and name two places
where the robot is blind, with what the driver must do. Note what confused them, and change this lesson.
