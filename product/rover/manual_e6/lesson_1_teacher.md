# Explorer 6, lesson 1: teacher's guide

Goes with [the student sheet](lesson_1_simulator.md). **All results below are Simulated (2026-12-25). The lesson has not been
tried with students, so the times are estimates.** No real robot is needed. Before anybody drives a real one, use the
[teaching rules](teaching_rules.md).

## Before the lesson

One PC for every one or two students (tried on Windows; Linux and macOS builds exist but nobody has tried the window there),
with Python 3.12, a copy of this repository and, once, an internet connection. On every PC, **the day before**, in the
repository folder:

```powershell
python start.py --check
```

It sets everything up, builds the robot's program and makes a short test drive. It must end with "Ready". In class:

```powershell
python start.py
```

Then try all four parts yourself. If a PC refuses, it says what to do; please [tell us](../../../CONTRIBUTING.md) too.

## How to run it

- Give students time to write the prediction before they touch a key. That is where the learning is.
- Ask "why?" before you explain.
- Short of time? Do Parts 2 and 3. They are the safety lesson.
- **PLC view for technicians:** the window is the HMI, the simulated robot is the machine and the firmware is the PLC
  program. `reset` is the restart interlock after an e-stop.

## What students should see

### Part 1

It stops by itself and stays stopped while the key is held. A stop needs a fresh key press, like a start button. Each new
press lets it creep a few centimetres closer before it stops again.

| Setup | Predicted | Measured (STOP message) | Front laser once it stands still |
|---|---|---|---|
| Flat | 465 mm | about 456 mm | about 393 mm |
| Rough | 405 mm | about 399 mm | about 362 mm |
| Slope | 365 mm | about 361 mm | about 339 mm |

- **Slower stops closer** because it needs less room to brake, so the firmware lets it come nearer.
- **The small difference:** the laser gives a new reading only about every 33 ms, and the robot moves in between. The real
  speed is also not exactly the top speed. A few millimetres either way is normal.

### Part 2

- **Letting go is much shorter:** about 0.04 m against about 0.24 m with the e-stop, both from 0.50 m/s. Reading "almost
  nothing" and "about half a floor square" is good enough.
- Letting go makes the firmware brake with the motors. The e-stop cuts the motor power, so the wheels coast.
- **The e-stop is still the right one in an emergency:** it works even if the firmware, the phone or the Wi-Fi has failed.
- After release: "Refused: reset needed". The order is: find out why it was pressed, release the e-stop, reset (**R**), new
  drive command. On the real robot there is also a RESET button to press after the red button is twisted out. The simulator
  does both with one key.
- It must not start by itself because somebody may still have their hands in it.

### Part 3

- **Let go:** it stays where it is. The motors hold it, as long as they have power.
- **E-stop:** it rolls back to the floor. In the rehearsal it rolled about 1.8 m and reached about 1.2 m/s, more than four
  times its climbing speed. The numbers depend on how far up it was.
- **Why:** the e-stop takes away the power that was holding it. A vertical machine axis without a brake drops the same way.
- Nobody stands below it. Use STOP first on a slope. The e-stop is still right if somebody is in danger and STOP does not
  work.
- This is a real open hazard of this design (H10 in [E6_SAFETY.md](../E6_SAFETY.md)), not a trick of the simulator.

### Part 4

- In Flat it stops about 460 mm from the kerb, because the lasers see a wall.
- In Kerb the **obstacle stop is off**, so the driver does its job. "Kerb: steering locked straight": both front wheels meet
  the kerb together, and no side load goes into the steering.
- It climbs in about 16 seconds, one pair of wheels after the other.

| Place | Setup | Why |
|---|---|---|
| Smooth corridor | Flat | nothing to climb; the obstacle stop is on |
| Loose gravel | Rough | slower, and it allows more tilt before it warns |
| 15 degree grass bank | Slope | over Flat's 12 degree warning; slow, and no turning on the spot |
| Single 120 mm step | Kerb | up to 150 mm, straight on |
| 25 degree ramp | none | over the 20 degree limit: do not drive it |

### Before you go

1. A good answer is a brake that a **spring closes and power opens**, so it grips whenever power is lost. That is the owner's
   preferred direction, and it is not built. Shorting the motors is a good second answer: it slows the robot to about
   0.1 m/s but does not hold it. A brake that needs power to grip is the common mistake.
2. No right answer. Ask two or three students to share theirs.
3. For example: real tyre grip, laser noise, battery sag, motor heat, loose wires, or people walking past. The simulator
   assumes these or leaves them out.

## Did it work?

Success means that most students can do these without help: put the restart steps in order, say why the robot rolled, and
explain one difference between a prediction and a measurement. Note what confused them, and change this lesson.
For a first try with one student, use the [observation sheet](lesson_1_observation.md).
