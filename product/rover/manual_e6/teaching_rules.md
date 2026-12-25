# Explorer 6: teaching rules (draft)

**Draft for the owner to check, 2026-12-25. No Explorer 6 has been built, and these rules have not been tried in a
lesson.** For polytechnic and university students (Owner). Rules marked **(P)** are new proposals; the others repeat
[E6_SAFETY.md](../E6_SAFETY.md) or the [safety checklist](../../../docs/SAFETY.md).

Print these rules and keep them with the robot.

## Who does what

- **Supervisor:** one for each robot, there the whole time it has power (P). Only the supervisor charges batteries, lets
  students use Service mode, and decides whether to go on after a fault (P).
- **Driver:** one student. Watches the robot, not the phone, and has a thumb ready for STOP.
- **Everyone else:** at least 1 m away while it can move (P, Design). Tie back long hair; no loose sleeves or cables.

## Before the first drive

1. Do the lesson in the simulator first (P).
2. The supervisor does the safety checklist and the **daily e-stop check**. If the check fails, nobody drives.
3. Clear a flat floor. Stay 2 m from stairs and edges (P, Design), and never drive on a table.
4. Start in the Slope setup, even on a flat floor: 0.25 m/s instead of 0.50 m/s, and no turning on the spot (P).

## What the robot does not see

- **Low things.** Blocks of 100 mm or lower never stopped it, and one of 150 mm did not hold it (Simulated). Keep feet,
  bags, cables and pets away.
- **Drops.** It does not look for stairs or edges.
- **Behind it.** Look before you reverse.
- **Thin posts** in line with the wheels, such as chair legs.

## Stopping

| When | Do this | What happens |
|---|---|---|
| Normal stop, and **first choice on a slope** | **STOP** on the phone, or Enter on the console | it brakes and holds while it has power |
| Someone could get hurt, or STOP does not work | **the red button**, on top of the robot, right side at the rear | motor power is cut and the wheels coast: about 24 cm from full speed on a flat floor (Simulated); **on a slope it rolls away** |

**After the red button:** find out why it was pressed, and make sure everybody is clear. Then twist it out, press RESET,
send `reset`, and give a new command. It does not move before that.

**If a laser or the tilt sensor fails,** the robot stops. The lesson stops too: only the supervisor may use `reset` and
drive it back without a laser (P).

## Slopes and kerbs: only with the supervisor beside the robot

- **Slope:** 20 deg at most, in the Slope setup, with a safety rope held from above. Nobody stands below the robot. The
  supervisor walks on the robot's right, never behind it: the red button is on the right, at the rear (P). Chock the
  wheels when it is parked.
- **Kerb:** climb straight on, in the Kerb setup, 150 mm at most. The obstacle stop is **off** in this setup.
- **Never drive off a kerb.** Switch off and lift the robot down.

## Hands, lifting and batteries

- No hands near the wheels, arms, steering corners or knees while it has power, and never under the body.
- To work on it: main switch off **and** the red button pressed.
- It weighs about 12 kg (Calculated). Switch off, then lift with both hands under the body, never by an arm or a wheel.
- Charge with a balance charger set for Li-ion, on a tile or in a fire-resistant bag, in sight. Never charge a pack that
  is swollen, dented, hot or wet.

## Stop the lesson if

the e-stop check fails, the robot moves without a command, something smells or gets hot, a wheel or arm is loose, or the
supervisor has to leave.
