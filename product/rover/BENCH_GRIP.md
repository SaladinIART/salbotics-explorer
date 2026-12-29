# Tyre grip: the first test, before any motor

One wheel, one luggage scale and a weight. No electronics. **Why first:** below a grip of about 0.59 no motor gets the robot over its
150 mm kerb (Calculated, [E6_UNCERTAINTY.md](E6_UNCERTAINTY.md)), and nobody has measured the grip of these tyres. It is the
cheapest test that can still change the design.

**Status: written on 2026-12-29, not tried.** Buying the parts waits for the owner (D-040).

## What you need

| Item | RM | Note |
|---|---|---|
| Set of four 130 mm wheels, the robot's own | 161 | Supplier-published; they stay in use on the robot |
| Luggage scale | 20 | Assumption: price not seen |
| About 2 kg of weight, a board, tape, string, a bolt through the hub | 0 | from the house |

## How

1. Bolt the wheel to the board so that it **cannot turn**. Put the weight on the board straight above the wheel; two smooth
   runners behind it only keep the board level.
2. Weigh what the **wheel** presses on the ground: the scale under the wheel, or lift the board at the wheel with the luggage
   scale. Write it down. About 2 kg is right: one sixth of the robot (Calculated).
3. Pull the string level, slowly, in the direction the wheel rolls. Read the scale just **before it slides**.
4. Grip = pull / weight on the wheel. Do it ten times in each place. **Use the third lowest**, not the average.
5. Check yourself: the runners alone must need under a tenth of the pull. If not, subtract what they need.

Places: a dry concrete kerb, the same kerb wet, a dusty one, short dry grass, damp grass, the classroom floor.

## What the numbers mean (set before the test)

| Grip | On the kerb | On grass |
|---|---|---|
| 0.65 or more | keep the 150 mm kerb | keep the 20 degree slope |
| 0.59 to 0.65 | the kerb only just works: dry only | keep the slope |
| 0.50 to 0.59 | **no 150 mm kerb.** Lower it, or other tyres | keep the slope |
| under 0.50 | other tyres before anything else is bought | the 20 degree slope needs about 0.46: lower it |

Write the ten numbers, the place and the weather in `bench_2a_results.json`'s notes, also if they are bad.
