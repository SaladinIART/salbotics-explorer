# Explorer 6, lesson 4: find the dead motor, then decide

**For polytechnic and university students. About 60 minutes, in the simulator only.** Do lessons 1 to 3 first. You need a
stopwatch, a calculator and the printed page [what to do if...](what_to_do.md).

Name: ______________________  Date: ______________

**Afterwards you can:** explain how a machine finds a fault that nobody can see, choose the first thing to check from the
symptoms, and decide what a damaged robot may still do.

**The rule is the same: predict first, then try it.** Drive **straight backwards** (Down key) in Parts 1 and 3. The simulated
floor behind the robot is empty. On a real floor somebody must look behind it first.

## Start (5 min)

1. Slope or Flat for a 15 degree ramp? ______________________
2. The robot has six wheels, each with its own motor. One motor wire breaks. **Predict:** what will you see? ______________________

## Part 1: can you see it? (10 min)

**Fault cards** hide a fault in the robot. F6 is card A, F7 is card B, F8 is card C and F9 is card D. One of the four robots is healthy.

1. Press **F1**, then **F6**. Drag the mouse to see all six wheels. Hold Down for **5 seconds** and let go.
   Do all wheels turn? ______ Which motor do you think is dead? ______________________
2. Press **F7** and do the same. Can you see a difference between A and B? ______________________
3. Each wheel has a sensor that counts its turns. Why does the wheel of a dead motor still turn and count? ______________________
4. Press **F6** again and hold Down until something happens. Time: ______ s. What did it say? ______________________

## Part 2: how did it know? (10 min)

The robot measures only one current: the total from the battery. While it drives, it gives **one motor at a time** a small extra
push and looks for the answer in the battery current.

> answer = measured change / expected change

These numbers are an example, not a measurement:

| Motor | Expected change | Measured change | Answer |
|---|---|---|---|
| rear-left | 0.30 A | 0.29 A | ______ |
| middle-left | 0.30 A | 0.26 A | ______ |
| front-left | 0.30 A | 0.32 A | ______ |
| rear-right | 0.30 A | 0.02 A | ______ |
| middle-right | 0.30 A | 0.28 A | ______ |
| front-right | 0.30 A | 0.33 A | ______ |

1. A healthy motor answers close to ______. A dead motor answers close to ______. Which one is dead here? ______________________
2. Why does the robot push one motor at a time, and not all six together? ______________________
3. The current sensor is never exactly right. Why does the robot ask several times before it stops? ______________________

## Part 3: four robots, four decisions (15 min)

Each driver board feeds two motors:

| Driver 1 | Driver 2 | Driver 3 |
|---|---|---|
| rear-left, middle-left | front-left, rear-right | middle-right, front-right |

Press **F1**, then a card. Hold Down until the robot stops, or for **20 seconds**. Then find the row in *What to do if...*.
After `reset` (**R**), drive on for a few seconds and **read the message again**: it can name more motors later.

| Card | Dead motors | How many still work? | Your decision | What you check first |
|---|---|---|---|---|
| A (F6) | | | | |
| B (F7) | | | | |
| C (F8) | | | | |
| D (F9) | | | | |

1. Card A: both dead motors have something in common. What is the most likely cause? ______________________
2. One card said nothing in 20 seconds. In 40 test drives with one dead motor, the robot found 35. What can you say about this
   robot, and what can you **not** say? ______________________
3. Card D: press **R**. What happens, and why is the robot so strict? ______________________
4. Go back to card A and let it stop. Press **Backspace** (a restart) and drive again. Is the fault repaired? ______________________

## Part 4: the same fault on a slope (10 min)

Press **F3**, then **F8** (card C), then **3**. This is the 20 degree ramp.

1. **Predict:** card C on a slope. Can it still climb? ______________________
2. **Try it.** Hold Up until it stops because of the motors. Write down which it names: ______________________
3. Let go and wait 3 seconds. Does it roll back? ______________________
4. On a real robot, what do you do **before** you press `reset`? ______________________
5. Press **R** and hold Up again. What happens? ______________________
6. Hold Down until it is on the flat floor. If it stops on the way, read the message, press **R** and go on.
   How many motors has it named now? ______
7. A robot can know less than the truth. What does that mean for the person who drives it? ______________________

## Before you go: what do you do? (10 min)

Use *What to do if...*. You are the supervisor of a **real** robot.

| Situation | What you do, in order |
|---|---|
| Flat floor: "motor not pulling: front-right" | |
| Half way up a 15 degree ramp: three motors named | |
| On a ramp: four motors named | |
| It drives normally, but one corner wheel points the wrong way | |
| After a repair, the robot drives for 5 seconds without a message | |

You may add **one** sensor to this robot to find faults faster. Which one, and where? ______________________
