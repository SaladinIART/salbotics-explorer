# Explorer 6, lesson 4: teacher's guide

Goes with [the student sheet](lesson_4_simulator.md). **All driving results below are Simulated (2026-12-28). The lesson has not
been tried with students, so the times are estimates.** The PC set-up is the same as in [lesson 1](lesson_1_teacher.md). Print
[what to do if...](what_to_do.md) for every pair.

## How to run it

- Do not tell the class which card is which. The window does not tell either.
- F6 to F9 restart the scene you are in with that card. F1 to F5 give a healthy robot. Backspace restarts and keeps the card.
- Drive **straight**. While it steers a lot, the robot needs longer to find a dead motor, and near the box it stops for the box.
- Short of time? Leave out the table in Part 2, and keep Parts 3 and 4.
- The message of this lesson: **a message is evidence, not the whole truth. "No message" is weaker evidence still.**
- **PLC view for technicians:** the nudge is like pulsing one output at a time and watching one shared current meter. The steps by
  number of motors are like a machine that runs reduced with one fault and locks out when it can no longer stop safely.

## The answers to the cards

| Card | Dead motors | Still work | Message after about | What the card page says |
|---|---|---|---|---|
| A (F6) | rear-left, middle-left | 4 | 9 s | `reset`, then drive it back slowly |
| B (F7) | none | 6 | no message | nothing to do, but see Part 3 |
| C (F8) | rear-left, front-left, middle-right | 3 | 10 s | `reset`, then back on flat ground only |
| D (F9) | rear-left, middle-left, front-left, middle-right | 2 | 7 s | do not drive: block the wheels, switch off, carry it |

**It can name too few at first.** In 71 simulated drives with three or four dead motors, the first message missed one once. On the ramp of Part 4,
card C still names only two at first. A robot that has named too few allows too much: `reset` works when it should not. It names the missing motor when it drives on. That is why students read
every message again.

## What students should see

### Start

1. Slope.
2. Most will say "one wheel stands still" or "it pulls to one side". Part 1 shows that both are wrong here.

### Part 1

- All six wheels turn at the same speed, and the robot drives straight. Nobody can see which motor is dead, and A looks like B.
- The other motors move the robot, and the floor turns the dead wheel. So its sensor counts normally. Counting proves that the
  wheel **turns**, not that its motor **works**.
- After about 9 seconds: "STOP: motor not pulling: rear-left, middle-left. Reset, then drive it back slowly".

### Part 2

| Motor | Answer |
|---|---|
| rear-left | 0.97 |
| middle-left | 0.87 |
| front-left | 1.07 |
| rear-right | 0.07 |
| middle-right | 0.93 |
| front-right | 1.10 |

1. Close to 1 for a healthy motor and close to 0 for a dead one. Here it is rear-right. (The robot's limit is 0.5.)
2. With all six together it could only see that something is missing, not which motor.
3. One wrong reading must not stop a healthy robot. More readings average the noise out, but they cost time. That is why it takes
   seconds and not milliseconds.

### Part 3

1. **Card A:** both motors are on driver 1. Check that driver, its supply and its plug first. Two separate broken motors at the same
   time are much less likely. **Cards C and D** have no single driver that explains everything: C has one dead motor on each driver.
   Check each motor's plug and wires, and ask what happened to the robot before: a knock, water, a cable that was moved.
2. **Card B** is the healthy one. Students can say "no fault was found in 20 seconds". They cannot say "it is healthy": 5 of 40 dead
   motors were not found, and the robot does not check everything. A jammed steering servo gives no message at all.
3. **Card D:** "Reset refused". With 2 working motors it can roll away on a slope, even after STOP. If the first message named only
   three motors, let them drive on until it names the fourth.
4. **No.** After about 9 seconds the same message comes back. A restart makes the robot forget; it repairs nothing.

### Part 4

- It climbs onto the ramp and stops after about 10 seconds, on the 20 degree part. It names two or three motors, depending on the moment.
- It holds its place: less than 1 cm in 4 seconds.
- **Before `reset` on a real robot:** block the wheels on the downhill side, from beside the robot, with nobody below it.
- **Up again, three motors named:** "too steep with 3 dead motors: it only drives down here".
  **Two named:** it still tries, and hardly climbs: about 10 cm in 4 seconds.
- **Down:** it drives down. If it had named two, it stops on the way and names the third.
- **For the driver:** the robot's limits follow what it **knows**. If the robot behaves worse than its message says, believe the robot's
  behaviour and take the safer row.

### Before you go

| Situation | A good answer |
|---|---|
| Flat floor, front-right named | supervisor sends `reset`, drives it back slowly, lesson over; switch off, check the plug and wires |
| Half way up a 15 degree ramp, three named | block the wheels, `reset`, take the block away from the side, drive **down**, then flat ground only |
| On a ramp, four named | do not drive; block the wheels, **then** switch off, two people carry it |
| One corner wheel points the wrong way | stop and switch off; the robot does not notice this fault |
| After a repair, 5 seconds without a message | too short to say; do the self-test with the wheels in the air, then drive longer on a flat floor |

**One more sensor:** the best single answer is a current sensor for each motor or driver, because then a dead motor shows at once.
Accept other answers with a good reason. Ask what it costs: parts, wires, free pins, and one more thing that can fail.

## Did it work?

Success means that most students can do these without help: say why a turning wheel does not prove a working motor, name driver 1 as the
first suspect for card A, and refuse to drive card D. Note what confused them, and change this lesson.
