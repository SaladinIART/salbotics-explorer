# Chapter 6: Forklift modes

**Draft (CP-F9): nobody has run these yet.** Every step uses today's firmware; the expected readings are Calculated or
Assumptions until the first build measures them.

**What you will have at the end:** you drive the forklift by the same rules as a warehouse operator, run your own
step chain from a sketch, start an Auto job that picks up, carries and sets down a box by itself, take it over and
hand it back, and use service mode for bench work.
**Time:** about 140 minutes (Assumption).
**Tools:** the finished forklift (chapter 5), the phone dashboard, the 300 g box from chapter 5, two blocks about
15 mm high (for example two erasers or wooden strips), masking tape, a tape measure, 2 m x 1 m of clear floor.
**Before you start:** chapter 5's tests pass: `fhome` homes, `Forklift steering found` at start. The FYP guide's
experiments 7 (box slide) and 8 (drop accuracy) build on this chapter.

## 6.1 Why: who is in charge?

A real warehouse truck is either driven by a person or runs a job by itself, and at every moment exactly one of them
is in charge. The machine shows which, and it refuses anything that would give two masters. Our robot copies the
modes real driverless trucks use (the VDA 5050 interface and the ISO 3691-4 safety standard name the same ones):

| Mode (`status`, the phone) | Who is in charge | Real equivalent |
|---|---|---|
| `start-up` | nobody: checks after power-on | booting |
| `manual` | a person: console, phone, ROS 2 or a sketch | manual mode |
| `auto job` | the robot runs a pick-and-drop job; a person may pause, take over or stop it | automatic mode |
| `taken over` | a person drives in the middle of a job; the job waits | intervened |
| `service` | a person at the bench, robot on its stand, console only | maintenance mode |

**The operator's rules** (from the US workplace-safety rules for forklift drivers) are built into the robot:

1. **Lift only when stopped.** A `fork` while the wheels turn waits: `Lift waits: the robot is still moving ...`.
2. **Travel with the load low.** Above 20 mm (the Carry height) the top speed is halved: a raised box stays on.
3. **Approach slowly.** With the forklift, the front laser rides on the forks and cannot see obstacles ahead, so
   within 300 mm of something (the box) the robot creeps at about 0.14 m/s (Assumption: checked at CP-9).
4. **Stop gently with a load.** Normal stops ramp down over half a second; only safety stops brake at once.

Our robot cannot tip (Calculated in chapter 5): its tyres slide first. The rules protect **the load**, and they build
the habit you will need on a real truck.

## 6.2 Set up the pallet

Real loads stand on pallets, so the forks can slide under them. Make one: two blocks about 15 mm high, a little
further apart than the forks are wide, the box standing across them. Our forks sit 5 mm above the floor when down
(0 mm), so they pass under the box; at Carry (20 mm) they lift it about 10 mm clear of the blocks.

| Check | How | Expected |
|---|---|---|
| Forks pass under | `fork 0`, push the robot slowly towards the pallet by hand, switches off | the forks slide between the blocks without touching the box |
| Box clears the blocks | forks under the box, `fork 20` | the box lifts off both blocks and sits level |

## 6.3 T1: Drive a forklift by hand (phone)

On the phone's Forklift card (chapter 5, step 7), with **Take control**. Pallet 50 cm in front of the fork tips.

1. **Home** first, then **Down**. Expected: `forks 0 mm`, `idle`.
2. Drive slowly towards the pallet with the drive pad, square to it. Within 300 mm the robot slows by itself (the
   creep). Stop with the fork tips about 5 cm from the box: let go of the pad.
3. Creep in until the chip says `load yes` (FYP Pro), or until the box is over the whole fork length.
4. **Carry**. Expected: the box lifts off the blocks; `forks 20 mm`.
5. Back out 15 cm, turn and drive to the drop-off. Try **Top** while driving: the forks wait until you stop
   (`Lift waits: the robot is still moving.` at the top of the page). Then drive with the forks at 78 mm: half speed.
6. Stop, **Down**, back away. Expected: `load no` once the forks are out.

## 6.4 T3: Write your own step chain (sketch)

Open File > Examples > SalboticsRobot > **Forklift**. It is the same job as the Auto job, written as a step chain
in your own code: `HOME`, `APPROACH`, `LIFT`, `CARRY`, `SET_DOWN`, and a `fail()` that stops everything. Read it
first, then upload it with the pallet 30 cm in front of the fork tips.

1. Expected on the console: `1 HOME: finding the bottom switch`, then steps 2 to 5 and
   `Done: box moved, robot at x = ...`.
2. Add a step `RETURN` before `DONE`: drive back to where it started (hint: `robot.turn()` by minus the drop turn,
   `robot.go()` back). Upload and test it.
3. Make a step fail on purpose (take the box away during `APPROACH`). Expected:
   `Forklift job stopped: no box found on the forks` and 3 beeps.

A sketch only moves the robot in manual mode: in service mode or during an Auto job it prints `Program waits: ...`.

## 6.5 T4: Run an Auto job and take it over (phone)

The pallet 30 cm in front of the fork tips, 1 m of clear floor to the robot's left.

1. On the Forklift card's **Auto job** part: approach 45 cm, turn 90°, drop 40 cm (the defaults), **Start job**.
   Expected: two beeps, then 2 s before anything moves (the start warning); chips `mode auto job` and
   `job lower (running)` ... `job approach (running)`. The console prints
   `JOB: approach up to 45 cm, turn 90 deg, drop 40 cm. Enter stops; job pause / job take.`
2. Watch the steps: forks down, slowly to the box, it stops as soon as `load yes`, lifts to 20 mm, backs out 15 cm,
   turns left, carries 40 cm, sets the box down, backs away 20 cm. Expected at the end:
   `Job: job finished: box set down (step done, finished)` and a double beep.
3. **Obstacle:** start again; during the carry, stand a book in front of a side laser. Expected:
   `Job: paused: obstacle ahead (side laser); carries on 3 s after it clears ...`. Take the book away: 3 s later the
   beeps, 2 s more, and it carries on from where it stopped.
4. **Take over:** start again; during the carry, touch the drive pad. Expected: `mode taken over`, the job waits,
   you drive. Let go, then **Resume**: the job restarts its current step from where you left the robot.
5. **Stop:** start again and tap **Stop job**. Expected: `Job: stopped by a person ...`, back to `mode manual`.
   STOP on any phone or Enter on the console also end it, with their own reason (`STOP pressed on a phone`).

From the console the same job is `job 45 90 40`, then `job pause`, `job resume`, `job take`, `job stop`.

## 6.6 T6: Service mode (console)

Bench work happens in service mode, like on a real machine: robot on its stand, and nobody else may move it.

1. Robot on its stand. Type `service`. Expected: `Service mode: robot on its stand. ...`.
2. Try to drive from the phone. Expected on the phone: `Refused: service mode: phones may only watch and STOP.`
3. `strim` shows the steering trim; `test` runs the self-test (chapter 3).
4. Type `service off`. Expected: `Manual mode: phones and programs may drive again.`

Outside service mode, `test`, `cal`, `motor` and setting `strim` say `Refused: type service first (robot on its stand).`

## 6.7 Test: are the modes right?

| Check | Expected |
|---|---|
| `status` after start-up | the line ends with `mode manual` |
| `fork 60` typed during `drive 30 0 3000` | `Lift waits: the robot is still moving ...`; the forks rise once the robot stops |
| Auto job, the defaults | `Job: job finished: box set down (step done, finished)`; the box about 40 cm to the left of where it was picked up |
| Auto job, obstacle during the carry | paused; carries on 3 s after it clears; the box still lands in the same place (within about 2 cm) |
| Auto job, obstacle left for 30 s | `Job: still blocked after 30 s: clear the way, then job resume ...`; it waits for **Resume** |
| Auto job, take the box away during the approach | `Job: no box found on the forks ...`, 3 beeps (FYP Pro) |
| Auto job, the driving phone's Wi-Fi switched off | a few seconds later `Job: the driving phone left: job resume carries on ...`; the robot stops and waits |
| `test` outside service mode | `Refused: type service first (robot on its stand).` |
| Phone during service mode | `Refused: service mode: phones may only watch and STOP.` |

## 6.8 Fault cards

| You see | Likely cause | Fix |
|---|---|---|
| `Job refused: the job needs the forklift pack (lift not found).` | the lift's limit loop was not found at start | chapter 5, 5.3: check the loop; restart |
| `Job refused: the robot is still moving: stop it first.` | the wheels or the forks were still moving | wait until it stands, then Start job |
| `Job: no box found on the forks` | the pallet is further than the approach distance, or not straight ahead | move it closer (30 cm), square to the robot; or raise the approach |
| The box is pushed along instead of lifted | the blocks are too low: the forks hit the box | blocks about 15 mm high; `fork 0` before the approach |
| `Job: the box slipped off while lifting` | the box is only on the fork tips | let it creep further in: approach a little longer |
| The job pauses with nothing in front | a side laser sees a wall or a table leg | clear 1 m around the path, or turn the job the other way (`turn -90`) |
| `Program waits: service mode ...` from a sketch | the robot is in service mode | type `service off` |
| The robot crawls the whole carry | the front laser sees the box (under 300 mm): the creep | expected with the FYP Pro lasers (6.1, rule 3) |
| `Lift waits: the robot is still moving` and nothing happens | a sketch's `drive()` keeps the wheels turning | `robot.stop()` before `robot.liftTo()` |

Next: the FYP guide's experiments 7 and 8 measure what this chapter shows ([`fyp/EXPERIMENTS.md`](../fyp/EXPERIMENTS.md)).
