# Chapter 3: Motor and encoder test

**What you will have at the end:** proof that every motor turns the right way at the right speed, that every
encoder counts its own wheel, and a first measured drive on the floor.
**Time:** about 45 minutes (Assumption).
**Tools:** the PC with the console open, a stand or box that lifts the wheels off the table, a tape measure, a
pen.

## 3.1 Why test before driving

A wrong wire on a robot does not always show. A motor wired backwards still turns, just the wrong way. Two swapped
encoder plugs still count, just for the wrong wheel. The robot would drive, but every program you write later
(line following, distance control) would fight a fault you cannot see. So we check each part on its own, with the
wheels in the air, against a number we worked out **before** we measured. Industry calls this a loop check before
commissioning.

### How the motor speed is set (PWM)

The driver switches the battery on and off to the motor 20,000 times a second. The motor only feels the average:
on for half the time from an 8.0 V battery averages 4.0 V. The fraction of time "on" is the **duty**.

The motors are 6 V parts, and a full battery is 8.4 V. The firmware measures the battery and never lets the
average go above **7.2 V**. On a full battery that is a duty of at most 7.2 / 8.4 = 86 %. The motors get the same
average voltage on a full or a tired battery, so the robot drives the same.

### How an encoder counts (quadrature)

A magnet disc on the motor shaft passes two sensors, A and B, placed so their pulses are a quarter step apart:

```
A  __|‾‾|__|‾‾|__        forward: A rises while B is low
B  ‾|__|‾‾|__|‾‾         backward: A rises while B is high
```

Which sensor changes first tells the direction. Counting every rise and fall of both gives 4 counts per pulse.

- 11 pulses per motor turn (Assumption, seller figure) x 4 = 44 counts per motor turn
- x 34 gearbox (Assumption for the 170 rpm motor) = **1,496 counts per wheel turn** (the firmware's default)
- one count = 360 / 1,496 = 0.24° of wheel turn, and 65 mm x π / 1,496 = 0.14 mm of travel

You measure the real number yourself in 3.3, because two of these figures are assumptions.

## 3.2 Encoders by hand (no motor power needed)

Robot on its stand, USB connected, battery switch **off**.

1. Type `zero`, then `watch`. A status line appears 5 times a second.
2. Turn the **front-left** wheel slowly **forwards** by hand (the top of the wheel moving towards the front).
3. Expected: the `fl` count goes **up** (positive). The other three stay at 0 (a count or two of jitter is fine).
4. Repeat for `rl`, `fr` and `rr`. Every wheel turned forwards must count **up**. The right side counts up too:
   the firmware flips it because those motors face the other way.
5. Type `watch` again to stop the stream.

| You see | Fix |
|---|---|
| The count goes down | encoder A and B swapped in this motor's `MOT` cable (your motor's pin order differs): swap the yellow and green pins in the cable's JST-XH housing (lift the latch with a needle, see [`WIRING.md`](../WIRING.md) section 6) |
| A different wheel's count moves | encoder cables of two wheels swapped |
| Nothing counts | encoder power (3V3) or ground missing; A/B wire loose |
| Count jumps around with the wheel still | loose A or B wire, or a signal wire running beside a motor wire |

## 3.3 Measure counts per wheel turn (`cal`)

Calibration and the self-test are **service** jobs, like on a real machine: robot on its stand, and only from
the USB console (phones and programs can only watch meanwhile).

1. Robot on its stand. Type `service`. Expected: `Service mode: robot on its stand. ...`.
2. Put a pen mark on the front-left wheel and a matching mark on its bracket.
3. Type `zero`.
4. Turn the wheel forwards exactly **10 turns** by hand, stopping with the marks lined up.
5. Type `cal fl 10`. Expected: `Saved: ... counts per wheel turn`. The board keeps it after power-off.

| Check | Expected |
|---|---|
| Saved value | about 1,496 counts per turn (Assumption). Any value from 200 to 20,000 is accepted; write down yours |
| Same motor type on another wheel: `zero`, turn `rr` 10 turns, `status` | `rr` count = 10 x your saved value, within 2 % |

If `cal` says `Not saved`, the wheel's encoder is not counting (go back to 3.2) or you typed the wrong wheel. If
it says `Refused: type service first (robot on its stand).`, do step 1.

## 3.4 Self-test

Robot on its stand, wheels off the table. Battery switch **on**, USB connected, still in **service** mode (3.3).

1. Type `test`. The robot waits 3 s. Press Enter at any time to stop it.
2. Watch each wheel when the console names it, and note whether it really turns the way the console says.
3. Each motor runs alone at 3.6 V, forwards then backwards, for 1 s each. The whole test takes about 11 s.

| Check | Expected | Why this number |
|---|---|---|
| motor pack at rest | 6.4 to 8.5 V | between the 6.4 V cut-off and a full 8.4 V, plus 0.1 V for measuring error |
| each wheel forward | 60 to 140 rpm | the 170 rpm motor at 3.6 V of its 6 V: 170 x 3.6 / 6 = 102 rpm, +-40 % until we measure (Assumption) |
| each wheel reverse | -140 to -60 rpm | the same, backwards |
| motor pack under load | not more than 0.8 V below the rest voltage | one motor at 3.6 V draws little; good cells barely drop |

The test ends with `SELF-TEST PASS: 10 of 10 checks passed` (one long beep) or `SELF-TEST FAIL` (three short
beeps). Every failed line prints a `fix:` line under it. The full list is in
[`FIRMWARE.md`](../FIRMWARE.md#fault-cards-printed-as-fix-under-a-failed-line). The ones you will meet most:

| Failed line says | Do |
|---|---|
| Counted backwards | if the wheel turned **backwards**: swap its 2 motor wires at the driver. If it turned **forwards**: swap encoder A and B |
| The wrong wheel moved or counted (names the other wheel) | watch which wheel turns: swap the motor or encoder cables of those two wheels |
| No counts | wheel did not turn: motor wires, driver power. Wheel turned: encoder cable |
| Too slow | wheel rubbing the bracket, stiff gearbox, loose coupler; or redo `cal` |
| Too fast | a 280 rpm motor is fitted; or redo `cal` |

Run `test` until it passes 10 of 10 before you put the robot on the floor. Then type `service off`: expected
`Manual mode: phones and programs may drive again.`

## 3.5 First drive: predict, then measure

Clear 2 m of floor. Put the robot down facing along a tape measure, battery on, USB cable long enough to follow it
(or hold the laptop).

**Predict first.** `drive 50 0 2000` asks for 50 % of 7.2 V = 3.6 V on all wheels for 2 s.
- Wheel speed about 102 rpm (as in the self-test), and 102 / 60 x π x 0.065 m = **0.35 m/s**.
- The soft start takes 0.25 s to reach 3.6 V, so the robot loses about 0.12 s of full speed.
- Distance about 0.35 x (2 - 0.12) = **0.65 m**. On the floor the wheels carry 2.3 kg, so expect a bit less.

| Command | Expected | Your result |
|---|---|---|
| `drive 50 0 2000` | moves forwards 0.45 to 0.75 m (Assumption until CP-9) | |
| `drive -50 0 2000` | comes back about the same distance | |
| `drive 0 50 2000` | turns on the spot, clockwise seen from above | |
| `drive 0 -50 2000` | turns on the spot, anticlockwise | |
| Press Enter during a `drive 30 0 5000` | stops at once: `STOP: stop command` | |
| `rc 40 0`, typed once | moves for 0.3 s, then `STOP: link lost (no rc command for 300 ms)` | |

**Why the robot does not drive perfectly straight:** the two sides are never exactly equal (motors, wheels,
grip), and this firmware does not yet use the encoders to correct the speed. Write down how far it drifts
sideways over the 0.65 m run. In the line follower chapter you will use the encoder counts to fix this, and
compare against your number.

**Why `rc` stops by itself:** a remote control or a program must send `rc` at least every 300 ms. If the radio
link drops, the robot cannot hear "stop", so silence has to mean stop. Every safe machine works this way, from a
lawn mower's handle to a factory robot's enable switch.

## 3.6 Fault cards

| You see | Likely cause | Fix |
|---|---|---|
| `Motors off: motor pack ...` when you drive | motor switch off, cells below the cut-off, or the cut-off latched | switch on; charge the cells; the cut-off clears only above 7.0 V |
| Robot spins when you ask it to go straight | one side's motors wired backwards (the self-test would fail) | run `test` and follow its `fix:` lines |
| Robot turns the wrong way for `drive 0 50` | left and right drivers swapped | MDD3A #1 drives the left wheels |
| Robot stops after about 1 s | that is the default time | add the time in ms: `drive 50 0 3000` (5,000 ms at most) |
| Beeps every 5 s; console shows `Motor pack: low: charge the motor cells soon` (or `Control pack: low: charge soon`) | battery low (under 6.8 V) | finish the test and charge the cells |
| Much shorter distance than predicted | wheels slipping, battery low, or a stiff wheel | check `status` volts; run `test` |

Next: [Chapter 4: Line follower pack](04_line_follower.md).
