# Explorer 6, lesson 3: how a robot climbs, and when it should refuse

**For polytechnic and university students. About 60 minutes, in the simulator only.** Do lessons 1 and 2 first. You need a
stopwatch and a calculator with sin and tan.

Name: ______________________  Date: ______________

**Afterwards you can:** calculate what a slope asks of the motors and the tyres, choose the right setup for a climb, and say
when the right answer is "do not drive it".

**The rule is the same: calculate or predict first, then try it.** Use only the keys in this sheet today, and leave the body
height keys (PgUp, PgDn) alone.

## Start (5 min)

Without looking back at the other lessons:

1. You are on a slope and want to stop. What do you do first? ______________________
2. Name one thing this robot cannot see. ______________________

## Part 1: what does a slope ask for? (15 min)

The robot's mass is 11.93 kg, it has 6 driven wheels, and each wheel has a radius of 0.065 m. At standstill, one motor can
give at most 2.45 N·m at its wheel.

> force along the slope (N) = mass x 9.81 x sin(angle)
>
> torque for each wheel (N·m) = force / 6 x wheel radius
>
> grip needed = tan(angle)

| | 20 degree ramp | 32 degree ramp |
|---|---|---|
| Force along the slope | ______ N | ______ N |
| Torque for each wheel | ______ N·m | ______ N·m |
| Share of the motor's maximum | ______ % | ______ % |
| Grip needed | ______ | ______ |

1. Rubber on dry concrete has a grip of about 1.0. Wet grass can be 0.3 or less. Which ramp could the robot climb on dry
   concrete? And on wet grass? ______________________
2. Are the motors strong enough for the 32 degree ramp? ______________________

## Part 2: one ramp, three setups (15 min)

The ramp is 3.0 m long. The front and rear wheels are 0.49 m apart, so all wheels are on the ramp for about **2.5 m**.

> time (s) = distance (m) / speed (m/s)

Calculate all three times first. For each run: press **F3**, press the setup key, hold Up. Start the stopwatch when **Tilt**
shows 20 deg, and stop it when it drops below 20 at the top. Let go of the key there.

| Setup | Key | Top speed | Calculated time | Measured time | What the robot said |
|---|---|---|---|---|---|
| Slope | 3 | 0.25 m/s | | | |
| Rough | 2 | 0.35 m/s | | | |
| Flat | 1 | 0.50 m/s | | | |

1. One measured time is very different from your calculation. Which one, and what did the robot do? ______________________
2. Rough climbs this ramp faster than Slope. Why would you still choose Slope? ______________________

## Part 3: too steep (10 min)

Press **F5** (a 32 degree ramp), then **3**.

1. **Predict:** you calculated the torque in Part 1. Will it climb? ______________________
2. **Try it.** Hold Up. If it stops in front of the ramp, let go and press Up again, as often as you need.
   What did it say in the end? ______________________
3. Now hold Up again, and after that hold Down. What happens each time? ______________________
4. The motors could do it, so why does the robot refuse? ______________________
5. The middle of the robot's mass is about 0.155 m above the ground, and its wheels are 0.25 m to each side.

   > sideways tipping angle = the angle whose tan is 0.25 / 0.155

   Tipping angle: ______ degrees. The robot stops at 30 degrees. Why not wait until just before it tips?
   ______________________

## Part 4: up a kerb, and down again (10 min)

Press **F4** (a 150 mm kerb), then **4**.

1. **Predict:** how far does the body tilt while it climbs? ______ degrees
2. **Try it.** Hold Up for about 16 seconds, until all wheels are on top. Highest tilt you saw: ______ degrees
3. The tilt stop is at 30 degrees. What could happen if the ground in front of the kerb already slopes?
   ______________________
4. **Predict:** you now hold Down and drive back over the edge. Will the robot warn you or stop? ______________________
5. **Try it**, for about 10 seconds. What happened? ______________________
6. In other simulations, coming down off this kerb loaded a wheel with about 10 to 23 times its normal load. The parts are
   designed for 3 times. What is the rule for the real robot? ______________________

## Before you go: drive, or refuse? (5 min)

Choose a setup, or write "refuse", and give a reason.

| Place | Setup or refuse | Why |
|---|---|---|
| A 15 degree dry concrete ramp | | |
| A 25 degree dry concrete ramp | | |
| A 15 degree bank of wet grass | | |
| An 18 degree ramp with a 100 mm step half way up | | |
| A 10 degree ramp that ends at an open edge | | |

What would you want to **measure** on the real robot before you trust today's numbers? ______________________
