# Explorer 6, lesson 1: how a robot stops

**For polytechnic and university students. About 60 minutes, in the simulator only.** The robot on screen is simulated,
but the program inside it is the robot's real firmware.

Name: ______________________  Date: ______________

**Afterwards you can:** say what each kind of stop does, restart the robot correctly, explain why the e-stop is the wrong
first choice on a slope, choose the right setup for a surface, and compare a prediction with a measurement.

**The rule for today: write your prediction first, then try it.** A wrong prediction is useful. Do not go back and
change it.

## Start (5 min)

Your teacher shows you how to start the simulator. Find these on the screen:

- **Top left:** setup, speed, tilt and the laser readings (left / right / front).
- **Top right:** the keys. You **hold** an arrow key to drive.
- **Bottom left:** what the robot says. The lines on the floor are 0.5 m apart.

"A wheel is held to its 3 A limit" appears often when the robot starts or stops. You can ignore it today.

## Part 1: the robot stops itself (15 min)

Press **F1** (flat floor, a box ahead). You will hold the Up arrow and keep holding it.

1. **Predict:** what does the robot do at the box, and what does it do while you keep holding? ______________________
2. **Try it.** What happened? ______________________
3. Let go, then press Up again. What changed? ______________________

**Measure it.** The firmware stops when the front laser reads less than this:

> stop reading (mm) = 120 + 400 x speed (m/s) + 145
>
> 120 mm is always kept free, 400 is the distance covered in 0.4 s, and 145 mm is how far the laser sits behind the
> front of the tyres.

Calculate all three predictions first. For each run, press Backspace, press the setup key, hold Up, and read the number in
"STOP: obstacle ... mm ahead".

| Setup | Key | Top speed | Predicted reading | Measured reading | Difference |
|---|---|---|---|---|---|
| Flat | 1 | 0.50 m/s | | | |
| Rough | 2 | 0.35 m/s | | | |
| Slope | 3 | 0.25 m/s | | | |

4. Why does a slower robot stop closer to the box? ______________________
5. Why is the measured number not exactly the predicted one? ______________________

## Part 2: the e-stop, and starting again (10 min)

Press **Backspace**. Drive **backwards** (hold Down) for these runs, away from the box.

1. **Predict:** at full speed, which stops the robot in a shorter distance: letting go of the key, or the e-stop?
   ______________________
2. **Try both.** First hold Down for 2 seconds and let go. Then press Backspace, hold Down for 2 seconds and press **E**.
   Use the floor lines. Let go: about ______ m. E-stop: about ______ m.
3. What does the e-stop do to the motors that letting go does not? ______________________
4. Press **E** again to release it, then hold Down. What does the robot say? ______________________
5. Get it moving again. Write the steps in order: ______________________
6. Why should a robot not start by itself when the e-stop is released? ______________________

## Part 3: the slope (15 min)

Press **F3** (a 20 degree ramp), then **3** (Slope setup). Hold Up for about 10 seconds, until the robot is well up the
ramp.

1. **Predict:** what happens when you let go of the key? ______________________
2. **Try it.** What happened? ______________________
3. **Predict:** what happens if you now press the e-stop? ______________________
4. **Press E and watch the speed.** Fastest speed: ______ m/s. How far did it go? About ______ m.
5. Explain the difference between 2 and 4. ______________________
6. Where should nobody stand? ______________________
7. You are driving on a slope and want to stop. What do you do first, and when is the e-stop still right?
   ______________________

## Part 4: the right setup (10 min)

Press **F4** (a 150 mm kerb). Stay in Flat and hold Up.

1. What happened, and why? ______________________
2. Press Backspace, then **4** (Kerb setup), and read what the robot says. Which protection is now off?
   ______________________
3. Hold Left. What does the robot say? Why is that a good idea at a kerb? ______________________
4. Hold Up for about 16 seconds. When the obstacle stop is off, who does its job? ______________________

**Choose a setup for each place, with a reason:**

| Place | Setup | Why |
|---|---|---|
| A smooth corridor | | |
| Loose gravel | | |
| A 15 degree grass bank | | |
| A single 120 mm step | | |
| A 25 degree ramp | | |

## Before you go (5 min)

1. Change the robot so that it does not roll away after an e-stop on a slope. What would you add, and what must it do
   **when the power is lost**? ______________________
2. What surprised you today? ______________________
3. Name one thing the simulator cannot tell you about the real robot. ______________________
