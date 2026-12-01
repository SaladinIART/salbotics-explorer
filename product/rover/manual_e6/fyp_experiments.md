# Explorer 6: FYP experiments

Three experiments. For each one, write down your prediction from the numbers below before you measure. Then
explain the difference: friction, tyre squash, the real masses and the motors' real torque are all Assumptions in
the sums.

## E1. Kerb climbing against the sums

**Question.** How high a step can the Explorer 6 climb, and which wheel works hardest?

**Prediction (Calculated, quasi-static, grip 0.8).**
- The 150 mm kerb is climbed in three phases: the front wheel, then the middle wheel, then the rear wheel at the
  kerb face.
- The geometry allows steps up to 213 mm.
- The hardest phase is the front wheel at the kerb. It needs 0.83 N·m at each wheel, so each motor must manage
  17.0 kg·cm at stall.
- The 70:1 motor gives 25.0 kg·cm on the 3S pack: 1.47 times that.

**Method.**
1. Build steps of 50, 100, 150, 200 and 230 mm from boards.
2. For each step, drive straight at it with `go 60` (FYP Pro: log the run on the phone).
3. Record pass or fail, the motor pack current (log column `motor_a`), and the bogie angle at the top. The bogie
   angle can be read from the balance bar and bogie columns.
4. Find the highest step it climbs.

**Analysis.** Compare the highest step with 213 mm. Is the limit the bogie's 55° stop, the grip, or the motor
current (each motor is held to 3 A)?

## E2. Wheel loads on rough ground

**Question.** Does every wheel keep its share of the weight when one corner stands on a block?

**Prediction (Calculated, standing still).** On a flat floor each wheel carries 18.57 N.

| Case | Lightest wheel | Its load | Share of the flat load |
|---|---|---|---|
| Front-left on a 150 mm block | front-left | 10.17 N | 55 % |
| Both front wheels on the 150 mm kerb | front-left | 10.20 N | 55 % |
| Rear-left on a 150 mm block | rear-left | 15.30 N | 82 % |

**Method.**
1. Put a kitchen scale under one wheel at a time, with that wheel on a block of the same height.
2. Read each wheel's load (scale reading x 9.81 / 1000).
3. Repeat with the scale under each of the six wheels.
4. Read the balance bar and bogie angles from `status` for each case.

**Analysis.** The rocker-bogie has no springs: why do the loads still share out? What happens to the share if the
rocker pivot moved back (the sums put it two thirds of the way from the rear axle to the bogie pivot)?

## E3. Steering geometry

**Question.** Do all six wheels roll around one point?

**Prediction (Calculated).**
- For an arc of 1 m to the left (the turn centre 1 m left of the middle axle's centre), the corners turn to:

  | Corner | Angle |
  |---|---|
  | front-left | 19.1° |
  | front-right | 11.7° |
  | rear-left | -17.0° |
  | rear-right | -10.4° |

- Spinning on the spot: about 46° at the front and 43° at the rear.
- The tightest arc while moving: 0.40 m.

**Method.**
1. Chalk the floor.
2. Drive a slow arc with `vel 0.2 0.2` (1 m radius) and let each tyre leave a chalk track.
3. Measure each track's radius, and read the corner angles from `status`.
4. Repeat for the spin with `vel 0 0.5`.

**Analysis.** How close are the six track centres to one point? Where does tyre scrub show, and why would the
corners' 5° alignment pause matter when you switch between a spin and an arc?
