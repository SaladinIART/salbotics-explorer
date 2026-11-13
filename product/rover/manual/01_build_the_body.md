# Chapter 1: Build the body

**What you will have at the end:** a rolling chassis: the bottom plate with four motors and four wheels.
**Time:** about 60 minutes (Assumption: we time it on the first prototype build).
**Tools:** two 5.5 mm spanners (or one spanner and a 5.5 mm nut driver), a small screwdriver, a hex key for the
coupler set screws, a ruler, a kitchen scale.

## 1.1 Why it is built this way

**A sandwich, not a box.** The body is two flat steel plates held apart by brass columns. Flat parts are cheap
to laser-cut, easy to check with a ruler, and every hole is on one 20 mm grid, so every add-on pack bolts to the
same holes.

**Bent L-brackets carry the motors.** A motor pushes on its bracket every time the robot starts, stops or turns.
The bracket's bend makes it stiff: a flat strip would bend like a ruler, but an L shape has to stretch
its own corner to bend.

**Why two washers under every head and nut:**
- The **flat washer** spreads the clamping force over a bigger ring of steel, so the bolt head does not dig into
  the paint or pull through the 3.2 mm hole.
- The **spring washer** is a split ring that keeps pushing when the joint is tight. Motors make the body vibrate.
  Without it, a nut slowly unwinds. With it, the nut stays loaded.
- Order, from the head or nut inwards: **spring washer, then flat washer, then the steel.**

**Why the order of the steps matters.** Each step leaves room for the next one. The CAD checks that a spanner fits
around every nut *at the moment you tighten it*: at least 5 mm of free space around each 5.5 mm nut. If you fit
a motor before you tighten its bracket nuts, the motor hides those nuts and you have to take it off again.

**How tight?** Turn the nut until the spring washer is pressed flat, then about a quarter turn more. Stop there:
the M3 thread strips if you lean on a long spanner.

## 1.2 Check the parts

Lay everything out on a towel (so nothing rolls away). Colours in the pictures only make the steps easier to
follow. Your steel parts arrive all in one colour.

<!-- parts stage=1 -->
| Step 1 part | Qty |
|---|---:|
| Bottom plate | 1 |
| L-bracket | 4 |
| M3 hex bolt x 10 mm | 8 |
| M3 hex nut | 8 |
| M3 flat washer | 16 |
| M3 spring washer | 16 |

<!-- parts stage=2 -->
| Step 2 part | Qty |
|---|---:|
| JGA25-370 geared motor with encoder | 4 |
| M3 hex bolt x 8 mm | 8 |
| M3 flat washer | 8 |
| M3 spring washer | 8 |

<!-- parts stage=3 -->
| Step 3 part | Qty |
|---|---:|
| Brass hex coupler, 4 mm bore | 4 |
| 65 mm wheel | 4 |

Count the M3 bolts by length before you start. The bolt set's listing does not say how many of each length it
holds (Assumption). If you are short of M3 x 10 mm, two M3 x 12 mm work for the bracket feet.

## 1.3 Step 1: brackets on the bottom plate

![Step 1](img/step1_brackets.png)

1. Put the bottom plate on the table with the flanges pointing **up**. The flange with the rectangular hole
   (for the two power switches) is the **rear**.
2. Stand an L-bracket in each corner. The foot lies flat on the plate and the upright stands at the **outer edge**,
   with its big round hole lined up with the wheel position.
3. Fit the 2 foot bolts of each bracket **from below**: bolt head, spring washer, flat washer, then up through the
   plate and the foot.
4. On top of the foot: flat washer, spring washer, nut. Hold the head with one spanner and turn the nut with the
   other.
5. Before you tighten, push each bracket outwards so its upright is square to the plate edge. Then tighten all 8 nuts.

![Step 1 from below](img/step1_under.png)

![Foot joint, pulled apart](img/joint_foot.png)

## 1.4 Step 2: motors on the brackets

![Step 2](img/step2_motors.png)

1. Put each motor **inside** its bracket with the gearbox face against the upright, the output shaft through the
   big hole, and the encoder end (with the wires) pointing into the middle of the robot.
2. From outside the upright, fit 2 M3 x 8 mm bolts through the slots into the threaded holes in the motor face:
   bolt head, spring washer, flat washer, upright, motor.
3. The slots let the bolts move about 1.4 mm either way. Line the motor up so the shaft is in the middle of the big
   hole, then tighten.
4. **If a bolt stops turning before the motor is tight, it has reached the bottom of the motor's hole.** Do not
   force it: you would strip the motor's thread. Add one more flat washer under the head and try again (the
   motor's thread depth is not known yet: Assumption).

## 1.5 Step 3: wheels

![Step 3](img/step3_wheels.png)

1. Push a brass coupler onto each motor shaft. Turn it until a set screw faces the flat side of the D-shaped shaft,
   then tighten that set screw onto the flat.
2. Push the wheel onto the coupler's hex and fit the wheel's screw.
3. Leave a gap of about 5 mm between the wheel and the bracket (the CAD's gap). The wheel must not touch the bracket.

## 1.6 Test: is the chassis right?

Do each check and write down what you see. "Expected" comes from the CAD (Calculated) unless it says Assumption.

| Check | How | Expected |
|---|---|---|
| Sits flat | put it on a flat table; slide a sheet of paper under each wheel | all 4 wheels grip the paper |
| Ground clearance | ruler from the table to the underside of the plate, middle of the robot | 14 mm (lowest point: the bolt heads, 10 mm) |
| Track | ruler, centre of the left wheel to centre of the right wheel | 200 mm |
| Wheelbase | front axle to rear axle | 150 mm |
| Wheels turn freely | turn each wheel by hand | smooth, the same stiffness on all 4 (gearbox drag), no clicks, no rubbing |
| Nothing loose | wiggle each bracket and each wheel | no movement at the feet; the wheel has no side play on the coupler |
| Mass | kitchen scale | about 1.45 kg (1.30 to 1.60 kg) |

The mass comes from the CAD: plate 745 g, 4 brackets 140 g, 4 motors 380 g, 4 wheels 140 g, about 20 g of bolts and
washers, plus 4 couplers that are not in the CAD (Assumption: about 6 g each, 24 g). The motor and wheel masses
are seller figures (Assumption).

## 1.7 Fault cards

| You see | Likely cause | Fix |
|---|---|---|
| Robot rocks on the table | a bracket is not square, or the plate is bent | loosen that bracket's 2 nuts, push the bracket flat and square, tighten again; check the plate with a ruler |
| Wheel rubs the bracket | coupler not pushed fully onto the shaft, or wheel pushed too far | move the coupler out so the 5 mm gap comes back; set screw on the shaft's flat |
| Wheel wobbles when it turns | coupler set screw not on the flat, or the wheel's screw is loose | turn the coupler until a set screw meets the flat; tighten the wheel screw |
| One wheel much stiffer than the others | motor clamped crooked; shaft rubs the edge of the big hole | loosen the 2 motor bolts, centre the shaft in the hole, tighten again |
| Motor bolt will not tighten the motor | bolt too long for the motor's thread | one more flat washer under the head |
| A nut cannot be reached | steps done out of order | take the motor off, tighten the nut, refit the motor |
| Nut turns but never gets tight | thread stripped | new bolt and nut from the spares |

Next: [Chapter 2: Electronics, wiring and first power-up](02_power_up.md).
