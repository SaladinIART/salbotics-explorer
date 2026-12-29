# Tyre grip: the first test, before any motor

One wheel, one luggage scale and a weight. No electronics. **Why first:** below a grip of about 0.59 no motor gets the robot over its
150 mm kerb (Calculated, [E6_UNCERTAINTY.md](E6_UNCERTAINTY.md)), and nobody has measured the grip of these tyres. It is the
cheapest test that can still change the design.

**Status: ready to do (owner, 2026-12-30, D-053); not done yet.** Only the parts on this page may be bought; everything else stays on hold (D-040).

## What you need

| Item | RM | Note |
|---|---|---|
| **One** 130 mm rubber wheel with a hexagon socket | 27.49 | Supplier-published: [Robotronik](https://robotronik.com.my/wheel-130mm-hex), read 2026-12-30, 4 in stock, delivery not included |
| Luggage scale that shows 10 g steps | 20 | Assumption: price not seen; borrow one if you can |
| 2 kg of weight (two 1 litre bottles of water), a board, two strips of wood, tape, string, a bolt through the hub, a ruler | 0 | from the house |

About RM 47 and delivery. This page first asked for a set of four (RM 161, from a US shop). One is enough, and six are only worth buying
after the test. The same kind of wheel, if the first is sold out: [QQ Trading](https://qqtrading.com.my/rubber-tire-wheel-125mm-hexagon-mount), RM 40.

**This wheel is a candidate, not yet the robot's wheel.** Three things to know (Supplier-published sizes, sums Calculated):

- **It is wider than drawn:** 60 mm, the CAD has 50. With today's hub the tyre would touch the motor (the gap is 5 mm). If the grip is good, it
  needs a longer hub, and the CAD must be checked again before six are ordered.
- **Its load is not clear.** One shop says robots of 3 to 10 kg on 4 or 6 wheels, another up to 3 kg on 4. Explorer 6 puts about 2 kg on each wheel.
  That is why step 6 below looks at how far it is squashed.
- **The result counts for this tyre only.** Another tyre means the test again.

## How

1. Bolt the wheel between two strips of wood under the board so that it **cannot turn**. The strips end about 1 cm above the
   ground. Put the weight on the board straight above the wheel; two smooth runners about 25 cm behind it only keep the board level.
2. Weigh what the **wheel** presses on the ground: the scale under the wheel, or lift the board at the wheel with the luggage
   scale. Write it down. About 2 kg is right: one sixth of the robot (Calculated).
3. Tie the string to the lower ends of the two strips, **about 1 cm above the ground**. Pull it level, slowly, in the direction the
   wheel rolls. Read the scale just **before it slides**. If the runners lift, the string is too high.
4. Grip = pull / weight on the wheel. Do it ten times in each place. **Use the third lowest**, not the average.
5. Check yourself: the runners alone must need under a tenth of the pull. If not, subtract what they need.
6. While the wheel is on the ground: measure the height of its centre without the weight and with it. The difference is the squash.
   Also write down the wheel's own weight, its real diameter and width, and the hexagon's size across the flats (12 mm is drawn).

**Why so low:** a high string tips the board forward and presses the wheel harder on the ground, so the grip reads too high. With
the string at the middle of the wheel, a tyre of 0.59 would read about 0.70 and pass. At 1 cm it reads 0.60 (Calculated: reading =
grip / (1 - grip x string height / runner distance)). Corrected on 2026-12-30, before any test; the page did not give a height before.

Keep your feet clear of the weight, and do the wet and dusty places off the road.

Places: a dry concrete kerb, the same kerb wet, a dusty one, short dry grass, damp grass, the classroom floor.

## What the numbers mean (set before the test)

| Grip | Pull, with 2.00 kg on the wheel | On the kerb | On grass |
|---|---|---|---|
| 0.65 or more | 1.30 kg or more | keep the 150 mm kerb | keep the 20 degree slope |
| 0.59 to 0.65 | 1.18 to 1.30 kg | the kerb only just works: dry only | keep the slope |
| 0.50 to 0.59 | 1.00 to 1.18 kg | **no 150 mm kerb.** Lower it, or other tyres | keep the slope |
| under 0.50 | under 1.00 kg | other tyres before anything else is bought | the 20 degree slope needs about 0.46: lower it |

**Squash:** the simulator assumes about 1 mm (Assumption). Over 5 mm, look for a firmer tyre (Design, proposed 2026-12-30).

## Write it here

Keep every number, also the bad ones. The dry kerb comes first: it decides. The others can wait for another day.

| Place, weather | kg on the wheel | Ten pulls, kg | Third lowest | Grip |
|---|---|---|---|---|
| Dry kerb | | | | |
| Wet kerb | | | | |
| Dusty kerb | | | | |
| Short dry grass | | | | |
| Damp grass | | | | |
| Classroom floor | | | | |

Wheel: ______ g, ______ mm across, ______ mm wide, hexagon ______ mm. Centre height: ______ mm without the weight, ______ mm with it.
