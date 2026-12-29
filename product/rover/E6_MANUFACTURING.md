# Explorer 6: CAD mistakes fixed, and what will still be hard to make

Checked and fixed on 2026-12-28, on the CAD of version 1.1. **Nothing has been made, and no shop has seen the parts.**
Which process and which shop: [E6_MAKE_OR_BUY.md](E6_MAKE_OR_BUY.md).

**How the mistakes were found.** Every pair of drawn parts was compared for shared volume, with the robot at rest. The
project's own clash check moves the arms through 315 poses, but it compares only parts that move against each other. Two
parts bolted to the same arm were never compared, and that is where the mistakes were. The new check compares every pair,
on every build, so this kind of mistake now stops the build's "all OK".

| # | Part | Before | After | What would have happened |
|---|---|---|---|---|
| M1 | Bogie sensor cap (2) | 1 mm inside the bearing | relieved over it, 0.5 mm clear | The cap rubs or cracks; the arm's angle reads wrong |
| M2 | Deck | no hole for the pivot bolt | 4.5 mm hole, also in the laser file | Drilling by hand through a coated deck |
| M3 | Balance bar bracket | a plain block, in no shop file | 5 threads, and its own laser file | The part is missing on assembly day |
| M4 | Balance bar sensor cap | bolt through its roof, no room for the magnet | follows the bolt's end | The angle sensor can't be fitted |
| M5 | Body tray | invalid 3D solid | valid, same volume | A shop's program refuses the file |
| M6 | 66 countersunk screws | named in a list only | cut in the CAD, marked in the laser files | Screw heads stand out and hit moving parts |
| M7 | Servo arm (4), found on 2026-12-29 | only touched the servo's shaft | a bought disc and a clamp on the steering bolt | The servo turns and the wheel doesn't |

## 1. Each mistake, before and after

### M1: the sensor cap ran into the bearing

![Before and after, the bogie sensor cap](fix_img/m1_bogie_cap.png)

- **Cause:** decision D-043 moved the two bearings 1 mm apart, so the outer one stands 1 mm out of its ring. The cap was
  not told. Its base stayed flat.
- **Why this fix:** the cap is printed, so changing it costs nothing. Moving the bearings back would undo D-043, which
  made the pivot strong enough. The base grew from 2 to 3 mm, so 1.5 mm is left under the relief.
- **Reserve:** the bearing may stand out up to 0.36 mm more with the parts' tolerances ([E6_FITS.md](E6_FITS.md)). The
  relief has 0.5 mm.

### M2, M3 and M4: the balance bar's bolt had nowhere to go

![Before and after, the balance bar's pivot](fix_img/m2_m4_balance_bar.png)

![Before and after, the bracket from above](fix_img/m3_bracket.png)

- **Cause:** the bolt was drawn, and the check was told that the deck, the bracket and the cap "belong" to it. That was
  meant to allow a screw in its own hole. It also hid that there was no hole.
- **Why a thread in the bracket:** the angle sensor reads a magnet on the bolt's end, so the bolt must stand still while
  the bar turns. In a loose hole, the bar could drag it round. The assembly page already said "tapped bracket"; the CAD
  didn't.
- **Why a taller cap:** the bolt's end stood 1.7 mm **above** the old cap. The new one leaves room for the magnet
  (2.5 mm), 1 mm of air, the sensor board and a roof. Its height now follows the bolt, and the build stops if the bolt's
  length changes.
- **The bracket was in no laser file and no order list.** It is now.

### M5: a tray that another program might refuse

There is nothing to see: both look the same. FreeCAD's check said "self-intersecting wire" at the two bent end walls. The
strength program had already repaired this by itself and written a note, and nobody corrected the drawing. The solid is now
repaired right after the bends are drawn, with the same volume. The build reports a failure if any part is invalid.

### M6: countersinks that existed only in the text

![Before and after, one countersunk screw](fix_img/m6_countersink.png)

- **Cause:** the hardware list said "countersunk", the CAD showed a plain hole, and the laser file is made from the CAD. A
  shop cuts what the file shows.
- **Why a cross in the laser file:** each hole to be countersunk has a small cross on its own layer, `CSK`. It lies inside
  the hole, so if a shop cuts every layer by mistake, only scrap is cut.
- **Still tight:** in the 2 mm tray an M3 head is 1.86 mm deep. It fits, with no reserve. The shop must not go deeper.

### M7: the servo arm gripped nothing

![Before and after, the servo arm](fix_img/m7_servo_arm.png)

- **Cause:** the arm was drawn as one plain shape. It ended where the servo's toothed shaft begins, so 0 mm of the teeth were
  inside it. Its hex tip also sat where the screw that holds an arm on a servo must go. No check looks for parts that should
  grip and don't: the clash check only finds parts that overlap. The arm was also drawn as standing still while the wheel steers.
- **Why a clamp:** it has no play, and the wheel can be set straight at any time with one screw. The other choice, a piece of
  4 mm hex key in the bolt's socket, would be loose by about 2 degrees each way, 4 at worst (Calculated).
- **What holds it:** friction, twice: the clamp on the bolt's head and the bolt's M6 nut on the wheel plate. The lowest sum is
  1.6 times what the servo can push ([E6_FITS.md](E6_FITS.md)). Nothing is tested on real parts.
- **Made with it in mind:** the clamp and disc now steer with the wheel in the clash check.
- **Before it is made:** buy the disc and measure it. Sellers' sizes disagree (4.5 or 5.5 mm tall, holes 14 or 16.5 mm apart).
- **The clamp's sizes:** 26 mm round, 11.5 mm high, 6061. From below: 13.3 mm bore, 6.2 mm deep, then a 7 mm hole through. One
  1 mm slit, and a 1 mm kerf 5.2 mm up that frees half the ring. Clamp screw M3 x 12, 9.6 mm from the centre and 2.6 mm up.
  On top: 4 x M3 threads on a 16.5 mm circle.

## 2. Hard to make

| # | Part | Why | What to do |
|---|---|---|---|
| P1 | Wheel plate (7 mm 5052, one bend), 6 pieces | See below. **The biggest open risk** | Two quotes before anything else |
| P2 | Wheel brackets (3 mm 5052, 3 bend lines), 6 pieces | Drawn with a 3 mm radius; the table gives about 4.5 mm. The inward tabs leave little room for the bending tool | Ask for the radius and the bend order; one trial piece |
| P3 | Hub rings (10 mm), clamp posts (20 mm) | 2.5 mm holes for threads. [JLCCNC](https://jlccnc.com/capabilities/sheet-metal-fabrication) asks for at least half the thickness, [RapidDirect](https://www.rapiddirect.com/blog/what-is-laser-cutting/) for all of it | Laser only the outline; drill and tap the holes |
| P4 | Pivot bearing seats, 42H7 and 32H7 | Bored through bolted layers, so that both bearings line up. At most 0.025 mm too big | A machine shop, bolted and pinned first |
| P5 | Clamp posts, 25H7 | The left and right bores must line up across the body | Bore them alike and set them with one ground bar |
| P6 | Bogie bolt (turned titanium), 2 pieces | Two fine fits and two threads in a metal that seizes easily | A machine shop; anti-seize on the threads |
| P7 | Pivot tube (25 x 2 mm), 2 pieces | The clip groove leaves about 1.45 mm of wall | Light cuts, with a plug inside the tube |
| P8 | Body tray (2 mm, 6 bends) | A box with inward lips: the order of the bends matters | The shop checks the order; oblong holes take up some error |

### P1: is the bend too tight?

![The bend as drawn, and by the supplier's table](fix_img/p1_bend_radius.png)

The project assumed an inside radius of 1 x the thickness. A
[supplier's table](https://www.australwright.com.au/technical-data/advice/aluminium/aluminium-alloy-5052/), marked
"indicative", gives 1.5 x for this metal from 3.2 to 9.5 mm. Too tight a bend can crack on the outside, and this plate
carries the wheel.

**Tried on 2026-12-28, not adopted:** with 10.5 mm the plate still fits. It touches nothing, and the 4 mm to the tyre
stays the same (Calculated). But the motor's holes are then 18.5 mm from the bend, less than the project's own rule, so they
would have to be drilled after bending. The strength sum was not repeated. The CAD keeps 7 mm until a shop says what it
can do.

## 3. Hard to put together

| # | Where | Why | What to do |
|---|---|---|---|
| A1 | Rear arm hub ring screws | Only 0.6 mm clear, and the front arm covers them afterwards | Tighten and mark them before the front arm goes on |
| A2 | Clamp post screws | The deck and rear arm cover them | Same; check them twice |
| A3 | Motor face screws | Behind the wheel and its hub | Threadlock, and a mark on each head |
| A4 | Pins reamed with the parts together | Each set fits only its own partner, and left and right look alike | Stamp L, R and a number on each part |
| A5 | Two angle-sensor caps | They may be 0.25 mm off centre; the sums give 0.23 and 0.25 | Centre them with a printed ring |
| A6 | Pivot tube and kingpin shims | The play has to be measured, then a shim chosen | Buy a small shim set |
| A8 | Steering clamp and bolt nut | Both hold by friction, and the servo works against them | 1 N·m and 6 N·m with threadlock; a paint mark on the nut |
| A7 | Servos, motors, wheels | Sizes come from sellers' pages | Measure real ones before cutting any metal |

## 4. Not mistakes, only drawn that way

Screws drawn solid in their threads, nuts on pins, bought boards without their holes, a rod inside its cylinder, and balls
in their cups. The check lists them by name (`DRAWN_OVER` in `cad/rover/build_rover2.py`); anything else counts as a clash.
Plates that look overlapped in the pictures are bolted flat against each other.

## 5. Order that wastes the least money

1. Send one shop the wheel plate and the wheel bracket, with one question: which radius and bend order do you need?
2. Measure one real motor, servo, wheel and bearing.
3. Make **one** wheel corner. Make the rest only when it fits.

## 6. Is it still strong enough?

The countersinks take a little metal away beside the screws, so the strength sums were repeated on the corrected shapes, with
the same rule as before: at most 96.5 MPa at three times the robot's weight (Calculated).

| Part | Before | After | State |
|---|---|---|---|
| Front arm | 79.1 MPa | 79.4 MPa | passes |
| Wheel bracket on the bogie | 42.2 MPa | 42.5 MPa | passes |
| Rear wheel bracket | 51.4 MPa | 51.7 MPa | passes |
| Rear arm | 88.6 MPa | 88.9 MPa | passes, the tightest |
| Bogie | 71.4 MPa | 71.7 MPa | passes |
| Body, wheel loads | 53.0 MPa | 53.2 MPa | passes |
| Body, with the arms' forces and a side push | 58.3 MPa | 56.7 MPa | passes |

The smallest gap between moving arms under load stays 3.82 mm, and 3 mm is asked. The wheel plate, servo plate, clamp posts and balance bar did not change shape. The robot's mass stayed 11.98 kg then; with the steering clamps (M7) it is 12.04 kg.

**Two parts stay over the limit with an extra side push.** That case is judged separately, as an accepted exception (D-039).
The rear arm is at 143.1 MPa, 1.48 times the limit (142.5 before), and the bogie at 127.3 MPa, 1.32 times (126.9 before). They were
accepted at 1.45 and 1.29, when the robot weighed 11.69 kg. Both are still below the stress that bends the metal for good
(193 MPa). Run it again at the final weight before any arm is cut.

**With the steering clamps (12.04 kg), all 11 parts were run again on 2026-12-30 and pass** (Calculated). Stresses rose by up to 1 %: rear arm 89.4, front arm 79.9,
bogie 72.0, body 56.9 MPa, against 96.5. The smallest gap between moving arms stays 3.82 mm. With the extra side push the rear arm is at 143.8 MPa (1.49 times
the limit) and the bogie at 127.9 MPa (1.33 times): still the accepted exception, still below 193 MPa.

**What the new weight showed (+1.4 g).** The simulator checks were run again. The conclusions are the same, but a known weak check got weaker: after an e-stop, six numbers now depend on the simulator's time step, where it was four. One of them is on the flat. So a change of 0.01 % in weight could move these runs. **Fixed on 2026-12-29:** the runs were too coarse and began from one perfectly straight start. They now use finer steps and the worst of five starts, and both time steps agree. The limit was not changed ([E6_SIM_CHECKS.md](E6_SIM_CHECKS.md) section 8).
