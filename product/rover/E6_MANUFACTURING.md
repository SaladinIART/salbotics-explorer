# Explorer 6: what will be hard to make and to put together

Checked on 2026-12-28, on the CAD of version 1.1. **Nothing has been made and no shop has seen the parts.** The CAD has
not been changed after this check: the points in section 1 are still open.

How it was checked: every pair of the 315 solids was compared for shared volume, with the robot at rest. The project's
own clash check moves the arms through 315 poses, but it compares only parts that move against each other. Two parts
bolted to the same arm were never compared, and that is where the errors were.

## 1. Mistakes in the CAD

| # | Where | What is wrong | Cheapest fix |
|---|---|---|---|
| M1 | Bogie angle-sensor cap, both sides | The printed cap runs 1.0 mm into the outer bogie bearing. The bearings were moved 1 mm apart (D-043) and the cap did not follow | Relieve the cap's base over the bearing. A printed part |
| M2 | Deck, under the balance bar | No hole for the bar's M4 pivot bolt. It is missing in the laser file too | One hole in the deck |
| M3 | Balance-bar bracket (5 mm plate) | Drawn as a plain block: no hole for the pivot bolt, no threads for its 4 screws | Draw 5 holes |
| M4 | Balance-bar angle-sensor cap | The pivot bolt goes through 3 mm of solid cap | A hole, and check the magnet's air gap |
| M5 | Body tray | FreeCAD calls the solid invalid. Its flat pattern matches it by area, but another CAD program may refuse the 3D file | Repair the solid |
| M6 | 66 countersunk screws | The countersinks are only in the text. The laser files show plain holes | Mark them on the shop drawings |

The other overlaps found are drawing shortcuts: screws in threads, pins drawn twice, bought boards without holes.
Plates that look overlapped in the pictures are bolted flat against each other.

## 2. Hard to make

| # | Part | Why | What to do |
|---|---|---|---|
| P1 | Wheel plate (7 mm 5052, one bend), 6 pieces | Drawn with a 7 mm inside radius, 1 x thickness. A supplier table gives 1.5 x for 5052-H32 from 3.2 to 9.5 mm: 10.5 mm. Too tight a bend may crack, and this part carries the wheel | Ask the shop first. A larger radius moves the holes and needs the strength sum again |
| P2 | Wheel brackets (3 mm 5052, 3 bend lines), 6 pieces | Same radius question (3 mm drawn, about 4.5 mm by the table). The inward tabs leave little room for the bending tool | Ask for the bend order; one trial piece |
| P3 | Hub rings (10 mm) and clamp posts (20 mm) | 2.5 mm holes for M3 threads. Guides ask for laser holes of at least half to one full thickness | Drill and tap them: laser only the outline |
| P4 | Pivot bearing seats, 42H7 and 32H7 | Bored through bolted layers so that both bearings line up. The hole may be 0.025 mm too big at most | A machine shop, bolted and dowelled first |
| P5 | Clamp posts, 25H7 | The left and right bores must line up across the body | Bore them alike and set them with one ground bar |
| P6 | Bogie bolt (turned titanium), 2 pieces | Two fine fits and two threads in a metal that seizes easily | A machine shop; anti-seize on the threads |
| P7 | Pivot tube (25 x 2 mm), 2 pieces | The circlip groove leaves about 1.45 mm of wall | Light cuts, a plug inside the tube |
| P8 | Body tray (2 mm, 6 bends) | A box with inward lips: the order of the bends matters. Reaching all 86 holes afterwards depends on it staying square | The shop checks the order; oblong holes already take up some error |

Sources: the radius table is
[Austral Wright Metals, 5052](https://www.australwright.com.au/technical-data/advice/aluminium/aluminium-alloy-5052/)
(marked "indicative"); the laser hole guide is
[RapidDirect](https://www.rapiddirect.com/blog/what-is-laser-cutting/). The shop's own limits come first.

## 3. Hard to put together

| # | Where | Why | What to do |
|---|---|---|---|
| A1 | Rear arm hub ring screws | Only 0.6 mm clear, and the front arm covers them afterwards | Tighten and mark them before the front arm goes on |
| A2 | Clamp post screws | The deck and rear arm cover them | Same; check them twice |
| A3 | Motor face screws | Behind the wheel and its hub | Threadlock, and a mark on each head |
| A4 | Dowel holes, reamed with the parts together | Each set fits only its own partner, and left and right look alike | Stamp L, R and a number on each part |
| A5 | Two angle-sensor caps | They may be 0.25 mm off centre; the sums give 0.23 and 0.25 | Centre them with a printed ring |
| A6 | Pivot tube and kingpin shims | The play has to be measured, then a shim chosen | Buy a small shim set |
| A7 | Servos, motors, wheels | Sizes come from sellers' pages | Measure real ones before cutting any metal |

## 4. Order that wastes the least money

1. Fix M1 to M6 in the CAD, and compare parts on the same arm in the clash check from then on.
2. Send one shop the wheel plate and the wheel bracket, with one question: which radius and bend order do you need?
3. Measure one real motor, servo, wheel and bearing.
4. Make **one** wheel corner. Make the rest only when it fits.
