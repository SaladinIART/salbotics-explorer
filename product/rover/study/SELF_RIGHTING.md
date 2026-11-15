# Study: can the off-road robot right itself? (CP-T3)

Internal note, 2026-11-15, for the owner's decision (plan T). Question: if the off-road robot ends up on its side or
its roof, can a rounded "turtle shell" make it roll back onto its wheels by itself, and what would that take?
Numbers come from `sim/righting_check.py` (`sim/out/righting_check.json`, chart `sim/out/righting_check.png`) and
the concept CAD `cad/rover/build_shell.py` (`cad/rover/out/shell_checks.json`, `shell.step`). Labels:
**Calculated**, **Calculated (CAD)**, **Assumption**, **Supplier-published**.

## 1. The idea in one picture

A body lying on the ground settles where its centre of mass (CoM) is lowest, like water finding the bottom of a
tank. Roll the robot's front view through a full turn and plot how high the CoM sits on each side it could lie on:
every **dip** in that curve is a pose it can rest in. A robot that rights itself has one dip only: on its wheels.

![rest poses](../../../sim/out/righting_check.png)

PLC view: it is the same check as making sure a float or a tilting valve can only settle in one position.

## 2. Today: the box deck cover (Calculated)

| Rest pose | CoM height (mm) | CoM must rise (mm) to roll back onto the wheels |
|---|---|---|
| wheels | 72.8 | 0 |
| left side | 126.5 | 19.5 |
| right side | 127.5 | 18.5 |
| roof | 67.9 | 78.1 |

On its roof the robot is **more** stable than on its wheels (the flat steel cover is wide and the CoM sits low).
It stays there until someone turns it over. That is why CP-T1 switches the motors off and says
`Tipped over: set me back on my wheels`.

## 3. What shape works

A circular arc over the robot works if its **centre sits above the CoM** (a roly-poly toy upside down): then the
roof is a hump, not a dip. Two more rules come out of the search:
- **Wrap the shell down past the tyres** (20 deg below the arc's centre). If it stops level with its centre, the
  face between the shell's edge and the tyre's bottom corner is a new dip, and the robot rests on its side.
- **Keep the shell light.** Its own mass lifts the CoM, which then needs a higher centre, so a bigger shell, and so on.
  Steel never settles: see the table.

The search (`search()`, 4 mm / 10 deg grid) kept only shapes that still have one dip with the CoM moved **5 mm any
way** (Assumption: cables and packs). With the same top height but the centre 30 mm lower, the polycarbonate shell
would rest on its roof again (25 mm rise to get off it). So the arc's centre is the number that matters.

| Version | Arc centre / radius (mm) | Top (mm) | Width (mm) | Mass change (g) | CoM (mm) | Lowest tipping angle | Margin over the 30 deg stop |
|---|---|---|---|---|---|---|---|
| Today (box cover) | none | 140.7 | 254 | 0 | 72.8 | 45.5 deg | 15.5 deg |
| 1.5 mm polycarbonate shell, replaces the cover | 84 / 156 | 240 | 312 | -80.7 | 72.5 | 45.6 deg | 15.6 deg |
| 2 mm printed PETG shell, replaces the cover | 88 / 160 | 248 | 320 | +27.8 | 76.1 | 44.2 deg | 14.2 deg |
| Two 12 x 2 mm steel roll hoops, the cover stays | 88 / 160 | 248 | 320 | +326.5 | 79.9 | 42.8 deg | 12.8 deg |
| 1 mm steel shell, replaces the cover | 120 / 180 | 300 | 360 | +1008.4 | 106.2 | 34.9 deg | 4.9 deg: **fails** the 10 deg rule |

Mass changes include 4 struts of 12 x 2 mm steel flat bar (Calculated (CAD): 83 g for the shell, 89 g for the hoops)
plus bolts (Assumption). Tipping angles are `offroad_check.py`'s, scaled to the new CoM height (same footprint).

## 4. Concept CAD (`build_shell.py`, Calculated (CAD))

- **Polycarbonate shell:** the 156 mm arc, 1.5 mm thick, as long as today's cover (225 mm), 241 g (the sums: 243 g),
  on 4 struts from the deck's edges. Open at both ends (end caps would close it for rain).
- **Roll hoops:** two 12 x 2 mm steel hoops over the axles (x = +/-75 mm), 230 g together, each on 2 struts; the
  box cover stays for dry weather.
- Checked against the off-road pack (plate, axle, tyres with the axle at rest, cover): **no overlap** for either.
  The hoops clear the tyres' top corners with the front axle swung up 18.6 mm by at least 5 mm (Design rule).
  Not done: strut holes, bends and fixing to the deck, the end caps.

## 5. How each could be made

| Version | How | Tooling | Notes |
|---|---|---|---|
| Polycarbonate shell | Heat and drape 1.5 mm sheet over a 156 mm former (a pipe or a printed buck) | A former | Cold-bending solid sheet needs a radius of roughly 150-200 x the thickness, about 225-300 mm for 1.5 mm (Assumption: typical sheet makers' guidance, check the supplier's sheet); 156 mm is too tight, so it must be heat-formed |
| PETG shell | 3D print in 4-5 bands that bolt together | None | Heavier and slower to make; fine for a few units |
| Steel roll hoops | Bend 12 x 2 mm flat bar round a 160 mm former, like a hoop | A former (any metal shop) | Same supplier as the steel parts; cheapest per unit; adds 326 g |
| Steel shell | Rolled 1 mm sheet | Rolls | Too heavy: the robot would be easier to tip, not harder |

## 6. What the sums do not cover

- **Static only:** the robot settles slowly and rolls without sliding. Near the top of the roof the push is small
  (the centre is only 8-12 mm above the CoM), so a stone or long grass can hold it; a bigger margin means a taller
  shell. Bounce, momentum and a slope are not modelled.
- **Front view only:** landing on its nose or tail (end over end) is not checked. The shells are open at the ends.
- **A wider, taller robot:** 312-320 mm wide (today 254) and 240-248 mm tall (today 141). The hoops or shell
  stick out 29-33 mm beyond each tyre and can catch on posts; they also act as side bumpers.
- Line-follower and forklift packs do not fit with the off-road pack anyway (the configurator already says so).

## 7. Recommendation (for the owner to decide)

1. **Do not build it yet.** The robot stops itself at 30 deg and cannot tip before about 45.5 deg (Calculated), so
   tipping over should be rare: a sideways drop off a kerb, or a knock. CP-T1 already switches everything off
   and asks for help. Count real tip-overs first, in the bench build (CP-9) and FYP experiment 9.
2. **If it is wanted, offer the steel roll hoops** as a small option: made by the same steel supplier with one
   former, no new material, the dry-weather cover stays, and it passes the tipping margin (12.8 deg). Cost:
   +326 g, +107 mm height, +66 mm width.
3. **The polycarbonate shell** is the better shape (lighter than today, CoM unchanged, best tipping margin) but needs
   heat forming and end caps: worth it only if the hoops prove the idea and customers want a closed cover.
4. **Not steel sheet.**
