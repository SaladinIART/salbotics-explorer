# Crawler 2B: magnetic-wheel two-segment study (CP-B7, optional, D-032)

Written from `sim/crawler_magwheel.py` (`sim/out/crawler_magwheel.json`); `base_station/tests/test_crawler_magwheel.py`
keeps it in step. Desk study, first-order sizing; nothing is bought.

**Why it exists.** CP-W3 showed the belly-magnet Gecko cannot drive from the floor onto a wall: the magnet holds
its nose to the floor. The way round is to put the grip at each wheel instead (magnetic wheels), on two segments
joined by a hinge. The front segment's wheels then hold to the wall as soon as they touch it, while the rear
segment's still hold the floor.

**Anchors (Supplier-published).** Two magnetic wheels with published pulls:
- a 100 mm wheel of 36 N52 magnets, 553 g, 93 N (US Navy-funded report): about 0.17 N per gram;
- the Magswitch MagWheel 150, 1 kg, 289 N breakaway: about 0.29 N per gram.

**Each wheel must give the larger of two pulls:**
- on the wall, all four wheels together, at a safety factor of 2.5;
- in the corner, the front pair alone, at a safety factor of 1.5.

Steel rims grip at 0.35 (Assumption). The robot's mass grows with the wheels, so the size is solved, not guessed.

| | Low anchor (0.17 N/g) | High anchor (0.29 N/g) |
|---|---|---|
| Each wheel | 272 g, 45.9 N | 112 g, 32.5 N |
| Robot | 2185 g | 1546 g |
| Torque to roll a wheel off the floor at the corner | 5.6 kg.cm | 4.0 kg.cm |
| Motor | N20 too weak; a 25 mm gearmotor x1.78 | x2.52 |
| Parts per robot | about RM 1374 | about RM 1118 |

**Recommendation.** Possible as a heavier crawler: 1546-2185 g on four 112-272 g magnetic wheels (the two published wheels differ by nearly 2 x in pull per gram), with 25 mm gearmotors (the N20 is too weak to roll a wheel off the floor: 4.0-5.6 kg.cm needed per wheel) and parts of about RM 1118-1374. Before deciding: make or buy one magnetic wheel and measure its pull and the torque to roll it over an inside corner (add it to the CP-B4 rig). Keep the Gecko as it is; this would be a second model.
