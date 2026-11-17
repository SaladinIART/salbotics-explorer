# Crawler 2B: floor-to-wall transition (CP-W3, D-027)

Written from `sim/crawler_transition.py` (`sim/out/crawler_transition.json`); `base_station/tests/test_crawler_transition.py`
keeps it in step. Desk study: first-order statics, every input labelled. D-027 places the crawler on the wall by
hand; this asks whether it could drive onto the wall by itself (the inside corner). It uses the CP-W1 magnet plate
(60.6 N under the belly) and the CP-W2 drive (four 60 mm rubber wheels).

![The three concepts at the corner](crawler_img/transition.png)

**Phase 1:** the front wheels meet the wall, and the nose must rise. The wall gives the front wheels at most grip
squared times the rear wheels' load (0.5 x 0.5, Assumption). That has to beat the weight and the belly magnet still
pulling the body down to the floor.

**Phase 2:** the nose is up and the body sits diagonal in the corner. The magnet is now far from both plates, so
nothing holds the front wheels to the wall.

| Concept | Phase 1: lift the nose | Phase 2: hold the front on the wall |
|---|---|---|
| A: today's layout | lift needed 36.2 N, available 18.1 N (fails) | magnet 53.0 mm from the plates, 2.6 N (fails) |
| B: a longer body | lift needed 36.2 N, available 18.1 N (fails) | magnet 88.4 mm from the plates, 1.0 N (fails) |
| C: a front flipper (servo arm) | servo needs 2.17 N.m, has 1.08 (fails) | magnet 53.0 mm from the plates, 2.6 N (fails) |

**D: two segments on a hinge, magnetic wheels.** This is the route the sums point to. The pull acts at each wheel's
own contact, so the front wheels hold to the wall as soon as they touch it. Each front wheel would need about
17.7 N of pull. That is a different crawler, with magnetic wheel size, the hinge and
steering still to study.

**Recommendation.** Keep D-027: the crawler is placed on the wall by a person. With the belly magnet and rubber wheels none of A-C drives onto the wall: the magnet that holds it on a wall holds it to the floor at the corner, and once the nose is up the magnet is too far from both plates to hold the front wheels. Self-transition needs the adhesion at the wheels (concept D: two segments on a hinge, magnetic wheels): a study of its own if the owner wants it.
