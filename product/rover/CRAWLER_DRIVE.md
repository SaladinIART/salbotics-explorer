# Crawler 2B: wheels against tracks (CP-W2, D-027)

Written from `sim/crawler_drive.py` (`sim/out/crawler_drive.json`); `base_station/tests/test_crawler_drive.py`
keeps it in step. Desk study, first-order, every input labelled; nothing is bought.

**Owner (grill, CP-W2):** the crawler must drive over a 3 mm weld bead or plate lap.
It carries the CP-W1 magnet plate (60.6 N at its 5 mm gap).

| | 4 wheels | 2 tracks |
|---|---|---|
| Climbs a step of | 3.2 mm (60 mm wheels) | 15 mm (raised front) |
| Motors | 4 | 2 |
| Magnet rise on the weld | 1.5 mm (one axle) | 3 mm (rigid bottom) |
| Pull while crossing | 48.3 N | 39.4 N |
| Sliding safety factor while crossing | 2.05 | 1.68 |
| Turn on the spot (need / grip) | 0.6 | 0.45 |
| Climbing torque per motor | 1.04 kg.cm (margin 2.31) | 1.18 kg.cm (margin 2.04) |
| Top speed | 0.27 m/s | 0.13 m/s |
| Running gear mass | 180 g | 180 g |

**Notes on the sums:**
- **Steps:** a driven wheel pressed onto the wall climbs a step only up to r (1 - cos phi), with tan phi the grip
  (0.5, Assumption): about 10 % of its radius.
- **Magnet over the weld:** while crossing, the magnet's gap grows by the weld lift, so its pull drops (the CP-W1
  magnet model). The weld passing under the module clears it by 2 mm either way.
- **Turning on the spot:** the ratio is the drive force a side needs over what the grip gives (under 1 turns). The
  sideways-scrub factors are Assumptions.
- **Motors:** N20 1:150 at 6 V, 2.4 kg.cm stall (Assumption: check at CP-W4).

**Recommendation: wheels.** Four 60 mm wheels pass every check: they climb the 3 mm weld, keep the sliding safety factor at 2.05 while one axle is on it (tracks drop to 1.68: a rigid track lifts the whole magnet), turn on the spot (ratio 0.6), run faster (0.27 m/s against 0.13) and use common parts (N20 motors, robot wheels). But they climb only 3.2 mm: a taller seam needs bigger wheels or the tracks, which climb 15 mm.
