# Crawler 2B: adhesion study (CP-W1, D-027)

Written by hand from `sim/crawler_adhesion.py` (`sim/out/crawler_adhesion.json`); `base_station/tests/test_crawler_adhesion.py`
keeps the numbers in step. Desk study: first-order sums, every input labelled; nothing is bought.

**Owner (grill, CP-W1):**
- a light inspection crawler of about 1.2 kg (the ESP32-S3 brain carrier, a small 2S pack,
  2-4 N20-class gearmotors, the swappable adhesion module, 200 g for a camera or sensor);
- safety factor 2.5 against sliding and 2.0 against peeling
  (the tether can tug);
- the magnet sized for a 5 mm gap on 2 mm steel;
- the fan for smooth walls with bumps under 2 mm.

## 1. What the wall must give

| | Value | Why |
|---|---|---|
| Weight | 11.77 N | 1.2 kg |
| Against sliding | 58.9 N | 2.5 x weight / grip 0.5 (Assumption) |
| Against peeling | 34.1 N | 2 x (weight x 45 mm off the wall + a 5 N tether tug at the rear) / half the 150 mm wheelbase |
| **Needed** | **58.9 N** | sliding governs |
| Drive force climbing straight up | 13.54 N | weight + rolling resistance under the attraction; grip margin 2.17 |

## 2. Magnet plate (recommended first)

- **Design:** two N52 pole blocks of 30 x 10 x 15 mm, N and S, on a
  5 mm steel keeper. The module is 30 x 35.0 x 20.0 mm and weighs
  148.7 g with its holder.
- **Pull at the 5 mm gap:** 60.6 N. The 2 mm wall does not saturate.
- **Pull at other gaps:** 3 mm 85.9 N, 8 mm 39.4 N.
- **On 5 mm steel:** 60.6 N.
- **No power and no noise.** The gap is set by spacers. The magnet never touches the wall, so it only adds rolling
  resistance.
- **Model:** a simple magnetic circuit with 60 % leakage (Assumption). Magnet shops publish their assemblies' pull
  at a gap: buy two candidates and measure them (CP-W4).

## 3. Fan and skirt (smooth walls)

- **Skirt:** the best covers the whole 220 x 180 mm footprint.
- **Suction:** 1487 Pa, leaking 11.9 L/s under a brush skirt (0.5 mm effective gap,
  Assumption).
- **Power:** 17.8 W of air power, about 59.2 W electric at 30 % efficiency.
- **Run time:** 17.6 min on the 2S 2,500 mAh pack.
- **Noise:** about 85 dB(A) at 1 m.
- **Mass:** 180 g.
- **The seal sets everything:** a skirt that leaks half as much needs half the power.

## 4. Tether

A safety line, held by a person or tied above. It is never a power cable carrying the load.
- **Catch:** a 0.3 m fall stopped in 3 cm of stretch peaks at about 65.7 N.
- **Line:** 2 mm Dyneema cord (about 1500 N break, Supplier-published), a margin of 22.8.

## 5. Recommendation: the swappable module

**Magnet first.** The magnet plate gives the 58.9 N with no power and no noise and weighs 148.7 g; the fan needs about 59.2 W (17.6 min on the pack) and is loud, and it only works on smooth walls.

| Module bay | |
|---|---|
| Size | 120 x 80 mm under the chassis plate |
| Mounting | 4 x M3 into heat-set inserts on the chassis plate |
| Connector | JST-XH 4P: battery +, ground, a PWM signal (fan ESC), a module-present pin |
| Magnet gap | set by spacers between the module and the chassis plate (5 mm gap to the wall) |
| Module mass limit | 250 g |

The fan module is the bay's fan plus a brush skirt that clips round the body's edge, covering the whole footprint.
CP-W2 picks wheels or tracks on this force; CP-W3 the floor-to-wall transition.
