# ST's VL53L5CX driver (floor sensors, CP-N7)

From https://github.com/stm32duino/VL53L5CX, version 1.2.3 (commit e904f764c1bdd2c35032cb4e9f9bbfdd94329865), copyright 2021
STMicroelectronics, BSD-3-Clause: [LICENSE.md](LICENSE.md). It holds the program that every sensor needs at each power-up (84 kB).

| File | Changed? |
|---|---|
| `vl53l5cx_api.h`, `vl53l5cx_buffers.h` | no |
| `vl53l5cx_api.cpp` | two places, marked SALBOTICS: two waiting loops had a time limit that did not end the loop |
| `platform.h`, `vl53l5cx_class.h` | written new: no Arduino in them, so the laptop can test the driver; only the outputs we use; a read that fails says so (the original tried again for ever) |

Left out: the plugins (cover glass calibration, motion, thresholds) and the examples. The robot uses this driver only to start the
sensors. While driving, `rover_grid.h` reads them in small pieces.
