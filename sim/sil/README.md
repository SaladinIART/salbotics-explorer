# Explorer 6 software-in-the-loop (CP-V11a and CP-V11b, D-040)

The real firmware drives the simulated robot. `SalboticsRobot.cpp` (the brain, unchanged) and `drive::Board` (the drive
board's logic in `drive_core.h`, unchanged) are compiled into one DLL on the PC. MuJoCo plays the robot, using the
CP-V9 model and the CP-V10 motor model. Every number here is **Simulated** unless labelled otherwise.

| File | What |
|---|---|
| `build.py` | `python sim/sil/build.py` builds `build/e6_sil.dll` (git-ignored) with zig's clang (`python -m ziglang`), in about 10 s. It rebuilds only when a firmware or stub source is newer than the DLL. |
| `sil_hw.cpp` | The PC side of the brain's Arduino world (Serial, the link UART, clock, Preferences, I2C, VL53L0X, pins, web server), the simulated drive board loop, and the C interface |
| `stubs/` | Headers in place of `Arduino.h`, `Preferences.h`, `Wire.h`, `VL53L0X.h`, `esp_mac.h` and `driver/pulse_cnt.h` |
| `sil.py` | `SilRobot`: loads a fresh copy of the DLL (fresh firmware state), couples it to MuJoCo, and offers `console()`, `run()`, `estop()` and `link()` |
| `demo.py` | Drive it yourself: `python sim/sil/demo.py [flat, rough, slope, kerb or steep]` opens a MuJoCo window with keyboard driving, the four setups, the knees and the e-stop. No ROS 2 or WSL. The keys are listed in the window. |
| `base_station/tests/test_e6_sil.py` | The CP-V11a pass list (7 tests, about 3 s) |
| `sil.SilRobot(grids="dark")` | adds the four v1.1 grid sensors (`"sun"` = daylight); frames in `robot.grid`. The firmware does not read them until CP-N4 |
| `floor_api.cpp` | A C interface to `rover_floor.h` for `sim/e6_floor.py` (its own small DLL) |
| `map_module_api.cpp`, `e6_map_link_checks.py` | The lidar module's real program logic (`map_module.h`) in a small DLL, and the check of the whole way from the lidar over a made-up Wi-Fi to the map (CP-L9) |

```python
import sys; sys.path.insert(0, "sim/sil")
from sil import SilRobot
r = SilRobot()                      # the brain starts, finds the IMU, lasers and drive board, waits for reset
r.console("reset", 0.3)
r.run(3.0, every=0.2, each=lambda s: s.L.sil_console(b"vel 0.3 0"))
print(r.speed(), r.log[-400:])
```

## The loop and the hardware model (owner grill, 2026-12-06)

**Timing**
- Physics every 1 ms.
- The brain's `robot.update()` every 1 ms. It runs its own 20 ms scan (kTickMs).
- The drive board's scan every 10 ms (kLoopHz). Like `drive_board/main.cpp`, each scan reads the link, steps the board and sends the Status frame.
- The link bytes travel in two queues that stand in for the J18 wires. Each can be cut (`link()`).

**Wheels and steering**

| Part | Simulated as |
|---|---|
| MDD3A driver | Volts = duty × pack volts. Duty 0 with the pack on is a brake (motor shorted). Pack off (e-stop) means no supply, so the wheels coast. |
| Motor | CP-V10: Pololu 37D 70:1 at 12 V, 5.5 A stall, 150 rpm (Supplier-published). Gearbox drag from the no-load current (Calculated). Rotor 2.5e-6 kg·m² (Assumption). |
| Encoders | 4480 counts a wheel turn, whole counts, forward positive. `main.cpp`'s right-side sign flip is already applied. |
| AS5600 | 12-bit raw from the differential bar and bogie angles, with the board's zero and sign settings. |
| Servos | Pulse to angle through the board's own scale. No pulse, or no motor pack, means limp (0.05 N·m backdrive, Assumption). |

**Knees**
- Pots: 12-bit raw counts. The configured ends sit at the knee's travel ends; "up" (body high) reads high.
- L16 actuators move at the 6.25 s full stroke (Supplier-published). With no motor pack they hold, because the lead screw does not back-drive (Assumption, bench S8.11).

**Power and sensors**
- 3S pack at 11.1 V, steady with no sag (Assumption). The INA219 current is the wheels' current.
- The e-stop sets the pack to 0 V (D-042).
- MPU-6050: a register map filled from MuJoCo's accelerometer and gyro. Its axes are assumed to sit on the robot's axes (Assumption), at ±2 g and 500 °/s.
- Three VL53L0X lasers from MuJoCo's rangefinders, with a new reading every 33 ms. "Nothing in range" reads 8190.
- No sensor noise yet.

**Before start-up, NVS holds:** `chassis` = 3 (six-wheel, as `chassis sixwheel` leaves it). There is no saved level, so the tilt is taken from start-up.

## Results (CP-V11a pass list)

| Check | Result (Simulated) |
|---|---|
| Built from the firmware unchanged | Yes. The only fix needed was four missing stubs (`sigmaDeltaAttach` and `sigmaDeltaWrite`). |
| Start-up | The brain finds the IMU, all 3 lasers and the drive board, then reaches "Start-up done: manual". `vel` before `reset` is refused and nothing turns (duty 0). |
| `vel 0.3 0` | 0.30 m/s (within 1 %) and straight (under 2 % sideways), with no faults. Wheel duty is about 0.38. |
| STOP | Brakes to rest in 0.15 s, within 22 mm of the STOP from 0.30 m/s. |
| E-stop (pack 0 V) | Motor currents fall to 0 and the robot coasts 88 mm in 0.64 s from 0.30 m/s, matching CP-V10's sum. The brain prints "motor power off (e-stop)". After the pack returns, `vel` is refused until `reset`; after `reset` it drives again. |
| Brain-to-board frames cut | The board brakes 109 ms later: its 100 ms watchdog plus one scan. |
| Board-to-brain frames cut | The brain stops everything ("drive board not answering") and the robot is at rest within 0.41 s. That is the 200 ms Status timeout plus the brain's ramped stop. |

## Findings for the owner (the firmware is unchanged in CP-V11a)

1. **After a brain-to-board link loss, the robot drives off again by itself.**
   - The board brakes correctly on its watchdog.
   - But when frames come back, the wheels follow the last `vel` again with no STOP or `reset`. kLinkLost is not one of the brain's stop faults.
   - D-042 rules out an automatic restart after the e-stop. The same reasoning probably applies here.
   - Possible fix: make the brain latch a STOP when kLinkLost rises. That needs an owner decision.
2. **While the board-to-brain link is down, each refreshed `vel` is accepted and then cancelled at the next scan.**
   - The console prints "STOP: drive board not answering" every 200 ms.
   - The wheels get a brief kick of up to 0.037 duty (about 0.4 V).
   - Possible fix: refuse motion while the link is down (`safety::motion_refused`).
3. **(Fixed, CP-V11d) Every start-up printed "the drive board lost our frames (watchdog)".** The board reports kLinkLost until the brain's first Drive frame arrives. It is a false alarm that an operator may chase.
4. **(Fixed, CP-V11d: it now prints the board's 4480) The brain's start-up line showed the kit's numbers** ("75 rpm gearbox, 3080 counts per wheel turn"). The drive board counts 4480 a turn (its Config). The brain only uses 3080 for its virtual skid wheels, so it is consistent inside the brain, but the line is misleading.

## Findings from the demo (2026-12-25, Simulated; both closed)

1. **(Fixed 2026-12-25) A held spin at 0.8 rad/s or more hunted.** The corners kept swapping between two sets of angles, the turn jerked (264 deg in 8 s, 367 asked), and Flat gave false tilt warnings (12-19 deg read, 0.2 deg true). At 0.4-0.5 rad/s the spin was steady. Cause: the two speed loops leave a few mm/s of forward speed, which flipped the choice between spin and arc angles (`product/rover/E6_GAPS.md`, "The jerky turn"); the firmware now decides from the command (`test_e6_turns.py`). The demo still asks for 0.5.
2. **`knee 0` (or `knee down`) ends in a knee fault** in this simulator, with the joint within 0.1 deg of its end. `knee 20` does not. Explained 2026-12-25: the simulator's knee pots are not calibrated, so the end reads as a broken wire; after `kpot` both ends work. The demo uses 20.

## Not covered

- `drive_board/main.cpp`'s RP2040 layer: PWM, PIO encoders, ADC, I2C and the UART interrupt.
- The Wi-Fi phone dashboard (`web_server.cpp`).
- Arduino and ESP-IDF timing: the brain here never runs late.
- Sensor noise (added in CP-V11b).

## CP-V11b: the tests (`e6_sil_checks.py`)

`python sim/sil/e6_sil_checks.py` (about 90 s) writes `sim/out/e6_sil_checks.json` and `product/rover/E6_SIL_CHECKS.md`;
`--quick` runs the chart and the guards only. Tests: `base_station/tests/test_e6_sil_checks.py` (10, about 20 s).

What `sil.py` gained for it:
- `SilRobot(stand_m=0.08)`: the body held up (the bench stand; the IMU reads gravity, not free fall).
- Noise on by default (`noise=False` turns it off): MPU-6050 at 400 ug/sqrt(Hz) and 0.005 deg/s/sqrt(Hz) with the
  DLPF off (Supplier-published), INA219 +/-50 mA (Assumption), a fixed seed.
- The lasers as 25 deg cones (VL53L0X, Supplier-published), 7 x 7 rays, the nearest return (Assumption), new every
  33 ms; `tof_cone = False` gives V11a's single ray.
- `status()`: the board's measured rpm and model currents; `tilt_world(deg)`: on a slope after a start-up on the flat;
  `imu_tilt_deg`: the IMU made to read more tilt; `tyre=True`: CP-V10's tyre spring; `knee_override`: a test hand.

The results, the settled values and findings F1-F7 are in `E6_SIL_CHECKS.md`. The V11a link findings 1-2 and F1-F3 were fixed
in CP-V11c; V11a findings 3-4 and F5 in CP-V11d.
