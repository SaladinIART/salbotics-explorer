# Rover 2A drive board firmware (CP-R8)

RP2040 firmware for the 12 V drive board (`product/rover/DRIVE_BOARD.md`). Plain pico-sdk (BSD-3).

- `main.cpp`: the hardware layer. It handles the UART link (interrupt ring), six PIO encoder counters, twelve 20 kHz PWM lines, and I2C to the PCA9685, INA219, TCA9548A and the three AS5600. It also reads the knee home switch and blinks the heartbeat LED.
- `../lib/rover_core/src/drive_core.h`: the decisions, host-tested in `firmware/test/test_drive_core`. That covers the speed loops, the current clamp, the servos, the knees, the angles, the faults and the status.
- `../lib/rover_core/src/drive_link.h`: the link frames, shared with the brain (`test_drive_link`).
- `quad4.pio` / `quad4.pio.h`: the x4 quadrature counter, our own program, assembled by hand (`test_drive_quad`).

## Build

```
pip install cmake ninja
python firmware/tools/build_drive_board.py
```

- **pico-sdk:** set `PICO_SDK_PATH` (default `../tools/pico-sdk` beside this repository's folder, tag 2.1.1, no submodules needed).
- **Toolchain:** set `PICO_TOOLCHAIN_PATH` (default: PlatformIO's `toolchain-gccarmnoneeabi`).
- **Output:** the build writes `firmware/.pio/drive_board/rover2_drive.uf2`.

## Flash

Hold BOOTSEL (SW1), press RESET (SW2), then copy the .uf2 to the RPI-RP2 drive.

## Host tests

```
pio test -e native -f test_drive_core -f test_drive_quad -f test_drive_link
```

On Windows, put `firmware/tools/zigcc` on PATH first: it is the host compiler.

## Not yet checked on hardware (CP-R12)

- The direction of each motor and encoder (the right side is negated in `main.cpp`).
- The speed-loop gains.
- The servo scale (11.1 us per degree).
- The knee stroke time.
- The INA219 shunt reading.
- The AS5600 rest readings.
