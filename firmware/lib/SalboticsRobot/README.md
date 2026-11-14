# SalboticsRobot library

Program the Salbotics robot kit in a few lines:

```cpp
#include <SalboticsRobot.h>

void setup() { robot.begin(); }
void loop()  { robot.go(50); robot.turn(90); }   // a 50 cm square, forever
```

`robot` is ready-made, like `Serial`. While your program runs, the robot keeps its safety stops (battery, obstacle,
lost link), the serial console (Enter on an empty line stops the motors) and the phone dashboard. Give it time:
call `robot.update()` in `loop()` and use `robot.wait(ms)` instead of `delay(ms)`. After a person presses STOP,
your program's moves are paused until someone types `resume` in the Serial Monitor.

All functions, with units and what they return: [`src/SalboticsRobot.h`](src/SalboticsRobot.h).

With the forklift pack the rear wheels sit on a steered bogie: the same moves (`go`, `turn`, `drive`) steer instead
of skidding, `turn` pivots about the front axle, and `robot.hasSteering()` / `robot.steeringAngle()` tell your
program the bogie is there and where it points.

Two battery packs (D-025): `robot.batteryVolts()` is the motor pack (0 with the motor switch off),
`robot.controlVolts()` the control pack, `robot.motorAmps()` the current the motors draw (from the INA219 on the
carrier), and `robot.motorSwitchOn()` says whether the motors have power. `robot.motorsAllowed()` is false when either
pack is flat or the motor switch is off.

Forklift lift (forklift pack): `robot.homeLift()` first (it finds the bottom switch), then `robot.liftTo(mm)` (0 to
78 mm); `robot.forkHeight()` and, with the FYP Pro lasers, `robot.hasLoad()` (a box on the forks). With the
forklift, the front laser senses the load and only the side lasers stop the robot for obstacles.

Off-road pack: `robot.tiltDegrees()` (FYP Pro IMU; the robot stops itself at 30 deg) and `robot.wheelSlip()`. Set the
chassis once with `chassis offroad` in service mode on the console.

## Examples

| Example | What it shows | Kit |
|---|---|---|
| SquareDrive | blocking moves, odometry error | Starter (IMU: FYP Pro) |
| WallFollow | a P controller on a laser distance | FYP Pro |
| ObstacleAvoid | a two-state state machine | FYP Pro |
| LineFollow | your own PD line follower, compared with the built-in one | line follower pack |
| DataLog | a speed step logged as CSV for a report | any |
| Dashboard | the phone dashboard next to your own code | any |
| BatteryTest | how long one charge lasts: squares until the cut-off, a voltage table for your report | FYP Pro (IMU) |
| Forklift | a step chain: home, pick up a box, carry it, set it down; any failed step stops all | forklift pack (lasers: load sensing) |

## Install

**Arduino IDE (2.x):**
1. Boards Manager: install **esp32 by Espressif**, version 3.x.
2. Board: **ESP32S3 Dev Module**; Flash Size 16 MB; PSRAM **OPI PSRAM**; USB CDC On Boot **Disabled** (the console
   uses the COM / UART port).
3. Sketch > Include Library > Add .ZIP Library: `SalboticsRobot-0.1.0.zip` (made by
   `python firmware/tools/make_arduino_zip.py`). The VL53L0X library (Pololu) installs with it.
4. File > Examples > SalboticsRobot.

**PlatformIO:** unzip the library into your project's `lib/` folder and use this environment:

```ini
[env:robot]
platform = https://github.com/pioarduino/platform-espressif32/releases/download/55.03.37/platform-espressif32.zip
board = esp32-s3-devkitc1-n16r8
framework = arduino
monitor_speed = 115200
lib_deps = pololu/VL53L0X@^1.3.1
```
