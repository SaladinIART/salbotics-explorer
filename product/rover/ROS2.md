# ROS 2 with the Salbotics robot (CP-P9, D-023)

The robot appears on your laptop as standard ROS 2 topics, so ROS tools (teleop, RViz, Nav2 experiments, your own
nodes) work with it. A small bridge node runs on the laptop and talks to the robot over the same Wi-Fi link as the
phone dashboard (owner's choice: no ROS code on the robot's chip, nothing to set up on the robot).

Status: **concept, not run on a robot yet.** The bridge's logic is tested on the desk and its ROS 2 build runs in CI;
the first test on hardware is part of CP-9 (checklist at the end).

## What you get

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | laptop -> robot | `linear.x` m/s (max about 0.59), `angular.z` rad/s (+ = left). Held 0.5 s after the last message, then stop |
| `/odom` | `nav_msgs/Odometry` | robot -> laptop | 10 Hz; pose from encoders + gyro, speed and yaw rate |
| TF `odom -> base_link` | | robot -> laptop | `base_link` = body centre on the floor; x forward, y left, z up |
| `/imu/data` | `sensor_msgs/Imu` | robot -> laptop | heading and yaw rate (roll, pitch and acceleration not sent) |
| `/range/front`, `/range/front_left`, `/range/front_right` | `sensor_msgs/Range` | robot -> laptop | FYP Pro laser sensors; `inf` = nothing within 1.2 m |
| `/battery_state` | `sensor_msgs/BatteryState` | robot -> laptop | volts and a rough % |
| `/robot/note` | `std_msgs/String` | robot -> laptop | stop reasons and move results |
| Static TF `base_link -> laser_*`, `imu_link` | | | sensor positions from the CAD |

## 1. Connect

1. Switch the robot on. Its Serial Monitor (or the sticker) gives the Wi-Fi name `Salbotics-XXXX` and password.
2. Join that Wi-Fi on the laptop. The laptop has no internet while it is connected (use a cable or a second Wi-Fi
   adapter if you need both).
3. Check: open `http://192.168.4.1` in a browser. The phone dashboard should load.

## 2a. Run it with Docker (any laptop, no ROS install)

Install Docker (Docker Desktop on Windows or macOS). In this repo:

```bash
docker build -t salbotics-ros2 ros2
```

Build it once while the laptop still has internet (before joining the robot's Wi-Fi).

```bash
docker run -it --rm --name salbotics salbotics-ros2
```

The bridge starts and prints `connected; asking for control`. In a second terminal, drive with the keyboard:

```bash
docker exec -it salbotics bash -ic "ros2 run teleop_twist_keyboard teleop_twist_keyboard"
```

And watch the robot:

```bash
docker exec -it salbotics bash -ic "ros2 topic echo /odom"
```

On Linux, add `--network host` to `docker run` so ROS nodes outside the container (RViz) see the topics too.

## 2b. Run it on Ubuntu 24.04 with ROS 2 Jazzy installed (also WSL2)

```bash
sudo apt install python3-websocket ros-jazzy-teleop-twist-keyboard
mkdir -p ~/salbotics_ws/src && cp -r ros2/salbotics_robot_bridge ~/salbotics_ws/src/
cd ~/salbotics_ws && colcon build && source install/setup.bash
ros2 launch salbotics_robot_bridge bridge.launch.py
```

RViz: fixed frame `odom`, add Odometry (`/odom`), Range (the three `/range/...`) and TF.

## 2c. The simulation PC: WSL Ubuntu 24.04 on D: (CP-V12)

The Gazebo work (Explorer 6 simulation) runs in its own WSL distro. The older Ubuntu 22.04 (ROS 2 Humble) is left
as it was.

| Item | Value |
|---|---|
| Distro | `Ubuntu-24.04-D` (Ubuntu 24.04.5 LTS), disk `D:\WSL\Ubuntu-24.04\ext4.vhdx`, about 8.4 GB after the install |
| Installed | `ros-jazzy-desktop` (RViz, demos), `ros-jazzy-ros-gz` (Gazebo Harmonic, gz sim 8.15), `ros-dev-tools` (colcon, rosdep) |
| Download | 1.04 GB of packages (4.2 GB unpacked), plus the 0.4 GB Ubuntu image |
| ROS set up | `/opt/ros/jazzy/setup.bash` is sourced for every shell (`/etc/bash.bashrc`) |
| Drawing | `GALLIUM_DRIVER=d3d12` in `/etc/environment`: OpenGL goes through the laptop's Intel Iris Xe (D3D12). Without it Mesa falls back to `llvmpipe`, drawing on the CPU |
| ROS messages | `FASTDDS_BUILTIN_TRANSPORTS=SHM` in `/etc/environment` (CP-V13, see below) |

First start: `wsl -d Ubuntu-24.04-D` asks you to make a Linux user name and password (yours to choose). Everything
was installed as root before that, so nothing else is needed.

Checks run in CP-V12 (measured on this PC, 2026-12-07):

| Check | Result |
|---|---|
| `ros2 run demo_nodes_cpp talker` + `ros2 topic echo /chatter` | messages arrive (`Hello World: 4`) |
| `gz sim -s -r shapes.sdf` (no window) | real-time factor 1.00 |
| `gz sim -r shapes.sdf` (window, ogre2, on the GPU) | real-time factor 1.00-1.01; the window opens. One harmless warning: anti-aliasing 8 is not offered, Gazebo uses 4 |

The window's frame rate was not measured (`glxgears` is not a fair test through WSLg). Judge it by eye when the
Explorer 6 model is in Gazebo (CP-V13). If it is jerky, check that `glxinfo -B` shows
`D3D12 (Intel(R) Iris(R) Xe Graphics)`.

```bash
wsl -d Ubuntu-24.04-D
gz sim shapes.sdf          # Gazebo test world
rviz2                      # RViz
```

ROS messages on this PC go through shared memory: `FASTDDS_BUILTIN_TRANSPORTS=SHM` in `/etc/environment` (CP-V13).
WSL's mirrored networking with its firewall on blocks the middleware's UDP, so with the default two ROS programs on
the same PC never see each other. The catch: ROS on this distro cannot talk to another computer. After a crash, stale
files in `/dev/shm` (`fastrtps_*`) can block it too: delete them with nothing running.

## 2d. Explorer 6 in Gazebo, driven from ROS 2 (CP-V13)

The simulated robot answers the same topics as the real robot's bridge, so anything written against the bridge
(teleop, RViz, a navigation node) can be tried on the simulation first.

Whole picture in one place (flowcharts of the start-up, packages, topics and the 20 ms scan, action and reaction
table, and a step-by-step demo with the result to expect at each step): `E6_ROS2_FLOW.md`. The full Windows 11
walk-through for a live demo (screen layout, timings, troubleshooting; RViz preset `config/e6_demo.rviz`):
`E6_DEMO_WINDOWS.md`.

Build once, in WSL (the package links to the repo, so later edits only need the build again):

```bash
EXPLORER=/mnt/c/path/to/salbotics-explorer   # where you cloned this repo, as WSL sees it
mkdir -p ~/e6_ws/src && cd ~/e6_ws
ln -s $EXPLORER/ros2/salbotics_explorer_sim src/salbotics_explorer_sim
colcon build --symlink-install && source install/setup.bash
```

Run, then drive from a second terminal:

```bash
ros2 launch salbotics_explorer_sim sim.launch.py        # gui:=false for no window
ros2 run teleop_twist_keyboard teleop_twist_keyboard     # second terminal (source the workspace first)
ros2 topic pub --once /knees std_msgs/msg/Float64 "{data: 1000.0}"   # body up; 500 = drive height
```

| Topic | Type | From |
|---|---|---|
| `/cmd_vel` (in) | geometry_msgs/Twist | teleop; held 0.5 s, then stop (as the bridge) |
| `/odom` + TF odom -> base_link | nav_msgs/Odometry | the simulated wheel speeds and corner angles, through the firmware's `r2::measured_twist` |
| `/odom/ground_truth` | nav_msgs/Odometry | Gazebo's true position, to see the odometry error |
| `/imu/data` | sensor_msgs/Imu | Gazebo IMU, frame `imu_link` |
| `/range/front`, `/range/front_left`, `/range/front_right` | sensor_msgs/Range | each laser's 25 deg cone (7 x 7 rays, bridged as a point cloud), the nearest return, +inf past 1.2 m |
| `/knees` (in) | std_msgs/Float64 | 0-1000 (the firmware's pot scale, up = body high); moves at the L16's 6.25 s stroke |
| `/joint_states` | sensor_msgs/JointState | every joint (RViz through robot_state_publisher) |

How it works:
- The node (`src/e6_sim_node.cpp`) turns `/cmd_vel` into six wheel speeds and four corner angles with the firmware's
  own `rover2.h`. It uses the same tightest-arc clamp, spin on the spot and corner tracker as the brain, and the
  brain's soft start (0 to full in 0.5 s).
- Gazebo runs DART physics. Wheels, corners and knees are speed-controlled, with their torque capped at the motor,
  servo and L16 values.
- The differential bar is a stiff torsion spring (`src/differential_bar.cpp`, 2000 N.m/rad, Design).
- The setups, speed caps and guards: section 2e. Not simulated: the battery (no `/battery_state`) and the drive
  board's own stall and reverse trips.

Results (Simulated, `ros2 run salbotics_explorer_sim drive_check.py`, 2026-12-07, two runs):

| Check | Result | Limit (Design) |
|---|---|---|
| Forward until `/odom` reads 1 m | true distance within 25-29 mm; 0-1 mm sideways | 30 mm, as hardware test 2 |
| Front laser vs the box's true gap | 0.405 / 0.405 m and 0.409 / 0.409 m | 30 mm |
| Spin, 0.5 rad/s asked | 0.48-0.49 rad/s, centre drift under 3 cm | 0.45-0.55 |
| Arc at 0.30 m/s, 0.5 rad/s asked | 0.45 rad/s | 0.45-0.55 |
| Knees to the up end from drive height | 3.2 s (the stroke says 3.1 s for half) | 7.25 s |
| Differential bar, rocker_L + rocker_R | 0.04 deg at worst | 0.5 deg |

`/odom` reads about 2.5 % long. The wheels' contact sits slightly into the floor in DART, so they roll on a smaller
radius. A real tyre squashes the same way: calibrate the wheel size on the real robot (hardware test 2).

What went wrong on the way (CP-V13), so it is not repeated:

| Tried | Result |
|---|---|
| Gazebo's Bullet Featherstone engine | keeps the URDF `<mimic>` bar, but the corners would not steer even at 10 N.m |
| DART with the `<mimic>` | the bar is ignored |
| The bar as real links | no engine accepts a closed loop |
| Torque-controlled wheels (MuJoCo's gains) | chattered on DART's light wheels: `/odom` read 20 % short |
| Bar damping 20 N.m.s/rad | unstable: it jammed the knees. Now 2 |

To stop a run cleanly, kill the `gz sim` server too (`pkill -9 -f "gz sim"`). A plain `pkill` leaves it running, and
the next run then mixes two simulations.

## 2e. Surface setups and guards in Gazebo (CP-V14)

Four test worlds, made by `python sim/e6_worlds.py` (seeded, so they never change unseen). Every size is Design,
except the kerb (Owner, 150 mm) and the stones (as the earlier SIL: 30-40 mm).

| World | What is in it |
|---|---|
| `flat` | a box whose near face is 1.6 m ahead; open floor at y = 2 m |
| `rough` | 225 stones, 30-40 mm, over 3 x 3 m from x = 0.5 m |
| `slope` | ramps of 10 / 14 / 20 / 32 deg from x = 0.8 m, at y = 0 / 2 / 4 / 6 m |
| `kerb` | a 150 mm kerb 1.5 m ahead (y = 0); a 15 deg ramp with a 150 mm step on it (y = 3 m) |

```bash
ros2 launch salbotics_explorer_sim sim.launch.py world:=slope y:=4.0      # x, y, yaw: the spawn pose
ros2 topic pub --once /setup std_msgs/msg/String "{data: slope}"           # flat, rough, slope, kerb
ros2 topic echo /robot/note                                                # what the brain would print
```

The node is now a small copy of the brain. It calls the firmware's own pieces in the brain's order:
1. The tilt guard and the 30 deg tilt hold.
2. The laser floor rule and the obstacle stop.
3. The 20 % cap while the tilt hold is on.
4. The setup's speed limit.
5. The Flat tilt warning and the Kerb notes.
6. The Kerb gate.
7. The downhill-only creep.
8. The soft start, then the setup's steering rule.

A new Gazebo plugin (`src/wheel_current.cpp`) turns each wheel's torque into motor amps. 1.40 N.m is the 3 A limit
(Calculated), filtered over 0.1 s (Assumption). The Kerb gate uses it to sense the touch.

Run every case (each one starts its own simulation; about 30 min):

```bash
# per case: launch the case's world and lane, then
ros2 run salbotics_explorer_sim guard_check.py <case> $EXPLORER/sim/out/e6_guard_check.json
```

Results (Simulated, 2026-12-08). Limits are Design, setup values as `rover_setups.h`.

| Case | Result | Pass |
|---|---|---|
| Flat, 0.6 m/s asked, box ahead | top 0.49 m/s; Kerb refused while moving; stopped by the front laser at 462 mm, 0.29 m left at the tyre | yes |
| Flat, floor at knees 0 / 250 / 500 / 1000 (after the F5 fix) | no stops, no Flat warning; 0.15 / 0.12 m/s top under 400, 0.49 m/s at 500 and 1000 | yes |
| Kerb on the flat, a turn asked | straight (0.0 deg), 0.12 m/s top | yes |
| Rough across the stones | 0.35 m/s top, no false stop, 3.67 m crossed | yes |
| 10 deg in Flat | no warning, climbed | yes |
| 14 deg in Flat | "Tilt 12 deg: select Slope", 0.25 m/s on the ramp | yes |
| 20 deg in Slope | 0.25 m/s; a spin asked became an arc (0.19 m, 31 deg) | yes |
| 32 deg | held at 30 deg (true 31.7); forward did nothing; reverse crept down at 0.105 m/s (20 % = 0.104); released under 27 | yes |
| Kerb, 150 mm | "Kerb close" with 0.29 m left at the tyre; front wheels 3.0 A at the face (touch); no refusal | yes |
| Kerb on the 15 deg ramp | forward refused at 14.7 deg after standing; backing off allowed | yes |

Findings for the owner:

| # | Finding | State |
|---|---|---|
| F1 | The Gazebo-to-ROS LaserScan carries one row of the 7 x 7 cone, so a 150 mm kerb under the beam was never seen. | fixed: the node reads the whole cone as a point cloud. Nearest return on the kerb top is now 0.38 m (SIL: 0.405 m) |
| F2 | Wheel contact chatter in Gazebo (about 5 m/s2) read as 9-15 deg of tilt on a flat floor. | fixed: the IMU runs at 1 kHz through the MPU6050's own 44 Hz filter (the firmware's setting) |
| F3 | Explorer 6 does not climb the 150 mm kerb in Gazebo: the front wheels stall at 3 A against the face. The MuJoCo SIL climbed it in 6.1 s. | open. Likely cause, not proven: a wheel lifts itself up a face taller than its radius only if torque / radius (1.40 / 0.065 = 21.5 N, Calculated) beats its load. Bench S8 decides |
| F4 | The foot of a 15 deg ramp pushes the front wheels to 2.8 A, which the Kerb gate takes as the kerb touch. Forward stays allowed until the robot has stood still 1 s. | open: a design question for the gate |
| F5 | Knees fully down (0): the body pitches 7.9 deg nose down and the front laser met the floor at 0.49-0.53 m standing, as near as 0.449 m driving at 0.5 m/s, inside the floor rule's 0.513 m: false obstacle stops in 2 runs of 3, and the Flat 12 deg warning on a flat floor. | fixed (owner grill 2026-12-08): knees-0 line 0.45 m; under 400 the speed is capped to 0.15 m/s and the Flat warning is off (E6_MOTION section 1) |
| F5b | Knees fully up (1000): 3 false stops in 1 run of 3, each right after moving the knees from 0 to 1000. At 1000 alone the floor is never seen (standing or driving). | logged, not chased (likely the knees lagging their command) |
| F6 | In Slope, the 32 deg ramp's face reads as an obstacle at 0.36 m before the tilt hold. | as designed (the stop is on in Slope) |
| F7 | Obstacle stop from 0.49 m/s leaves 0.29 m at the tyre. The trip is at 120 mm + 0.4 s of travel; Gazebo's wheels stop in about 25 mm. | for the bench: the real stopping distance |
| F8 | The Rough case is flaky: in 2 of 5 runs on 2026-12-10 the robot stalled on the stones at about 2.7 m (2.70, 2.72 m) and missed the 3.4 m in the 20 s window; the other 3 crossed 3.67 m in about 12 s. It happened with the CP-V14 launch file too, so it is not the CP-13 camera change. | logged, not chased (likely one stone and DART contact); re-run the case if it fails |

Not simulated: the drive board's own stall and reverse trips (the Kerb stall time), and the battery.

Forklift pack (CP-F3): the bridge's `protocol.py` also reads the fork height, lift state, limit loop, load and
bogie angle from the telemetry (`Telemetry.fork_mm`, `lift_state`, `lift_loop_closed`, `load`, `bogie_deg`; `None`
without that part). No ROS topics for them yet: lifting stays on the phone, the console or a sketch.

## 2f. Front camera for the AI example (CP-13, design study)

Explorer 6 has **no camera**. For the AI-in-ROS-2 example (Explorer 6 Academy, Unit 9), the Gazebo robot can carry
one. It is off by default, because any rendered camera slows the simulation. Real-time factor, headless on this PC
(Simulated, 2026-12-10): 0.26-0.28 without it, 0.23 at 5 Hz, 0.20-0.23 at 15 Hz. 320 x 240 costs the same as 640 x 480.

```bash
ros2 launch salbotics_explorer_sim sim.launch.py world:=kerb camera:=true
ros2 topic hz /camera/image_raw            # second terminal
```

| Item | Value |
|---|---|
| Model | `sim/explorer6/explorer6_gz_camera.urdf`, made by `sim/e6_model.py` next to `explorer6_gz.urdf` (that one is unchanged) |
| Frame | `camera_link` on the body, x 190 mm, z 268 mm, pitched 15 deg down (Design); massless, like the laser frames |
| Image | 640 x 480 rgb8, 70 deg horizontal view (Assumption: a typical small camera), 15 Hz of sim time (Design), clip 0.05-20 m |
| Topics | `/camera/image_raw` (sensor_msgs/Image), `/camera/camera_info` (sensor_msgs/CameraInfo), via `config/bridge.yaml` |
| RViz | `config/e6_demo.rviz` has a "Front camera (design study)" Image panel; it stays empty without `camera:=true` |

A real camera would need a mount and its mass in the CAD first. Gazebo warns that `gz_frame_id` is "not defined in
SDF"; it is still used (the images carry `frame_id: camera_link`).

## 2g. AI example: an advisory detector (CP-14, design study)

Package `ros2/salbotics_explorer_ai`. It reads the 2f camera, runs **YOLOX-Nano** (`yolox_nano.onnx`, Megvii YOLOX
release 0.1.1rc0, Apache-2.0, 80 COCO classes: person, chair, car and so on; no kerb or cone) with onnxruntime on the
CPU, and publishes **only** `/detections` (vision_msgs/Detection2DArray), `/detections/image` (the image with boxes) and
`/ai/advice` (one line of text). It never publishes `/cmd_vel`, `/setup` or `/knees`;
`base_station/tests/test_e6_ai_advisory.py` checks that in the source. The firmware's guards and the e-stop stay the
only things that stop the robot (Explorer 6 Academy, lesson e6-25).

One-time setup in WSL (owner's yes for these downloads, 2026-12-11):

```bash
apt-get install -y python3-venv
python3 -m venv --system-site-packages /root/e6_ai_venv && /root/e6_ai_venv/bin/pip install onnxruntime==1.31.1
bash $EXPLORER/sim/fetch_ai_model.sh       # 3.7 MB, checks the SHA-256
ln -s $EXPLORER/ros2/salbotics_explorer_ai ~/e6_ws/src/ && cd ~/e6_ws && colcon build --symlink-install
```

Run:

```bash
ros2 launch salbotics_explorer_sim sim.launch.py world:=ai_demo camera:=true
ros2 launch salbotics_explorer_ai ai.launch.py                         # second terminal
ros2 topic echo /ai/advice                                             # third; RViz shows "AI detections (advice only)"
```

`world:=ai_demo` (made by `sim/e6_worlds.py`) has a chair 2.5 m ahead and two person-like figures built from plain
shapes, 4 m ahead at y = 1.2 and 6 m ahead at y = -1 (Design; no downloaded models).

Results (Simulated, 2026-12-11, headless, this PC):

| Check | Result |
|---|---|
| Speed | 10.7-11.1 ms per image on the CPU; it handles every camera frame (about 3.3 a real second at real-time factor 0.2) |
| Camera into the node | 14.9 images per simulated second (15 Hz asked) with a reliable subscriber. Best effort lost most of the 0.9 MB images over shared memory, so the node subscribes reliable, depth 2 |
| From the start pose | `person` 0.85 for the figure at 4 m (from its legs and shirt; the 15 deg camera tilt cuts its head off) |
| Misses | the chair (even at score 0.1) and the far figure at 6 m, though its head is in view |
| 1 m from a figure | the camera sees only the legs: "nothing recognised". The "close person: slow down" rule never fires with this camera height and tilt. The lasers still stop the robot (section 2e) |
| Publishers | `/ai/advice`, `/detections`, `/detections/image` only (`ros2 node info /e6_detector`) |
| RViz | subscribes to `/detections/image` with the e6_demo preset |

These misses are the point of the example: a detector is a guess with a confidence, so it only advises.

## Safety

- Every `/cmd_vel` is repeated for 0.5 s, then the bridge sends one stop. Keyboard teleop sends a message per key
  press, so the robot stops half a second after you let go.
- If the bridge, the laptop or the Wi-Fi link dies, the robot stops by itself within 300 ms.
- The obstacle stop (FYP Pro) and the battery cut-off stay on. Any phone's STOP button still works.
- One driver at a time: if a phone already has control, the bridge only listens and warns
  `another phone has control`. Tap **Release control** on the phone.

## Faults

| You see | Likely cause | Fix |
|---|---|---|
| `link to the robot closed; retrying` again and again | laptop not on the robot's Wi-Fi, or the robot's Wi-Fi is off | join `Salbotics-XXXX`; type `wifi` in the robot's Serial Monitor |
| Topics appear but the robot does not move | another phone has control, or the robot stopped after STOP / obstacle / battery | release control on the phone; read `/robot/note` |
| Robot moves in jerks with teleop | key repeat slower than 0.5 s | raise `cmd_timeout` (`ros2 launch ... cmd_timeout:=1.0`) |
| Turns are a bit wrong in `/odom` without the IMU | skid steering: the encoders over-count turns | fit the IMU (FYP Pro) |

## Hardware test (CP-9)

1. Bridge connects, `/odom`, `/battery_state` publish at about 10 Hz (`ros2 topic hz /odom`).
2. Teleop forward 1 m: `/odom` x within 3 cm of a tape measure.
3. Unplug the laptop's Wi-Fi while driving: the robot stops within 0.3 s.
4. Hand in front of the front laser: `/range/front` drops below 0.3 m.
5. Phone has control: bridge warns and the robot ignores `/cmd_vel`.
