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

Build once, in WSL (the package links to the repo, so later edits only need the build again):

```bash
mkdir -p ~/e6_ws/src && cd ~/e6_ws
ln -s /mnt[removed path] src/salbotics_explorer_sim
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
| `/range/front`, `/range/front_left`, `/range/front_right` | sensor_msgs/Range | each laser's 25 deg cone (7 x 7 rays), the nearest return, +inf past 1.2 m |
| `/knees` (in) | std_msgs/Float64 | 0-1000 (the firmware's pot scale, up = body high); moves at the L16's 6.25 s stroke |
| `/joint_states` | sensor_msgs/JointState | every joint (RViz through robot_state_publisher) |

How it works:
- The node (`src/e6_sim_node.cpp`) turns `/cmd_vel` into six wheel speeds and four corner angles with the firmware's
  own `rover2.h`. It uses the same tightest-arc clamp, spin on the spot and corner tracker as the brain, and the
  brain's soft start (0 to full in 0.5 s).
- Gazebo runs DART physics. Wheels, corners and knees are speed-controlled, with their torque capped at the motor,
  servo and L16 values.
- The differential bar is a stiff torsion spring (`src/differential_bar.cpp`, 2000 N.m/rad, Design).
- Not simulated yet: the setups, speed caps and guards (CP-V14), the battery (no `/battery_state`).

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

Forklift pack (CP-F3): the bridge's `protocol.py` also reads the fork height, lift state, limit loop, load and
bogie angle from the telemetry (`Telemetry.fork_mm`, `lift_state`, `lift_loop_closed`, `load`, `bogie_deg`; `None`
without that part). No ROS topics for them yet: lifting stays on the phone, the console or a sketch.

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
