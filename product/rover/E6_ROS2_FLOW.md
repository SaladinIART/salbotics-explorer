# Explorer 6 in ROS 2 and Gazebo: the whole flow, and a demo you can run

Snapshot, 2026-12-09 (after CP-V14, F5 and CP-V15). Internal page. It shows how one `ros2 launch` brings the
simulated Explorer 6 to life: which packages and processes start, which topics carry what, what the robot does in
every 20 ms scan, and how each command you send turns into a reaction you can see. Section 9 is a step-by-step demo
with the result to expect at each step.

Every robot number here is **Simulated** (Gazebo Harmonic, DART physics) unless labelled otherwise. Firmware values
keep their own label (Owner / Design / Calculated / Supplier-published). Details: `ROS2.md` sections 2c to 2e,
`E6_MOTION.md`, `E6_SIM_SUMMARY.md`.

PLC view of the whole thing: Gazebo is the machine and its field devices, the bridge is the fieldbus coupler,
`e6_sim_node` is the PLC running the same program as the real brain, and your terminal is the HMI.

## 1. The layers

```mermaid
flowchart TB
  subgraph WIN["Windows 11 PC"]
    TERM["Terminal: wsl -d Ubuntu-24.04-D"]
    WSLG["WSLg window: the Gazebo 3D view"]
  end
  subgraph WSL["WSL distro Ubuntu-24.04-D, stored on D:/WSL"]
    ROS["ROS 2 Jazzy (DDS over shared memory)"]
    GZ["Gazebo Harmonic, gz sim 8 (DART physics)"]
    WS["Workspace e6_ws: package salbotics_explorer_sim, linked to the repo"]
  end
  subgraph REPO["Repo salbotics-explorer, on D:"]
    FW["firmware/lib/rover_core: rover2.h, rover_setups.h, rover_safety.h, rover_tof.h, rover_chassis.h"]
    MODEL["sim/e6_model.py makes the robot model (URDF) from the CAD numbers"]
    WORLDS["sim/e6_worlds.py makes the four test worlds"]
  end
  TERM --> ROS
  ROS <--> GZ
  WS --> ROS
  FW -->|"compiled into e6_sim_node"| WS
  MODEL -->|"explorer6_gz.urdf"| WS
  WORLDS -->|"flat / rough / slope / kerb .sdf"| WS
  GZ --> WSLG
```

The same ROS 2 topic names also exist on the real robot. There, `salbotics_robot_bridge` talks to the robot's brain
over Wi-Fi (WebSocket `ws://192.168.4.1/ws`) instead of Gazebo:

```mermaid
flowchart LR
  subgraph SIM["Simulation (this page)"]
    T1["/cmd_vel, /setup, /knees"] --> N1["e6_sim_node: firmware maths and guards, compiled for the PC"]
    N1 --> G1["Gazebo robot"]
    G1 --> N1
    N1 --> O1["/odom, /imu/data, /range/*, /robot/note"]
  end
  subgraph REAL["Real robot (not built yet)"]
    T2["/cmd_vel"] --> B2["salbotics_robot_bridge (Python)"]
    B2 -->|"Wi-Fi WebSocket"| E2["ESP32-S3 brain: the same firmware"]
    E2 -->|"UART link"| D2["drive board: motors, servos, knees"]
    E2 -->|"telemetry"| B2
    B2 --> O2["/odom, /imu/data, /range/*, /robot/note, /battery_state"]
  end
```

## 2. What `ros2 launch` starts, in order

Command: `ros2 launch salbotics_explorer_sim sim.launch.py world:=flat` (file `launch/sim.launch.py`).

```mermaid
sequenceDiagram
  autonumber
  actor You
  participant L as ros2 launch
  participant G as gz sim
  participant B as ros_gz_bridge
  participant R as robot_state_publisher
  participant N as e6_sim_node
  You->>L: ros2 launch ... world:=flat
  L->>L: set GPU, SHM and plugin path
  L->>G: start with worlds/flat.sdf
  G->>G: world systems: Physics 1 ms, Sensors, IMU
  L->>B: start, 30 topic pairs (2 for the CP-13 camera)
  L->>R: start with the URDF
  L->>N: start in Flat, level unknown
  Note over L: 3 s timer
  L->>G: spawn explorer6 (ros_gz_sim create)
  G->>G: robot systems: 12 controllers, bar, current, IMU, 3 lasers
  G-->>B: clock, joints, IMU, lasers, amps, pose
  B-->>N: the same, as ROS 2 messages
  N->>N: 25 still IMU samples = level
  N-->>You: /robot/note "Level learnt: tilt guard on."
```

Ready when that note appears (about 8-10 s after the launch on this PC; up to 30 s on the first start after a reboot).

Behind the short labels: the launch sets `GALLIUM_DRIVER=d3d12` (Gazebo draws on the GPU through WSLg),
`FASTDDS_BUILTIN_TRANSPORTS=SHM` and the plugin path; the world loads Physics (1 ms step), Sensors (ogre2), IMU,
UserCommands and SceneBroadcaster; the robot spawns at `x`, `y`, 0.003 m, `yaw` and brings 6 wheel speed controllers,
4 corner and 2 knee position controllers, the differential bar, wheel current, joint states, true pose, the IMU and
the 3 lasers.

## 3. Packages and processes

| Package | Executable / file | What it does | Reads | Writes |
|---|---|---|---|---|
| `salbotics_explorer_sim` (ours) | `launch/sim.launch.py` | starts everything below; arguments `gui`, `world`, `x`, `y`, `yaw` | - | - |
| `salbotics_explorer_sim` | `e6_sim_node` (C++, `src/e6_sim_node.cpp`) | the mini-brain: firmware kinematics, setups and guards, every 20 ms of sim time | `/cmd_vel`, `/setup`, `/knees`, `/joint_states`, `/e6/imu`, `/e6/laser_*/points`, `/e6/wheel_*/current` | wheel, corner and knee commands; `/odom`, `/tf`, `/imu/data`, `/range/*`, `/robot/note` |
| `salbotics_explorer_sim` | `e6_differential_bar` (Gazebo plugin) | the bar linking the two rockers: a 2000 N.m/rad spring (Design) | rocker angles | torques on the rockers and body |
| `salbotics_explorer_sim` | `e6_wheel_current` (Gazebo plugin) | wheel torque to motor amps: 1.40 N.m = 3 A (Calculated), 0.1 s filter (Assumption) | wheel joint torque | `e6/wheel_*/current` |
| `salbotics_explorer_sim` | `worlds/*.sdf`, `config/bridge.yaml` | the four test worlds; the bridge's topic list | - | - |
| `salbotics_explorer_sim` | `drive_check.py`, `guard_check.py` | the automatic tests (CP-V13, CP-V14) | everything | `sim/out/*.json` |
| `ros_gz_sim` (ROS) | `create` | spawns the robot into the running world | URDF file | - |
| `ros_gz_bridge` (ROS) | `parameter_bridge` | translates Gazebo messages to ROS 2 and back | `config/bridge.yaml` | both sides |
| `robot_state_publisher` (ROS) | `robot_state_publisher` | turns joint angles into the robot's link frames | `/joint_states`, URDF | `/tf`, `/tf_static`, `/robot_description` |
| Gazebo (`gz sim`) | world and robot systems | physics, contact, sensors, controllers | commands | sensor data, joint states, true pose |
| `teleop_twist_keyboard` (ROS) | `teleop_twist_keyboard` | drive with the keyboard | keys | `/cmd_vel` |

## 4. The data map: every topic

```mermaid
flowchart TD
  YOU["You: teleop_twist_keyboard, ros2 topic pub"] -->|"/cmd_vel, /setup, /knees"| BRAIN["e6_sim_node: the 20 ms scan (section 5)"]
  BRAIN -->|"e6/wheel_X/cmd_vel, e6/corner_X/cmd_pos, e6/knee_L and knee_R/cmd_pos"| BC["ros_gz_bridge: ROS 2 to Gazebo"]
  BC --> CTRL["Gazebo controllers: 6 wheels (speed), 4 corners and 2 knees (position)"]
  CTRL --> PHY["DART physics, 1 ms step, robot explorer6 in the world"]
  PHY --> SENS["IMU 1 kHz; 3 lasers 30 Hz, 7 x 7 rays, 25 deg"]
  PHY --> PLG["plugins: wheel current (A), differential bar"]
  PHY --> JS["joint states, true pose, clock"]
  SENS --> BS["ros_gz_bridge: Gazebo to ROS 2"]
  PLG --> BS
  JS --> BS
  BS -->|"/e6/imu, /e6/laser_X/points, /e6/wheel_X/current, /joint_states, /clock"| BRAIN
  BS -->|"/joint_states"| RSP["robot_state_publisher"]
  BS -->|"/odom/ground_truth"| OUT["You: ros2 topic echo --no-daemon, RViz"]
  RSP -->|"/tf body to every link"| OUT
  BRAIN -->|"/odom, /tf, /imu/data, /range/*, /robot/note"| OUT
```

| Topic | Type | Direction | Rate | Content |
|---|---|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | you to node | as sent; dropped after 0.5 s without a new one | `linear.x` m/s, `angular.z` rad/s |
| `/setup` | std_msgs/String | you to node | on demand | `flat`, `rough`, `slope` or `kerb` |
| `/knees` | std_msgs/Float64 | you to node | on demand | knee pot 0-1000 (500 = drive height, up = body high) |
| `/robot/note` | std_msgs/String | node to you | on events | every message the real brain would print |
| `/odom` | nav_msgs/Odometry | node to you | 50 Hz | position from the wheels and corners (`r2::measured_twist`), drifts like the real one |
| `/odom/ground_truth` | nav_msgs/Odometry | Gazebo to you | 50 Hz | the true position, to judge `/odom` |
| `/imu/data` | sensor_msgs/Imu | node to you | 1000 Hz sim time (`ros2 topic hz` shows about 280-320 per real second) | Gazebo IMU, frame `imu_link` |
| `/range/front`, `/range/front_left`, `/range/front_right` | sensor_msgs/Range | node to you | 30 Hz | each laser's nearest return in its 25 deg cone; `inf` past 1.2 m |
| `/e6/wheel_X/current` | std_msgs/Float64 | Gazebo to node (and you) | 50 Hz | motor amps per wheel (X = RL, ML, FL, RR, MR, FR) |
| `/joint_states` | sensor_msgs/JointState | Gazebo to node and RSP | per step | every joint's angle and speed |
| `/tf`, `/tf_static` | tf2 | node and RSP | - | `odom > base_link > body > links` |

## 5. One scan of the mini-brain (every 20 ms of sim time)

The same order as the real brain (`SalboticsRobot.cpp`), with the same firmware functions.

```mermaid
flowchart TD
  S(["Scan start, every 20 ms"]) --> I1{"Tilt level known?"}
  I1 -- no --> I2["Standing still and no command: learn level from the IMU (25 samples)"]
  I1 -- yes --> I3["TiltGuard: tilt angle, filtered 0.2 s (IMU through the MPU6050's 44 Hz filter)"]
  I3 --> I4{"Tilt over 30 deg?"}
  I4 -- "yes, first time" --> I5["STOP, command dropped. Note: tilted N deg: held; 20 % by hand"]
  I4 -- "held and under 27 deg" --> I6["Note: Tilt under 27 deg: full speed again"]
  I2 --> F1
  I4 -- no --> F1
  I5 --> F1
  I6 --> F1
  F1["Lasers through the floor rule: readings past 90 % of the floor line for this knee position are ignored"] --> C1{"Command fresh, under 0.5 s?"}
  C1 -- no --> C2["v = 0, w = 0"]
  C1 -- yes --> C3{"Setup has the obstacle stop (all but Kerb) and driving forward?"}
  C3 -- yes --> C4{"A laser nearer than 120 mm + 0.4 s x speed + 145 mm? (sides 70 %)"}
  C4 -- yes --> C5["STOP, command dropped. Note: obstacle N mm ahead"]
  C4 -- no --> W1
  C3 -- no --> W1
  C2 --> W1
  C5 --> W1
  W1["Twist into left and right wheel speeds; times 0.2 while the tilt hold is on"] --> L1["Speed limit: the setup's cap; 0.25 m/s in Flat over 12 deg; 0.15 m/s with knees under 400"]
  L1 --> L2["Notes once each: Knees low / Tilt N deg: select Slope / Kerb close: keep straight"]
  L2 --> K1{"Kerb setup, forward, tilt over 13.7 deg, and no touch yet (front laser under 80 mm or front wheel over 2.5 A)?"}
  K1 -- yes --> K2["Forward refused (wheels 0). Note: Forward refused ... back off"]
  K1 -- no --> H1
  K2 --> H1
  H1{"Tilt hold on?"} -- yes --> H2["Creep: at most 20 %, and only the way off the tilt (nose up: reverse only)"]
  H1 -- no --> R1
  H2 --> R1
  R1["Soft start: at most 1 m/s2 per wheel"] --> R2["Rover2.step: setup's steering rule (Slope no spin, Kerb straight), six wheel speeds, four corner angles, corner tracker"]
  R2 --> O1["Publish wheel, corner and knee commands to Gazebo; /odom and /tf from the measured wheels"]
  O1 --> E(["Scan end"])
```

Choosing a setup (`/setup`) goes through the firmware's selector:

```mermaid
flowchart TD
  A(["/setup arrives"]) --> B{"Known name?"}
  B -- no --> B1["Note: Setup X unknown"]
  B -- yes --> C{"Same as now?"}
  C -- yes --> Z["No change. Note: Setup: X."]
  C -- no --> D{"Moving? (any wheel over 0.5 rpm)"}
  D -- yes --> E{"Kerb, or a faster setup?"}
  E -- yes --> E1["Refused: stop first to pick a faster setup or Kerb"]
  E -- no --> OK["Applied. Note: Setup: X."]
  D -- no --> F{"Kerb?"}
  F -- no --> OK
  F -- yes --> G{"Corners within 2 deg of straight?"}
  G -- no --> G1["Refused: straighten the wheels first"]
  G -- yes --> H{"Tilt known and 13.7 deg or less?"}
  H -- no --> H1["Refused: the tilt is not known yet / too steep for a kerb"]
  H -- yes --> OK
```

The four setups (`rover_setups.h`): Flat 0.50 m/s, spin allowed, warns over 12 deg (Owner / Simulated); Rough
0.35 m/s, spin allowed (Calculated); Slope 0.25 m/s, arcs only (Simulated); Kerb 0.15 m/s, straight only, no
obstacle stop (Owner). Power-up: Flat.

## 6. Frames (TF)

```mermaid
flowchart TD
  OD["odom: where the robot started (from the node)"] --> BL["base_link: the robot (from the node, wheel odometry)"]
  BL --> BO["body (static, from the node)"]
  BO --> RK["rockers, bogies, knees, corners, wheels (robot_state_publisher, from /joint_states)"]
  BO --> SN["imu_link, laser_front, laser_front_left, laser_front_right"]
  WD["world (Gazebo): only in /odom/ground_truth"] -.-> BL
```

## 7. Action and reaction

What you send, what the robot does, and what it did in the automatic checks (Simulated, `guard_check.py`, 8 Dec).

| You do | Robot reaction | Where you see it | Checked result |
|---|---|---|---|
| Nothing, just launch | learns level standing still | note `Level learnt: tilt guard on.` | a few seconds of sim time after the start |
| `/cmd_vel` 0.3 m/s forward | rolls forward, soft start 1 m/s2 | `/odom`, `/odom/ground_truth`, the window | 1 m by odometry = 0.97-0.98 m true (2.5 % long) |
| Stop sending `/cmd_vel` | stops after 0.5 s | `/odom` speed 0 | - |
| `/cmd_vel` 0.6 m/s in Flat | capped at 0.50 m/s | `/odom` twist | top 0.49 m/s |
| Drive at the box in `flat` | stops; a held command creeps in and stops again | note `Stopped: obstacle N mm ahead (front sensor)` | trips at 454-462 mm on the laser, 0.28-0.29 m left at the tyre |
| `/setup kerb` while moving | refused | note `Setup kerb refused: stop first ...` | refused |
| `/setup kerb` standing, then a turn | straight only, 0.15 m/s | notes `Setup: kerb.`, `turn changed (straight only)` | 1.0 deg turned, top 0.11 m/s |
| `/knees 0` then drive | 0.15 m/s cap, floor ignored | note `Knees low: speed capped to 0.15 m/s.` | no false stops, 0.15 m/s top |
| `/setup rough`, drive over the stones | 0.35 m/s cap, no stops | `/odom` | 0.35 m/s, 3.67 m crossed |
| Flat, drive up the 14 deg ramp | warning, 0.25 m/s cap | note `Tilt 12 deg: select Slope. Speed capped to 0.25 m/s.` | 0.25 m/s on the ramp |
| `/setup slope`, ask a spin on the 20 deg ramp | turns it into the tightest arc | note `turn changed (arcs only, no spin)` | 0.19 m forward, 31 deg turned |
| Drive up the 32 deg ramp | held at 30 deg; forward does nothing; reverse creeps down | notes `tilted 30 deg: held ...`, `Tilt under 27 deg ...` | held at 31.7 deg true; creep 0.105 m/s average, downhill only; the lasers also see the steep ramp (`obstacle 359 mm`) |
| `/setup kerb`, drive at the 150 mm kerb | close note, push at the face | note `Kerb close: keep straight.`; `/e6/wheel_FL/current` | note with 0.29 m left; 3.0 A at the face; does **not** climb in Gazebo (F3) |
| Kerb on the 15 deg ramp, stand 1.5 s, forward | refused | note `Forward refused: tilt over 13.7 deg ...` | refused at 14.7 deg |

## 8. Simulated data you can expect

| Signal | Typical value |
|---|---|
| `/range/*` on open floor at drive height | `inf` (the floor is past the 1.2 m range) |
| `/range/front` at the flat world's box from the spawn point | `inf` until the box is inside 1.2 m |
| `/range/front` on the kerb top, close | about 0.38 m |
| `/imu/data` standing on the flat | linear acceleration about 0, 0, 9.8 m/s2 |
| `/e6/wheel_FL/current` pushing the kerb face | 3.0 A (the motor driver's limit) |
| Real time | the simulation runs slower than real time on this PC; `/clock` is the time that counts |

## 9. Demo, step by step

Short version below. The full Windows 11 walk-through (screen layout, every expected output, timings, a
troubleshooting table and a talk track), dry-run on this laptop on 9 Dec: `E6_DEMO_WINDOWS.md`.

Open **three** Windows Terminal tabs. In each one, first:

```bash
wsl -d Ubuntu-24.04-D -u root
export FASTDDS_BUILTIN_TRANSPORTS=SHM
source /root/e6_ws/install/setup.bash
```

Why: WSL's network setting blocks ROS 2's normal network traffic, so every terminal must use shared memory (the
launch file sets it for its own processes only). The workspace was built as root, in `/root/e6_ws`. To skip the
`export` line in future, add it once to `/etc/bash.bashrc` (line 72 already loads ROS).

Two rules for this PC:
- Add `--no-daemon` to `ros2 topic echo`, `ros2 topic list` and `ros2 node list`: the ROS 2 background daemon hangs
  in this WSL setup, and `echo` then prints nothing. Give `echo` the message type too (as below): without it, it
  sometimes stops with `Could not determine the type for the passed topic`.
- To stop: Ctrl+C in tab 1, then `pkill -9 -f "gz sim"`. A plain stop can leave Gazebo running, and the next run
  then mixes two simulations.

**Step 1. Start (tab 1).**

```bash
ros2 launch salbotics_explorer_sim sim.launch.py world:=flat
```

Expect: the Gazebo window opens, the robot drops in after 3 s. Pass: tab 1 prints `Level learnt: tilt guard on.`

**Step 2. Look at the wiring (tab 2).**

```bash
ros2 node list --no-daemon
ros2 topic list --no-daemon
ros2 topic echo --no-daemon /robot/note std_msgs/msg/String
```

Pass: nodes `/e6_sim`, `/robot_state_publisher`, `/ros_gz_bridge`; 40-odd topics including `/cmd_vel`, `/setup`,
`/robot/note`. Leave the `echo` running: this tab is now your message screen.

**Step 3. Sensors (tab 3).**

```bash
ros2 topic echo --once --no-daemon /range/front sensor_msgs/msg/Range
ros2 topic echo --once --no-daemon /imu/data sensor_msgs/msg/Imu
ros2 topic hz /imu/data
```

Pass: range `.inf` (the box is out of range), IMU z about 9.8, rate a few hundred Hz.

**Step 4. Drive and the obstacle stop (tab 3).**

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.6}}"
```

Pass: the robot drives at the box and stops; tab 2 shows `Stopped: obstacle ... mm ahead (front sensor)`, about
450-460 mm. Ctrl+C to stop sending. Then check the speed cap and the odometry:

```bash
ros2 topic echo --once --no-daemon /odom/ground_truth nav_msgs/msg/Odometry --field pose.pose.position
```

Pass: the tyre front ends 0.28-0.29 m from the box face (x = 1.6 m).

**Step 5. Keyboard driving (tab 3).** Back off first, then:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keys: `i` forward, `,` back, `j` / `l` turn, `k` stop. **Hold** the key: the robot stops about 2 s after you let go
(the 0.5 s command timeout, in slow simulated time). Pass: it turns on the spot (Flat allows a spin). After a spin,
hold `i` for 2-3 s to straighten the corner wheels, or Step 6's Kerb is refused (`straighten the wheels first`).

**Step 6. Setups (tab 3, robot standing still).**

```bash
ros2 topic pub --once /setup std_msgs/msg/String "{data: kerb}"
```

Then drive with a turn (teleop `u` or `o`). Pass: `Setup: kerb.`, then `turn changed (straight only)`; it goes
straight at about 0.15 m/s. Try `kerb` again while driving in Flat: `refused: stop first ...`. Back to Flat:
`"{data: flat}"`.

**Step 7. Knees (tab 3).**

```bash
ros2 topic pub --once /knees std_msgs/msg/Float64 "{data: 0.0}"
```

Pass: the body lowers over about 3 s and tips nose down; when you drive, tab 2 shows `Knees low: speed capped to
0.15 m/s.` and there are no obstacle stops. `"{data: 500.0}"` puts it back to drive height.

**Step 8. The other worlds.** Stop (Ctrl+C, `pkill -9 -f "gz sim"`), then start one of:

```bash
ros2 launch salbotics_explorer_sim sim.launch.py world:=rough
ros2 launch salbotics_explorer_sim sim.launch.py world:=slope y:=2.0
ros2 launch salbotics_explorer_sim sim.launch.py world:=slope y:=6.0
ros2 launch salbotics_explorer_sim sim.launch.py world:=kerb
ros2 launch salbotics_explorer_sim sim.launch.py world:=kerb y:=3.0
```

| World and lane | Do | Pass |
|---|---|---|
| `rough` | `/setup rough`, drive 0.6 m/s forward | 0.35 m/s, no stops over the stones |
| `slope` `y:=2.0` (14 deg) | stay in Flat, drive 0.4 m/s up | `Tilt 12 deg: select Slope. Speed capped to 0.25 m/s.` |
| `slope` `y:=4.0` (20 deg) | `/setup slope`, drive up, stop, ask a spin (teleop `j`) | `turn changed (arcs only, no spin)`; it arcs forward |
| `slope` `y:=6.0` (32 deg) | `/setup slope`, drive 0.3 m/s up | `tilted 30 deg: held ...` (and `obstacle ... mm` as the lasers see the ramp); forward does nothing; reverse creeps down; `Tilt under 27 deg ...` |
| `kerb` | `/setup kerb`, drive 0.3 m/s | `Kerb close: keep straight.`; it pushes at the face (3 A) but does not climb in Gazebo (F3) |
| `kerb` `y:=3.0` (15 deg ramp) | `/setup kerb`, drive up 0.5 m, stop 2 s, forward | `Forward refused: tilt over 13.7 deg ...`; reverse works |

**Step 9. The automatic tests (optional).** With a world running (`gui:=false` is faster):

```bash
ros2 run salbotics_explorer_sim drive_check.py
ros2 run salbotics_explorer_sim guard_check.py flat_box
```

`drive_check.py` needs `world:=flat` at the default spawn; each `guard_check.py` case needs its own world and lane
(the table at the top of `scripts/guard_check.py`). Pass: `"pass": true` at the end.

Not tried on this PC yet: RViz (`rviz2`, fixed frame `odom`, add RobotModel and Range displays). It should work over
the same topics.

## 10. Known limits of the simulation

- Gazebo's robot does not climb the 150 mm kerb; the MuJoCo one does (F3, open). A ramp's foot reads as the kerb
  touch (F4, open).
- Gazebo brakes much harder than MuJoCo (about 30 mm against 120 mm from 0.5 m/s): stopping distance is for the bench.
- Not simulated here: the drive board's stall and reverse trips, the battery, Wi-Fi, the e-stop relay.
