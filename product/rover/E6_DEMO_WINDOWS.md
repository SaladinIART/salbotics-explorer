# Explorer 6 simulation demo on a Windows 11 laptop: step by step

**This guide needs the Gazebo setup on drive D:, which failed on 2026-12-16.** Without it, use the MuJoCo demo:
`.venv\Scripts\python sim\sil\demo.py` (keys shown in the window; see `sim/sil/README.md`).

Snapshot 2026-12-09. Internal page. Every command and expected output below was run on this laptop on 9 Dec 2026
(dry run with the Gazebo window open), unless it says **not checked**. Robot numbers are **Simulated** (Gazebo
Harmonic). The overview of what each part is and why: `E6_ROS2_FLOW.md`.

Time: about 40 minutes for everything, 15 minutes for the flat-floor part alone (parts 3 to 10).

The idea in one line: your terminal is the HMI, Gazebo is the machine, and `e6_sim_node` is the PLC running the
real robot's program. Every step is "force one input, watch the expected output".

## 0. Before you start (2 minutes, every time)

| Check | How | You should see |
|---|---|---|
| The SSD is in | File Explorer | drive **D: (RoboAQI)**. The simulation's Linux disk lives at `D:\WSL\Ubuntu-24.04\ext4.vhdx` (9.1 GB); without D: nothing below starts |
| The right Linux is installed | Start menu, type `PowerShell`, Enter, then `wsl -l -v` | a line `Ubuntu-24.04-D   Stopped (or Running)   2` |
| Charger plugged in | - | on battery Windows slows the processor, and Gazebo gets slower still |
| Power mode | Settings > System > Power & battery > Power mode | **Best performance** |
| Heavy apps closed | - | close video, games and big browser tabs: Gazebo needs the 4 cores WSL is given (`%USERPROFILE%\.wslconfig`: 16 GB, 4 processors) |

Watch out: your **default** WSL Linux is `Ubuntu-22.04-D` (the star in `wsl -l -v`). A plain `wsl` opens that one,
which has no Explorer 6 simulation. Always type `wsl -d Ubuntu-24.04-D`.

How fast things look: with the Gazebo window open, the simulation runs at about **25 % of real time** (Gazebo shows
this at the bottom right as "Real Time Factor", 22-25 % on this laptop). One simulated second takes about four real
seconds. Every time below is a real (wall-clock) time, as you will see it.

## 1. One-time setup (5 minutes, do it once, never again)

### 1a. Make every Ubuntu terminal ready by itself

Without this you must type two lines in every new terminal (part 2, step 4). Open Terminal, then:

```bash
wsl -d Ubuntu-24.04-D --cd ~
```

The prompt changes to something ending in `:~#` (you are `root`, the Linux administrator, in your home folder
`/root`). Paste this one line and press Enter:

```bash
echo 'export FASTDDS_BUILTIN_TRANSPORTS=SHM' >> /root/.bashrc && echo 'source /root/e6_ws/install/setup.bash' >> /root/.bashrc
```

Close that terminal. Why these two lines:
- `FASTDDS_BUILTIN_TRANSPORTS=SHM`: ROS 2 programs find each other over the network by default. WSL's network mode
  on this laptop (mirrored, with the firewall on) blocks that traffic, so programs in two terminals never see each
  other. SHM makes them talk through shared memory instead. Like two PLCs on the same backplane instead of over
  Ethernet.
- `source .../setup.bash`: tells this terminal where the Explorer 6 package is (the workspace `/root/e6_ws`).

Undo (if ever needed): `nano /root/.bashrc`, delete the two last lines, Ctrl+O, Enter, Ctrl+X.

### 1b. A Terminal profile that opens straight into the simulation's Linux (optional)

Windows Terminal has no ready-made entry for `Ubuntu-24.04-D` on this laptop. To add one:
1. Open Terminal, press **Ctrl+,** (Settings).
2. Left column, bottom: **+ Add a new profile** > **+ New empty profile**.
3. Name: `E6 sim`. Command line: `wsl.exe -d Ubuntu-24.04-D --cd ~`. Leave the rest.
4. **Save** (bottom right).

Now the small **˅** next to the tabs shows **E6 sim**. Not checked in the dry run (it changes Terminal's settings,
so it is yours to do); the command line itself is the one used in part 2.

## 2. Lay out the screen (3 minutes)

You need four terminal panes and the Gazebo window side by side. Names used in this guide:

| Pane | Where | Job |
|---|---|---|
| **SIM** | top left | runs the simulation; also prints every robot note |
| **NOTES** | top right | shows only the robot's notes (its messages to the operator) |
| **DRIVE** | bottom left | keyboard driving |
| **CMD** | bottom right | one-off commands: setups, knees, sensor readings |

1. Start menu, type `Terminal`, Enter (or the **E6 sim** profile from 1b).
2. If it opened PowerShell, type `wsl -d Ubuntu-24.04-D --cd ~` and Enter.
3. Check the setup: `echo $FASTDDS_BUILTIN_TRANSPORTS` must print `SHM`.
4. If it printed an empty line (you skipped 1a), type these in **every** pane you open:

   ```bash
   export FASTDDS_BUILTIN_TRANSPORTS=SHM
   source /root/e6_ws/install/setup.bash
   ```

5. Make the four panes (Windows Terminal keys):
   - **Alt+Shift+D** splits the current pane in two (a copy of the same profile). Do it once: you get SIM (left)
     and NOTES (right).
   - Click the left pane, **Alt+Shift+D** again: DRIVE appears below SIM.
   - Click the top-right pane, **Alt+Shift+D** again: CMD appears below NOTES.
   - Move between panes with **Alt+arrow keys** or a mouse click. Close a pane with **Ctrl+Shift+W**.
   - If a new pane opens PowerShell (the plain PowerShell tab was copied), type `wsl -d Ubuntu-24.04-D --cd ~` in it.
6. Later, when the Gazebo window appears: click it and press **Win+Left** (left half of the screen), then click the
   Terminal and press **Win+Right** (right half).

## 3. Start the simulation (SIM pane, 1 minute)

```bash
ros2 launch salbotics_explorer_sim sim.launch.py world:=flat
```

What happens, in order (about 8-10 s; the first start after a reboot can take 30 s or more):
1. The SIM pane fills with `[INFO]` lines: four processes start (`gz`, `parameter_bridge`, `robot_state_publisher`,
   `e6_sim_node`), then many `Creating GZ->ROS Bridge` / `Creating ROS->GZ Bridge` lines (30 topic links).
2. The **Gazebo Sim** window opens: a grey floor with a grid, a brown box, and the robot in front of it. Its title
   bar may say `[WARN:COPY MODE] Gazebo Sim (Ubuntu-24.04-D)`: that is how Windows shows Linux windows; ignore it.
3. The robot drops in 3 s after the start.
4. **Ready** when the SIM pane prints:

   ```text
   [e6_sim_node-4] [INFO] [...] [e6_sim]: Level learnt: tilt guard on.
   ```

Normal, not errors: `[kdl_parser]: The root link body has an inertia ...` and `QStandardPaths: wrong permissions on
runtime directory`.

What it proves: one command brings up the machine (Gazebo), the fieldbus (bridge) and the PLC (`e6_sim_node`), and
the PLC learns "level" standing still before it trusts its tilt guard, as the real brain does at power-up.

### Moving around in the Gazebo window

| Do | Mouse | Laptop touchpad |
|---|---|---|
| Move the view sideways | left button drag | one-finger click-and-drag |
| Rotate the view | middle button drag | **Shift** + click-and-drag |
| Zoom | scroll wheel (or right button drag) | two-finger scroll |
| Jump to the robot | right-click **explorer6** in the Entity Tree (right side) > **Move to** | same |

- Bottom left: the orange **pause / play** button. Pausing freezes the world, and the robot's brain waits with it.
- Bottom right: the Real Time Factor (about 25 %).
- Do **not** use the round-arrow **reset** button (bottom left) or the move / rotate tools (top toolbar) on the
  robot: they teleport the robot without telling the brain, so its odometry and level go wrong. To start again,
  restart (part 12).
- **Follow** (same right-click menu) keeps the camera on the robot: not checked in the dry run.

## 4. The notes screen (NOTES pane)

```bash
ros2 topic echo --no-daemon /robot/note std_msgs/msg/String
```

Nothing prints yet: it shows notes from now on, and "Level learnt" was before (it is in the SIM pane). Each note
looks like this, with `---` after it:

```text
data: 'Setup: kerb.'
---
```

Two rules for this laptop, for every `ros2 topic echo` and `ros2 topic list`:
- add **`--no-daemon`**: ROS 2's helper background program hangs in this WSL setup, and `echo` then prints nothing;
- give the **message type** (here `std_msgs/msg/String`): without it, `echo` sometimes stops at once with `Could not
  determine the type for the passed topic`.

Leave this running for the whole demo.

## 5. Look at the wiring (CMD pane)

```bash
ros2 node list --no-daemon
```

Expect `/e6_sim`, `/robot_state_publisher`, `/ros_gz_bridge`. If you see fewer, run it again: the first look
sometimes comes back before every program has answered.

```bash
ros2 topic list --no-daemon
```

Expect about 42 names, among them `/cmd_vel`, `/setup`, `/knees`, `/robot/note`, `/odom`, `/odom/ground_truth`,
`/imu/data`, `/range/front`, `/e6/wheel_FL/current`, `/joint_states`, `/clock`, `/tf`. (If you see only
`/parameter_events` and `/rosout`, this pane is missing the SHM line: part 2, step 4.)

```bash
ros2 topic info --no-daemon /cmd_vel
```

Expect `Type: geometry_msgs/msg/Twist`, `Publisher count: 0`, `Subscription count: 1` (the brain listens; nobody
is driving yet).

Optional, a live picture of the wiring:

```bash
ros2 run rqt_graph rqt_graph
```

The window opens small and **empty**. Maximise it, pick **Nodes/Topics (all)** in the first drop-down, untick
**Dead sinks** and **Leaf topics**, then press the blue **refresh** button (top left). Close the window to get the
prompt back. (The empty start was seen in the dry run; the filled graph after refresh was not checked.)

What it proves: the program blocks and the signals between them, the same as the flowcharts in `E6_ROS2_FLOW.md`.

## 6. The sensors (CMD pane)

```bash
ros2 topic echo --once --no-daemon /range/front sensor_msgs/msg/Range --field range
```

Expect `inf`: the front laser sees nothing within its 1.2 m range (the box is about 1.4 m away).

```bash
ros2 topic echo --once --no-daemon /imu/data sensor_msgs/msg/Imu --field linear_acceleration
```

Expect about `x: -0.05`, `y: 0.0`, `z: 9.80`: gravity, straight down, standing level.

```bash
ros2 topic hz /imu/data
```

Expect `average rate:` about 280. That is per **real** second; in simulated time it is 1000 Hz (the slow-down
again). Press **Ctrl+C** to stop it.

## 7. Drive at the box: the obstacle stop (CMD pane)

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.6}}"
```

This sends "drive forward at 0.6 m/s" ten times a second. Watch Gazebo and NOTES:
- The robot rolls towards the box. It never goes past 0.50 m/s: the Flat setup's cap.
- After about 13 s NOTES shows `data: 'Stopped: obstacle 454 mm ahead (front sensor)'` and the robot stops.
- **Press Ctrl+C in CMD now.**

If you leave it sending: every new message is a new drive command, so the robot creeps in, stops, creeps, stops,
until the laser reads about 264 mm, and NOTES fills with `Stopped:` lines. That is by design: the stop drops the
command, and only a new command can move it again. On a PLC: a stop that needs a fresh start push, not a stop that
lets go by itself.

Where did it stop?

```bash
ros2 topic echo --once --no-daemon /odom/ground_truth nav_msgs/msg/Odometry --field pose.pose.position
```

Expect `x:` about 1.06 (metres, the robot's centre; the box face is at 1.6 m, so the tyres stop about 0.28 m short).
`/odom/ground_truth` is Gazebo's true position. Compare the robot's own estimate from its wheels:

```bash
ros2 topic echo --once --no-daemon /odom nav_msgs/msg/Odometry --field pose.pose.position
```

It reads a little further than the truth (about 2.5 % over a clean 1 m run, more after stop-start creeping): the
wheels sink a little into the simulated floor, so each turn rolls less than the drawn wheel size.

## 8. Keyboard driving (DRIVE pane)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

It prints a key map and `currently: speed 0.50 turn 1.00`. **Click inside the DRIVE pane** so your keys go to it.

| Key | Robot |
|---|---|
| `i` | forward |
| `,` (comma) | backward |
| `j` / `l` | spin left / right on the spot |
| `u` / `o` | forward arc left / right |
| `m` / `.` | backward arc |
| `k` (or any other key) | stop |
| `z` / `q` | all speeds 10 % slower / faster |
| Ctrl+C | quit |

**Hold** the key down. Each key press is one command, and the brain drops a command after 0.5 s of simulated time,
so the robot stops about 2 real seconds after you let go. That is the dead-man timer: if the laptop or Wi-Fi dies,
the robot stops by itself.

Do this now (it sets up the next part):
1. Hold `,` about 12 s: the robot backs away about 1.5 m from the box.
2. Hold `j` about 8 s: it spins on the spot about 120 deg (Flat allows a spin).
3. Hold `i` about 3 s: short straight run. This **straightens the corner wheels**; part 9 needs it.
4. Press `k`.

Leave teleop running in DRIVE.

## 9. The four setups (CMD and DRIVE panes)

A setup is the robot's surface mode: Flat (start-up), Rough, Slope, Kerb. Each has a speed cap and a steering rule.
Type the commands in CMD; drive in DRIVE.

**9a. Pick Kerb, standing still.**

```bash
ros2 topic pub --once /setup std_msgs/msg/String "{data: kerb}"
```

NOTES: `Setup: kerb.` If instead you get `Setup kerb refused: straighten the wheels first.`, the corner wheels are
still turned from the spin: in DRIVE hold `i` for 2-3 s, press `k`, and send the command again. (Seen in the dry run:
right after a spin, Kerb is refused.)

**9b. Ask Kerb for a turn.** In DRIVE hold `u` (forward arc left). NOTES: `Setup kerb: turn changed (straight
only).` The robot goes straight instead, at most 0.15 m/s. Press `k`. Kerb mode climbs straight at the kerb or not
at all.

**9c. Back to Flat.**

```bash
ros2 topic pub --once /setup std_msgs/msg/String "{data: flat}"
```

NOTES: `Setup: flat.`

**9d. Try Kerb while driving.** This one line drives forward for 10 s and asks for Kerb after 5 s:

```bash
timeout 10 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}" > /dev/null & sleep 5; ros2 topic pub --once /setup std_msgs/msg/String "{data: kerb}" > /dev/null
```

NOTES: `Setup kerb refused: stop first to pick a faster setup or Kerb.` The setup stays Flat. (A slower setup, for
example Flat to Slope, is allowed while moving: slowing down is always safe.) Check the robot has a clear 1 m ahead
before you run it; turn it with `j` in DRIVE if not.

**9e. A wrong name.**

```bash
ros2 topic pub --once /setup std_msgs/msg/String "{data: banana}"
```

NOTES: `Setup 'banana' unknown: flat, rough, slope or kerb.` (the echo prints the quotes doubled: `''banana''`).

What it proves: the setup gate is interlocked like a mode selector on a machine: only from standstill to a faster or
riskier mode, and only with the preconditions met (wheels straight, tilt known and under 13.7 deg).

## 10. The knees (CMD and DRIVE panes)

The two knee actuators raise and lower the body. The command is the knee position on the potentiometer's scale:
0 = lowest, 500 = normal drive height, 1000 = highest.

```bash
ros2 topic pub --once /knees std_msgs/msg/Float64 "{data: 0.0}"
```

The body sinks over about 12 s (3 s simulated: the actuator's real speed). When it passes 400, NOTES shows
`Knees low: speed capped to 0.15 m/s.` In DRIVE hold `i`: the robot crawls at 0.15 m/s and does **not** stop for
the floor, although low down the front laser sees the floor ahead (the floor rule ignores it).

```bash
ros2 topic pub --once /knees std_msgs/msg/Float64 "{data: 1000.0}"
```

Body fully up (most ground clearance). Then back to drive height:

```bash
ros2 topic pub --once /knees std_msgs/msg/Float64 "{data: 500.0}"
```

## 11. RViz: the robot's own view (optional, 5 minutes)

RViz shows what the robot's brain believes (its odometry, its laser readings), not Gazebo's truth. Open a new pane
(click CMD, **Alt+Shift+D**) and:

```bash
rviz2 -d $(ros2 pkg prefix salbotics_explorer_sim)/share/salbotics_explorer_sim/config/e6_demo.rviz --ros-args -p use_sim_time:=true
```

The RViz window opens with a preset (in the repo: `ros2/salbotics_explorer_sim/config/e6_demo.rviz`):
- the robot model, seen from behind, following the robot;
- **Laser front / front left / front right**: a coloured cone appears only when something is inside 1.2 m (drive
  at the box to see them);
- **Wheel odometry**: red arrows trail where the robot thinks it has been.

Bottom left of RViz: `Global Status: Ok` and `RViz is ready.` (seen in the dry run). Mouse: left drag rotates,
**Shift** + left drag moves, scroll zooms. Close the window to get the prompt back.

`use_sim_time:=true` matters: the robot's messages carry simulated time, and RViz must use the same clock.

## 12. The other worlds (about 4 minutes each)

To change world, stop and start again:
1. In SIM press **Ctrl+C** and wait for the prompt.
2. Then, in SIM: `pkill -9 -f "gz sim"` (a plain Ctrl+C sometimes leaves Gazebo running, and the next start then
   runs two worlds at once).
3. Start the next world (commands in the table). Teleop (DRIVE) and the notes echo (NOTES) should keep working
   across a restart (not checked); if NOTES stays silent or the keys do nothing, Ctrl+C them and run the part 4 and
   part 8 commands again.

`y:=` puts the robot in a different lane of the same world.

| World | Start (SIM) | Do | Expect (NOTES and Gazebo) |
|---|---|---|---|
| Rough: 225 stones | `ros2 launch salbotics_explorer_sim sim.launch.py world:=rough` | CMD: setup `rough`; DRIVE: hold `i` (about a minute to cross) | at most 0.35 m/s over the stones, no false stops (3.67 m crossed in the automatic check) |
| Slope, 10 deg lane | `ros2 launch salbotics_explorer_sim sim.launch.py world:=slope` | stay in Flat, hold `i` (the ramp starts 0.8 m ahead) | no note: 10 deg is fine for Flat |
| Slope, 14 deg lane | `... world:=slope y:=2.0` | stay in Flat, hold `i` onto the ramp (about 15 s) | `Tilt 12 deg: select Slope. Speed capped to 0.25 m/s.` and it slows |
| Slope, 20 deg lane | `... world:=slope y:=4.0` | setup `slope`; hold `i` until the whole robot is on the ramp (about 20 s), `k`; then hold `j` | `Setup slope: turn changed (arcs only, no spin).`: it arcs forward instead of spinning (no spin on a slope) |
| Slope, 32 deg lane | `... world:=slope y:=6.0` | setup `slope`; hold `i` (about 15 s to the ramp) | `Stopped: tilted 30 deg: held; drive it off by hand (rc / pad) at up to 20 %`; `i` does nothing; hold `,`: it creeps back down at about 0.1 m/s; `Tilt under 27 deg: full speed again.` You may also see `Stopped: obstacle ... mm` as the lasers see the steep ramp |
| Kerb, 150 mm | `... world:=kerb` | setup `kerb`; hold `i` (Kerb crawls at 0.15 m/s: about 30 s to the kerb) | `Kerb close: keep straight.`; it pushes at the kerb face but does **not** climb in Gazebo (open finding F3; it does climb in MuJoCo) |
| Kerb, 15 deg ramp | `... world:=kerb y:=3.0` | setup `kerb`; hold `i` until the front wheels are about 0.5 m up the ramp (about 40 s); `k`; wait 6 s; hold `i` | `Forward refused: tilt over 13.7 deg before the front wheels touch the kerb; back off.`; `,` still works |

The setup command is the part 9a one with the name changed, for example `ros2 topic pub --once /setup
std_msgs/msg/String "{data: slope}"`. Pick it standing still.

At the kerb face, watch the front wheel's motor current (CMD):

```bash
ros2 topic echo --no-daemon /e6/wheel_FL/current std_msgs/msg/Float64 --field data
```

Expect it to rise to about 3.0 (amps: the motor driver's limit) while pushing. Ctrl+C to stop.

The worlds' numbers were checked by the automatic test (`guard_check.py`, 8 Dec, 9 of 9 cases pass); the keyboard
way of doing them was not run in the dry run.

## 13. The automatic tests (optional)

With a world running (start it with `gui:=false` to skip the window and run faster):

```bash
ros2 run salbotics_explorer_sim drive_check.py
```

Needs `world:=flat` at the default spot. Ends with `"pass": true`. Each `guard_check.py` case needs its own world and
lane: see the table at the top of `ros2/salbotics_explorer_sim/scripts/guard_check.py`.

## 14. Stop everything

1. Ctrl+C in every pane (DRIVE: Ctrl+C quits teleop).
2. In any pane: `pkill -9 -f "gz sim"`.
3. Optional, to give the memory back to Windows: in PowerShell `wsl --shutdown`. This stops **every** WSL Linux,
   including `Ubuntu-22.04-D`.

## 15. When something goes wrong

| You see | Why | Do |
|---|---|---|
| `wsl` opens a Linux without `ros2` (`command not found`) | it opened the default `Ubuntu-22.04-D` | `exit`, then `wsl -d Ubuntu-24.04-D --cd ~` |
| `There is no distribution with the supplied name` or a path error | D: (the RoboAQI SSD) is missing | connect the SSD, check D: in File Explorer |
| `ros2 topic list` shows only `/parameter_events` and `/rosout` | this pane has no SHM line | part 2, step 4 (or do 1a once) |
| `ros2 topic echo` prints nothing for a long time | missing `--no-daemon` | add it |
| `Could not determine the type for the passed topic` | type not given | add the type, e.g. `std_msgs/msg/String` |
| `Package 'salbotics_explorer_sim' not found` | workspace not sourced | `source /root/e6_ws/install/setup.bash` |
| The robot does not move with the keys | keys go to another pane or window | click inside DRIVE first |
| The robot moves for a moment, then stops | you tapped instead of held, or an obstacle stop | hold the key; read NOTES |
| The robot will not go forward any more at the box | obstacle stop (laser under about 0.3-0.45 m) | back off with `,` |
| Very slow, Real Time Factor under 15 % | battery, power mode, other heavy apps | part 0 |
| Two robots, or strange jumps after a restart | an old Gazebo still running | Ctrl+C, `pkill -9 -f "gz sim"`, start again |
| After a crash, programs cannot see each other even with SHM | stale shared-memory files | stop everything, then `rm -f /dev/shm/fastrtps_*`, start again |
| The Gazebo window is black or does not open | the graphics setting is missing | the launch sets `GALLIUM_DRIVER=d3d12` itself; start with the launch command, not `gz sim` alone |

## 16. Talk track: what each part proves

| Part | Claim | PLC picture |
|---|---|---|
| 3 | one command starts machine, fieldbus and controller; it learns level before trusting the tilt guard | power-up with a self-check before "ready" |
| 5 | the robot is plain ROS 2: any ROS tool can see it | an open fieldbus anyone's HMI can read |
| 7 | the laser stop trips at a speed-dependent distance and needs a new command to move again | a light curtain with a reset push |
| 8 | the drive command dies 0.5 s after the last message | a dead-man jog button |
| 9 | setups are interlocked by speed, standstill, wheel angle and tilt | a mode selector with permissives |
| 10 | low knees cap the speed and mute the floor reading | a reduced-speed mode when a guard is open |
| 12 | tilt hold, slope warning, no-spin on slopes, kerb gate | process interlocks on the real hazards |
| 11 | the brain's view (odometry, lasers) against Gazebo's truth | the PLC's image table against the field |

Not shown here (the simulation does not model them): the battery, Wi-Fi, the e-stop relay, the drive board's own
stall and reverse trips. Open findings: F3 (Gazebo does not climb the kerb), F4 (a ramp's foot reads as the kerb
touch). See `E6_SIM_SUMMARY.md`.
