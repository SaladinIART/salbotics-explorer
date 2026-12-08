# Explorer 6: simulation against the paper sums (CP-V15, D-040)

Snapshot, 2026-12-08. Internal page: it uses checkpoint numbers. One table for the whole simulation phase (CP-V9 to
CP-V14): what the hand sums said, what each simulator showed, and whether they agree. Details live in the three
result pages:

| Short name | What it is | Page |
|---|---|---|
| Paper | hand sums and scripts: CP-R2 contact (`sim/rover2_contact.py`), sizing, `rover_setups.h` design values | `PLAN.md`, `E6_MOTION.md` |
| MuJoCo | the CAD-built robot in MuJoCo 3 (CP-V9, CP-V10) | `E6_SIM_CHECKS.md` |
| SIL | the real firmware driving the MuJoCo robot, with sensor noise (CP-V11) | `E6_SIL_CHECKS.md` |
| Gazebo | the robot in Gazebo Harmonic (DART), driven from ROS 2 by the firmware's own maths and guards (CP-V13, CP-V14) | `ROS2.md` sections 2d-2e |

Every simulator number is **Simulated**. Paper numbers carry their own label. Nothing has been built or measured:
where they disagree, the bench decides.

## 1. Side by side

| Quantity | Paper | MuJoCo | SIL | Gazebo | Verdict |
|---|---|---|---|---|---|
| Standing wheel loads, 11 terrains | CP-R2 free body (Calculated) | within 16 % of a fair share of the paper | - | - | agree |
| Bogie swing in use | stops -55 / +38 deg (Design) | -25.6 to 26.3 deg | - | - | agree: the +38 deg stop is never hit |
| Knee actuator load | 106.4 N static worst case (Calculated) | 133 N (rolling back off the kerb after an e-stop) | - | - | **differ**: 133 N is the bench S8.11 target (L16 rated 200 N, Supplier-published) |
| Kerb climb, 150 mm | a 213 mm step at grip 0.6 (Calculated, CP-R2) | climbs at grip 0.8 (6.2 s); fails at 0.5 | climbs (6.1 s) | **fails** at grip 1.0: front wheels stall at 3 A on the face | **differ**: paper optimistic; the contact model decides (F3) |
| Driving off the 150 mm kerb | 3 g rule (Design, D-033) | 9.6 to 22.6 times static | - | - | **differ**: open owner decision |
| E-stop on the 20 deg slope | gearbox drag 0.17 N.m against the slope's 0.43 N.m per wheel (Calculated) | runs away: 411 mm in 1 s, 2.1 m/s after 3 m | 548 mm (report only) | - | agree: it runs away (H10, open) |
| Powered stop down 20 deg from 0.25 m/s | must fit inside 75 mm (Calculated, gap less setback) | 68 mm | 23 mm, then holds | - | agree |
| Obstacle stop from 0.50 m/s | trips at 120 mm + 0.4 s of travel = 320 mm at the tyre (Design) | - | trips at 319 mm, 200 mm left at the tyre | trips at 317 mm, 0.28-0.29 m left | trip agrees; **stopping distance differs** (120 mm vs 25-35 mm): bench measures it (F7) |
| Floor seen by the lasers, knees 0 | 0.57 m line (Simulated, CP-V11b) | - | 0.541 m | 0.49-0.53 m standing, 0.449 m driving fast | **differed**: fixed (F5): line 0.45 m, 0.15 m/s under knees 400 |
| Floor seen by the lasers, knees 500 / 1000 | 1.07 / 1.57 m lines | - | 1.285 m / out of range | out of range (1.2 m) at both | agree |
| Laser on a 150 mm kerb top | warning at 450 mm (Simulated, CP-V11b) | - | nearest 405 mm | nearest 380 mm; "Kerb close" with 0.29 m left at the tyre | agree |
| Kerb touch current | over 2.5 A (Simulated, CP-V11b) | - | 3.0 A at the face | 3.0 A at the face; **2.8 A at a 15 deg ramp's foot** | agree at the kerb; the ramp foot is a false touch (F4, open) |
| Speed caps (Flat / Rough / Slope / Kerb) | 0.50 / 0.35 / 0.25 / 0.15 m/s (Owner / Calculated / Simulated / Owner) | - | all held | all held (top 0.49 / 0.35 / 0.25 / 0.15) | agree |
| Flat tilt warning, 12 deg | Simulated (CP-V11b) | - | 10 deg no warning, 14 deg warns | 10 deg no warning, 14 deg warns | agree |
| Tilt hold, 30 deg on / 27 off | Owner (D-045) | - | IMU forced to 32 deg: held, 20 % creep | a real 32 deg ramp: held at 30 deg (true 31.7), creep 0.105 m/s downhill only | agree |
| Kerb gate, 13.7 deg | Calculated (CP-R2) | - | refused Kerb at 15 deg | refused forward at 14.7 deg on a 15 deg ramp (after standing, F4) | agree |
| Odometry, 1 m | hardware test limit 30 mm (Design) | - | - | 25-29 mm (reads 2.5 % long: the contact sinks the wheel) | agree, near the limit; calibrate the wheel size on the robot |
| Turn rates, 0.5 rad/s asked | Design | - | - | spin 0.48-0.49, arc 0.45-0.46 rad/s | agree |
| Knees up from drive height | 3.1 s (half the 6.25 s stroke, Supplier-published) | - | - | 3.1-3.2 s | agree |

## 2. Open for the owner

| # | What | Where it came from | Decision needed |
|---|---|---|---|
| H10 | After an e-stop on 20 deg the coasting robot runs away; the proposed dynamic brake turns it into a 0.1 m/s creep, not a stop | MuJoCo CP-V10, SIL CP-V11b | what holds the robot on a slope with motor power cut (new D-number) |
| Kerb drop | Driving down a 150 mm kerb loads a wheel 9.6-22.6 times static against the 3 g rule | MuJoCo CP-V10 | how Kerb goes down (slower, reverse, or a new rule) |
| F3 | Gazebo's robot does not climb the 150 mm kerb; MuJoCo's does. Likely cause, not proven: 1.40 N.m / 0.065 m = 21.5 N of lift per front wheel (Calculated) against its load | Gazebo CP-V14 | none now: bench S8 decides; then which simulator to trust for kerbs |
| F4 | A 15 deg ramp's foot reads as the kerb touch, so the Kerb gate stays disarmed until the robot stands still 1 s | Gazebo CP-V14 | whether the touch needs the front laser too, or a time window |
| F5b | 3 false floor stops at knees 1000, once, right after moving the knees from 0; never at 1000 alone | Gazebo CP-V14 | none: logged |

## 3. What the simulators cannot say

- Real tyres, real gravel and real kerb edges: the contact model sets the bump loads and the kerb climb. MuJoCo and
  Gazebo already disagree on the climb.
- Motor heating, gearbox drag and wear, bearing play, cable weight: all need parts to measure.
- The drive board's RP2040 layer and its stall and reverse trips in Gazebo; the battery in both.
- Stopping distance: MuJoCo's PI loops and Gazebo's stiff speed control brake differently (120 mm vs about 30 mm).
