# Decision log: Explorer 6 and Gecko

Each entry: Question / Evidence / Alternatives / Trade-off / Falsifier / Reopen condition.

Numbers are shared with another repository: entries keep their original D-number, and a new decision takes the next free number (next: **D-051**). Decisions that do not concern Explorer 6 or Gecko are kept elsewhere, so gaps in the sequence are expected.

## D-022 (2026-11-09): Rover body redesign: two-deck sandwich on M3 hardware (owner, grill)
- **Context:** owner asked for a body built to common hardware: the Shopee 800-piece stainless hex bolt, nut, spring
  washer and flat washer set (M3-M6, RM 38.01, 9 Nov) and M3 brass male-female hex standoffs (3-100 mm, RM 0.35-2.44
  each, 9 Nov). Laser-cut 2 mm sheet, few bends, joined by hex nuts and standoffs; motor mounts a separate part.
- **Decisions:**
  1. **Structure:** a flat 2 mm bottom plate and a flat 2 mm top deck joined by M3 brass standoff columns and hex nuts.
     Bends only where they help (front and rear bumper flanges for stiffness and the pack grid). Replaces the CP-2 bent
     tray with inward lips.
  2. **Fasteners:** M3 everywhere (hex bolts, nuts, spring and flat washers from the set; M3 brass standoffs). One
     5.5 mm spanner. The 20 mm M3 pack grid stays.
  3. **Motor mount:** our own laser-cut 2 mm L-bracket with one 90° bend, used 4 times: foot bolted to the bottom
     plate with M3, upright holding the motor face (M3 slots + boss hole, as CP-4). The leg pack can later use the same
     foot holes.
- **Unchanged:** wheelbase 150 mm, track 200 mm, 65 mm wheels, JGA25-370 motors, electronics and power path (CP-4),
  2 mm mild steel (D-021).
- **Impact:** CP-2 and CP-3 outputs are superseded by redesign checkpoints CP-R1..CP-R3 in `product/rover/PLAN.md`.
  Steel quotes must not go out on the old tray drawings.
- **Reopen if:** the standoff-and-plate body is too flexible in CP-9 tests, or the steel shop prices the brackets badly.

## D-024 (2026-11-13): Forklift pack steers with a twin-motor rear bogie (owner, grill)
- **Context:** the base turns by skidding all 4 wheels. With the forklift and a load, skid turns scrub, load the
  motors hardest (the point turn is the sizing worst case) and make odometry poor. Steered rear wheels in today's
  position hit the body after about 11 deg (5 mm gap to the plate edge, Calculated), so they must move.
- **Decisions:**
  1. **Rear conversion, not a second body:** the bottom plate and deck stay the same for every kit. The forklift pack
     moves both rear motors and wheels onto a steered **bogie** behind the body (owner's choice over one steered
     wheel), so the robot keeps 4-wheel drive and uses every motor.
  2. **Mounting:** a bent 2 mm steel arm on the rear flange's pack grid (clear of the power switch) carries a
     **lazy-susan ring bearing** (75-100 mm); the bogie plate hangs under it and takes the 2 rear motor brackets
     moved from the bottom plate. Motor cables pass through the bearing's centre with a slack loop.
  3. **Steering:** an MG996R-class metal-gear servo (about 10 kg.cm) sets and holds the bogie angle, **+/-90 deg**
     (pivot turns about the front axle's centre). While the angle changes, the firmware runs the 2 rear motors in
     opposite directions so the wheels roll the bogie round; the servo hardly works and nothing scrubs.
  4. **Servo control:** no ESP32 pin is free, so a PCA9685 I2C servo board (0x40) in the forklift pack plugs into the
     carrier's spare I2C plug J14.
  5. **Servo power:** a second LM2596 module set to 6.0 V, in the forklift pack on the bogie arm (it does not fit on
     the carrier: 43.5 x 21.5 mm needed, about 16 x 17 mm free). Carrier rev 1 gets a fused battery output for it:
     F3 (1.1 A hold PTC, the same part as F2) and J19 (2-pin screw terminal).
  6. **Product:** steering is part of the forklift pack (servo, PCA9685, 6 V module, bogie steel, bearing, longer
     rear motor cables).
  7. **Timing:** all of it now, before the first build (CP-9).
- **Impact:** checkpoints CP-S1..CP-S5 in `product/rover/PLAN.md`. The robot gets about 220 mm longer with the
  forklift (wheelbase about 300 mm, Calculated in CP-S2). The leftover rear motor channels are not freed.
- **Reopen if:** CP-S2 shows the bogie cannot swing +/-90 deg clear of the body and mast, or CP-S3 shows the robot
  tips with the raised rated load in a turn, or the forklift turns out too long to use.
- **Amendment (2026-11-13, CP-S5, owner):** with the steering parts (servo, PCA9685, 6 V module, bearing, arm and
  bogie steel, hardware, cables) the forklift pack's parts cost about RM 190.10 a kit at 50 kits (estimate). The
  full forklift chapter is written in the pack's build CP; the steering lessons are in `FORKLIFT.md`'s outline.

## D-025 (2026-11-14): Separate control and motor batteries on every robot (owner, grill)
- **Context:** one 2S 18650 pack feeds the motors and, through the 5.2 V regulator, the ESP32. A stall pulls the
  pack down through its own resistance (about 0.14 ohm, Assumption) and the controllers' supply with it, and the
  motor PWM puts noise on the logic. CP-B1 (`sim/power_split.py`, Calculated): with 4 drive motors stalled (8 A) the
  ESP32 resets once the resting pack is below **6.83 V**, above the 6.4 V cut-off and at the 6.8 V warning; with the
  forklift's servo and lift also stalled (10.2 A) below **7.14 V**: the lowest 22 % and 37 % of the pack's voltage
  range. In a machine this is why the PLC has its own 24 V control supply.
- **Decisions:**
  1. **Every robot, every tier**, gets two packs (one carrier and one wiring scheme to make and teach).
  2. **Identical packs:** the second pack is the same 2S 18650 pack (cells, holder, 15 A BMS), so packs swap and one
     charger serves both. Students buy 4 cells instead of 2.
  3. **Motor pack** (today's pack, 10 A fuse): both MDD3As, the forklift's 6 V servo module (J19) and the pack
     header's VBAT (lift). **Control pack:** the 5.2 V regulator (ESP32, encoders, sensors, buzzer, servo-board logic,
     pack header 5 V / 3.3 V) through a 1.1 A PTC on the carrier (1.9x the controllers' peak, Calculated). One common
     ground, joined at a single point on the carrier.
  4. **Two switches** on the rear flange, control and motor: with the motor switch off the robot stays on (program,
     test, dashboard) and refuses to move.
  5. **Measuring:** the GPIO 1 divider moves to the control pack; an **INA219** I2C power monitor on the motor bus
     reads the motor pack's volts and current (no ESP32 pin is free; GPIO 11-20 cannot be read while Wi-Fi runs).
  6. **Order:** CP-B1..CP-B5 before the lift firmware (CP-S7); until CP-B5 updates `ORDER.md`, the owner orders only
     parts the split does not change.
- **Result (CP-B1, Calculated):** with its own pack the controllers draw 0.6 A peak, the pack sags 0.08 V and the
  ESP32 would only reset below 5.73 V, 0.67 V under the cut-off: never in use. Run time per pack (lesson duty): base
  motor pack 5.8 h, control pack 12.9 h (one shared pack: 4.0 h); the motor pack always runs out first. The second
  pack adds 132 g (Assumption parts), so the line follower's point turn needs 4.65 kg·cm (was 4.42; motor about 8.3,
  1.8x).
- **Impact:** carrier PCB rev 1 (second input, split rails, INA219; not ordered yet), bottom-plate layout and a second
  switch hole, firmware battery handling, BOMs, costs of every tier, wiring manual and manual chapters 1, 2 and 5.
- **Reopen if:** the second pack does not fit the bottom plate with the steering arm and switch clearances (CP-B3), or
  the owner prefers one pack with a hold-up supply instead.
- **Amendment (2026-11-14, CP-B2, owner):** motor current is measured on a **0.01 ohm 2 W shunt on the carrier**
  (R11, standing): a standard INA219 module's 0.1 ohm resistor is rated for about 3.2 A, the motor pack draws up to
  8-10 A on a stall. The owner chose a **standard INA219 module with its 0.1 ohm resistor removed** (one desolder per
  board), standing in a 6-pin socket (U3, address 0x41 with A0 bridged), reading R11 through two Kelvin lines. Ground:
  each MDD3A joins its signal ground to its motor ground inside the board, so a strict single-point ground is not
  possible; the carrier keeps one ground plane and keeps the current paths apart (motor returns in the power block,
  the control pack's input J20 at the front-left by the regulator).
- **Amendment (2026-11-14, CP-B5, owner):** the second pack (protection board, holder, rocker switch), the INA219
  module (Cytron RM 29.00, RM 27.50 for 10 or more, 14 Nov) and the longer cable set raise every kit with
  electronics by about RM 45 at 1 kit. The one-robot prototype (2 more cells, the second pack's parts, the INA219)
  comes to about RM 1,318.94 (estimate). Students now bring 4 cells.

## D-026 (2026-11-14): Off-road pack with a pivoting front axle (owner, grill)
- **Context:** the rigid body (14 mm clearance, 65 mm wheels) stops at a door threshold or thick grass, and on uneven
  ground one wheel lifts, so skid steering loses grip. The owner wants a version for uneven ground.
- **Decisions (owner, grill on the off-road design):**
  1. **Terrain:** campus outdoors: short grass, paving, gravel, kerbs up to about 40 mm, slopes to 20 deg.
  2. **Mechanism:** a **pivoting front axle** (farm-tractor / beam-axle style): the two front motors on a steel beam
     that rocks about one long bolt, so all four wheels keep the ground; no springs.
  3. **Product:** an **off-road pack** for the Starter / FYP Pro body; not combined with the line follower or the
     forklift.
  4. **Wheels:** 100 mm off-road tyres.
  5. **Motors:** if the sums show the 170 rpm motors too weak, the pack swaps to a lower-rpm JGA25-370 gearbox (same
     body, mount and encoder) and the firmware gets a motor-type setting.
  6. **Protection:** a dry-weather deck cover, no IP rating ("dry ground only").
  7. **Firmware:** a saved chassis setting (wheel size, motor type), IMU tilt warning and stop, and wheel-slip
     warnings.
  8. **Cost:** costed first (CP-O4).
  9. **Teaching:** manual chapter 7, FYP experiments 9 and 10, the product page and 3D viewer.
- **Result (CP-O1, `sim/offroad_check.py`, Calculated from labelled Assumptions):**
  - Mass about 3.15 kg (base 2.51 kg), centre of mass about 56 mm up (36 mm today): the body rises 17.5 mm.
  - **Motors:** the worst load is still a point turn on paving: each motor needs 8.5 kg·cm stall at 7.2 V. One
    seller's 6 V table (Supplier-published, columns read by Claude) gives the kit's 1:35 gearbox about 5 kg·cm at
    6 V, 6.0 at 7.2 V: **too weak (x0.71)**. The **77 rpm 1:78 gearbox** gives about 12 kg·cm (x1.41) and 0.41 m/s
    on 100 mm tyres: the pack carries 4 of them (counts per wheel turn 11 x 4 x 78 = 3,432). The same table also
    puts the base robot's motor at 6.0 kg·cm, not the 8.3 estimated in `BOM.md`; the base needs 4.42, still x1.36.
  - **Steps (driving straight at them, all four wheels driving):** the front wheels climb almost a wheel radius,
    but the **rear axle limits the robot to about 24 mm** (grip 0.8; about 30 mm with soft tread at 1.0; 17 mm on
    grass). Bigger wheels hardly help (130 mm: 26 mm). **The 40 mm kerb target is not met straight on**; at an angle
    (one wheel at a time, the pivoting axle keeping the others down) is not modelled and is measured at CP-9.
  - **Tipping:** with the pivoting axle the robot stands on a triangle (rear wheels and the front pivot): it tips
    sideways at about 54 deg (rigid body 61 deg), nose down 52 deg, nose up 54 deg. Tilt warning 20 deg and stop
    30 deg keep 22 deg of margin.
  - Clearance about 31 mm under the plate (bolt heads 27 mm); each front wheel moves +/-26 mm as the axle swings
    +/-15 deg.
- **Kerb (owner, 2026-11-14, after CP-O1):** keep the design. The pack claims **about 25 mm straight on** (30 mm with
  soft tread) and **40 mm only at an angle, and only once the bench measures it** (CP-9: approach a 40 mm kerb at
  about 30-45 deg, one wheel at a time). Until then the manual, the FYP guide and the product page say "kerbs about
  25 mm straight on; higher at an angle (being tested)". No rocker-bogie or weight shift.
- **Reopen if:** CP-9's measured stall torque or the seller's confirmed table differ from the figures above, or the
  bench shows the robot cannot climb 40 mm at an angle either.
- **Amendment (2026-11-14, CP-O2, owner + CAD):** the front motors sit on the plate under the deck with 4 mm below and
  11 mm above them, so the axle cannot rock inside today's body. Owner: the pack brings **its own bottom plate** (a
  window under each front motor, a central strip keeping it in one piece, and the plate narrowed to +/-74 mm by the
  front tyres) and **70 mm deck columns** (today 40). CAD (`cad/rover/build_offroad.py`): the front motors bolt into a
  one-piece **axle cradle** (upside-down U with the brackets' motor holes); it rocks on one M6 bolt through two
  **pivot hangers** that hang from the deck's pack grid, 29 mm above the axle (the 6 mm hole-to-bend rule). Swing:
  clear to 11 deg, then the motors meet the window edges; **two M3 stop bolts set it to +/-10 deg** (front wheel
  travel about +/-18 mm), not the +/-15 deg default. Clearance 27.5 mm under the lowest body part; 254 mm wide,
  250 mm long, deck cover top 141 mm. Mass about 3.18 kg, centre of mass about 73 mm up (the taller deck and the
  1 mm steel cover, 413 g). The sums (`sim/offroad_check.py`, now from the CAD): each motor needs 8.58 kg·cm (the
  77 rpm gearbox, x1.4); steps straight on about 22 mm (27 mm with soft tread); lowest tipping angle 45.5 deg nose
  down, so the 30 deg stop keeps 15.5 deg. A clear 3 mm acrylic cover would weigh about half the steel one.
- **Cost (2026-11-15, CP-O4):** the off-road pack's parts cost about RM 407.56 for one, RM 246.00 a kit at 50 kits,
  RM 209.80 at 50 with rev 2 (estimates, mostly Assumptions until the steel price and the seller confirm the 1:78
  motor and the tyre).

## D-027 (2026-11-15): Off-road stage 2: a six-wheel rover and a wall crawler sharing one brain (owner, grill)
- **Context:** the off-road pack (D-026) climbs about 22 mm straight on. The owner wants all terrain: more wheels,
  suspension, every wheel on the ground, getting unstuck (even jumping), and climbing walls.
- **Decisions (owner, grill on stage 2):**
  1. **Scope:** stage 2 covers parts, steel, PCBs, tools and rigs for rover 2A and crawler 2B; the cost is
     reported with each CP.
  2. **Two robots, one brain:** the ESP32-S3 carrier, phone app, firmware and FYP guide are shared; each robot is
     built for its own job (all terrain wants weight and travel, walls want lightness).
  3. **Rover 2A suspension:** six wheels on a **rocker-bogie** with a differential bar and **soft dampers** on the
     bogie pivots.
  4. **Getting unstuck:** an **active belly lift** and an **inchworm gait** now; a **jump leg** is studied later
     (sums and concept CAD) and may become a variant.
  5. **Step:** a **150 mm kerb** straight on, all six wheels on the ground (about 130-150 mm wheels).
  6. **Steering:** the **4 corner wheels on servos**, the middle wheels fixed.
  7. **Electronics:** the ESP32-S3 brain plus a new **12 V drive board** (an RP2040 counting 6 encoders, 3 dual motor
     drivers, a servo driver) on a 3S motor pack; the crawler may reuse it.
  8. **Material:** 2 mm steel body (the current supplier), 3-4 mm aluminium rockers and bogies on ball bearings.
  9. **Speed:** about 0.5 m/s on the flat, 0.1-0.2 m/s over kerbs.
  10. **Sensors:** the FYP Pro lasers and IMU plus angle sensors on the differential bar and both bogies.
  11. **Crawler 2B (wall):** placed on the wall by a person, with a safety tether; a **swappable adhesion module**
      (magnet plate for steel walls, or a fan with a skirt for smooth walls); **wheels against tracks** and the
      **floor-to-wall transition** are desk studies first, then the owner decides.
  12. **Order:** rover 2A designed and built first; crawler 2B as desk studies alongside.
- **Parts cost (2026-11-15, after CP-R3):** one rover's parts cost about RM 3,725 (the sourced list, estimate).
- **Plan:** `product/rover/PLAN.md`, "Off-road stage 2" (CP-R1..R14, CP-W1..W4).

## D-028 (2026-11-17): Rover 2A mechanism layout for the CAD (owner, grill at CP-R6)
- **Context:** CP-R6 draws rover 2A's body, rocker-bogie and corner steering. Drawing it showed that the 70 mm
  motors, inboard of their wheels on a 340 mm track, sat under the 200 mm body: a middle motor rose into the tray
  floor at about 25 deg of bogie swing (the kerb needs 35 deg).
- **Decisions (owner):**
  1. **Body steel 1.5 mm** (was 2 mm in D-027): about 0.79 kg lighter (rover about 7.1 kg, Calculated); the deck
     gets bent edge flanges for stiffness; M3 nuts, no tapped threads.
  2. **Rocker pivots on stub shafts:** a short 8 mm shaft per side in a bolted bearing block on the tray wall (with
     a doubler), so the electronics bay stays clear.
  3. **Differential bar over the deck**, with rod-end links to the rockers.
  4. **Corner steering +/-60 deg** so the rover can turn on the spot.
  5. **Track widened to 474 mm** (rover about 620 x 524 mm): the motors sit fully outside the body (434 mm was
     enough for that), and also clear the rocker plates at any bogie angle, keeping CP-R2's +/-55 deg stops.
- **Effect:** CP-R1 / CP-R2 re-run with the new body and track (all owner cases still pass; side tipping 55 deg).

## D-029 (2026-11-17): Rover 2A belly lift by rocker knees, soft dampers, angle sensors (owner, grill at CP-R7)
- **Context:** CP-R7 draws the dampers, the belly lift and the angle sensors. A foot pushing down from the belly
  cannot free a rocker-bogie: the six wheels fix the body's height, so lifting the body lifts the wheels with it.
  Only changing the rocker's shape moves the body against the wheels.
- **Decisions (owner):**
  1. **Belly lift = a knee in each rocker:** the rocker is split at its pivot into a rear arm (rear corner and the
     differential horn) and a front arm (to the bogie), both on the stub shaft; a **bought 12 V linear actuator with
     a feedback pot** between them (Actuonix L16-50-150-12-P class) sets the knee. The same knees give the CP-R10
     inchworm.
  2. **Ride height:** the knees drive at **mid-stroke = the CP-R6 geometry**, so the CP-R1 / CP-R2 sums still hold
     while driving; the knees raise the body (off a ridge) or lower it (sit down, inchworm).
  3. **Dampers:** CP-R2's soft-landing rate (0.83 N.m.s/rad), **springs removed** (the bogie stays free, as the
     contact sums assume), the arm sized from the bought damper's real stroke.
  4. **Angle sensors:** AS5600 on the differential bar and both bogies (D-027 item 10); the knees are read by the
     actuators' pots.
  5. **Track 484 mm** (was 474, D-028): the knee puts two arms on the pivot shaft, so the stack sticks out 11 mm
     further; at a bogie angle over about 42 deg the middle motor's inner end passes over it. 5 mm more per side
     keeps the bogie's +/-55 deg.
  6. **CAD and mechanics first:** no drive-board change until the concept CAD works as intended; the electronics
     for two actuator channels and the pots (the spare MDD3A channel, an ADC) come after.
- **Effect (CP-R7, Calculated):** knees -21.8 / +23.6 deg inside the actuator's stroke; body +28.8 / -34.3 mm at
  the pivots; it pitches about 7 deg while doing so (the body follows the rear arms); the 150 mm ridge case is
  cleared from x -151 mm to the front of the belly; actuator force at most 78 N against 200 N rated. The wheels
  must roll while the knees move (the wheelbase changes by up to 35 mm).
- **Actuator cost (2026-11-17):** the two L16 actuators are about RM 574 a rover (price Assumption).
- **Cost rule (owner, 2026-11-17, after CP-R11):** while the concept is made to work, the cost is reported (BOM)
  but does not gate a CP. Why (owner): a working concept needs quality and precision; cutting the cost comes after
  the concept works.
- **Correction (2026-11-18, found by the Codex review of public note N-001; owner go):**
  1. **Actuator force 80.4 N, not 78 N:** the 2 deg force table stepped from -21.8 deg and stopped at +22.2 deg, so
     it missed the +23.6 deg end, where the force is highest. `knee_lift()` now takes the maximum from a 0.1 deg
     sweep that includes both ends: **80.4 N at +23.6 deg, margin 2.49 against the 200 N supplier rating** (not a
     tested safety factor); the shortest actuator lever is 47.2 mm (was 48.6). Calculated.
  2. **The ridge case is a sampled screen:** 41 positions along the floor checked against the 10 mm rise target;
     the 10 mm line crosses at about x -153 mm. It shows the floor's rise, not contact or a successful drive-off.
  3. **The Context's "a foot cannot free a rocker-bogie"** is reasoning, not a checked result: the study models
     the knees only, not every belly-foot design.

## D-030 (2026-11-17): Rover 2A jump leg study: a ridge-only hop module, not fitted for now (owner, grill at CP-R14)
- **Context:** D-027 asked for a jump leg to be studied. The rover weighs about 9 kg, its floor is 165 mm off flat
  ground, and the knees (D-029) already raise the belly.
- **Owner's case (grill):** a 50 mm "unstick hop" as an **optional module** in the tray's centre; a **snail cam on a
  worm gearmotor** winds two springs and its drop fires a foot (reversing lets the springs down); the foot sits
  flush with the floor, so it is a **ridge-only hop** (it pushes off what the belly is stuck on), 60 mm stroke.
- **Findings (CP-R14, `sim/rover2_hop.py`, `cad/rover/build_rover2_hop.py`):** 16.42 J stored (over the
  10 J finger rule); springs 3 mm wire on 36 mm coils, 129.2 mm free; cam 53.3 kg.cm
  (worm motor x1.31); the module (870 g) does not fit the freed bay (cam and motor run into
  the packs) and stands 23.6 mm above the deck; landing about 17.5 g, about
  1407 N on each knee actuator (250 N static rating; 1361 N before the D-029 force correction); a straight-up hop lands in the same ruts.
- **Recommendation (for the owner):** not fitted to 2A now; the knees and the inchworm (CP-R10) do the unsticking
  without stored energy. Revisit as a research variant (angled foot, knee lock, packs moved) if the field tests
  (CP-R12) show the rover still gets stuck. The bay is **not** rearranged on the base rover.

## D-031 (2026-11-18): Rover 2A's customer name and manual (owner, grill at CP-R13)
- **Name:** customers see **Salbotics Explorer 6**; "rover" and "2A" stay internal. The console setting stays
  `chassis sixwheel` and the phone chip says "six-wheel".
- **Manual:** its own folder, `product/rover/manual_e6/` (build, set up and test, FYP experiments); the 4-wheel kit
  manual is unchanged. Its pictures are the CAD build steps titled "Explorer 6".
- **Found while writing it:** the drive board firmware sent the servo pulses in link order (FL, FR, RL, RR) on
  PCA9685 channels 0-3, but the PCB wires those channels to J23-J26 = rear-left, front-left, rear-right,
  front-right. Fixed in the firmware with a channel map (no PCB change); a test checks it against the PCB script.

## D-032 (2026-11-18): Crawler 2B design (owner, decision gate CP-W4)
- **Context:** CP-W1 (adhesion), CP-W2 (wheels or tracks) and CP-W3 (floor to wall) studied the crawler on paper.
- **Decisions (owner):**
  1. **Magnet plate first:** a 149 g N52 plate holding 60.6 N at a 5 mm gap (CP-W1). The swappable 120 x 80 mm bay
     and its 4-pin connector stay, so a fan module can come later.
  2. **Four 60 mm wheels** on N20 gearmotors, skid steering (CP-W2). They cross a 3 mm weld with a sliding safety
     factor of 2.05; tracks only if taller seams are needed.
  3. **Placed on the wall by a person** with the safety tether (D-027 unchanged): the belly magnet holds the nose to
     the floor at an inside corner (CP-W3). A **later optional study** (CP-B7) looks at a magnetic-wheel,
     two-segment crawler for self-transition.
- **Name (owner, CP-B6):** customers see **Salbotics Gecko**; the console setting stays `chassis crawler`.
- **Effect:** the crawler 2B build plan CP-B1..B7 in `product/rover/PLAN.md`. Parts are about RM 750 per crawler
  (Assumption), reported and not gated, as for rover 2A.

## D-033 (2026-11-25): Explorer 6 weight reduction (owner, grill)
- **Context:** Explorer 6 (rover 2A) weighs 9.43 kg (Calculated, CP-E5b): bought parts 3.43 kg, structure 5.44 kg
  (the 1.5 mm steel tray and deck about 2.6 kg of it), fasteners 0.31 kg, allowances 0.26 kg. It was about 7.1 kg
  when D-028 chose the steel body.
- **Decisions (owner):**
  1. **Target 7.5 kg.**
  2. **Body in 2 mm 5052-H32 aluminium** (tray, deck, hatch, wall doublers), replacing D-028's 1.5 mm mild steel:
     about -1.5 kg (Calculated), about 80 % of the steel panels' bending stiffness.
  3. **Topology optimization:** a 2D density study of each plate, turned into laser-cuttable pockets, every part
     then checked by CalculiX 3D FEA.
  4. **Load rule:** the worst simulated case at 3 g (Assumption), stress at most yield / 2, deflection at most 1 mm.
  5. **Bought parts unchanged;** a sourced shortlist of lighter motors and wheels only if 7.5 kg is missed.
  6. **Order:** before CP-E6 wiring.
- **Plan:** `product/rover/PLAN.md`, "Explorer 6 weight reduction M" (CP-M1..M7).

## D-034 (2026-11-26): stiffen the parts that fail the 3 g rule; deflection limit per part (owner)
- **Context:** the CP-M3 FEA (Calculated, 3 g) fails six of ten parts: heads 226 / 170 MPa (window leaves 10 mm
  rails), front arm 110 MPa, knuckle 97 MPa, rear arm 12 mm and bogie 1.3 mm deflection (knee actuator 28 / 17 mm
  outboard of the 4 mm plates).
- **Decisions (owner):**
  1. **Stiffen before lightening:** close or flange the head window, put the knee actuator in the plane of the arm
     plates (double shear), add bent flanges to the arms where needed; a new CP-M3b before the topology study.
  2. ~~Deflection limit per part = span / 250~~ **Amended the same day (owner): keep D-033's flat 1 mm.** Span / 250
     came out stricter than 1 mm for every part but the rear arm (knuckle 0.37, heads 0.41-0.58, front arm 0.52,
     bogie 0.59, body 0.33 mm; Calculated), the opposite of the intent; 1 mm also sits well inside the 3 mm running
     clearance rule. Stress stays at yield / 2.
- **Plan:** `product/rover/PLAN.md`, CP-M3b.

## D-035 (2026-11-26): box tube arms with bolted sandwich joints (owner)
- **Context:** CP-M3b run 1 (Calculated, 3 g): U-channel heads pass (30 / 26 MPa, 0.14 / 0.07 mm), but bent flanges on
  the 4 mm arm plates do not converge (rear arm 3.5 mm, front arm 253 MPa, bogie 187 MPa): the moments peak at the
  pivots, where the flanges must stop in relief notches.
- **Decisions (owner, grilled one question at a time):**
  1. **Parts:** the rear arm, front arm and bogie (both sides) become rectangular box tubes. The knuckle stays a 4 mm
     bent plate with a gusset or thicker bend zone; the U-channel heads stay as built.
  2. **Alloy:** 6061-T6 extruded tube; stress limit 120 MPa (240 MPa minimum yield / 2; ASTM B221, to be checked
     against the supplier sheet). The 5052 plates keep 96.5 MPa.
  3. **Size:** the lightest standard size that passes by FEA (40 x 20, 50 x 25 or 60 x 30 mm, 1.5-3 mm wall).
  4. **Joints:** bolted sandwich at each pivot and corner end: two laser-cut 4 mm 5052 plates, 2-3 through bolts,
     spacers inside the tube; no welding.
  5. **Knee actuator:** keeps today's offset, bolted to the outer sandwich plate (kinematics and the 315-pose sweep
     stay valid).
  6. **Load rule unchanged:** 3 g, yield / 2, flat 1 mm. Mass reported, not gated; 7.5 kg stays for the pockets.
  7. The run-1 arm flange code is removed; the run-1 head work is kept.
- **Plan:** `product/rover/PLAN.md`: CP-M3b (heads + knuckle), CP-M3c (tube arms), CP-M3d (cut list, flats, checks).

## D-036 (2026-11-26): clearance-based deflection limit for the tube arms (owner)
- **Context:** CP-M3c run 1 (Calculated, 3 g): the tube arms cut the rear arm's bending from 12 mm to 1.2-1.8 mm,
  but the arm ends (pads under the corner heads) still twist past the flat 1 mm; more stiffening adds weight
  (mass 9.99 kg vs 7.5 kg target) and the knee actuator already sits at 1.08 x its rating at 3 g.
- **Decision (owner):** for the rear arm, front arm and bogie, the flat 1 mm deflection limit is replaced by a
  clearance rule: under the 3 g deflection every running clearance of the arm group stays at least 3 mm
  (minimum pose-sweep gap minus peak 3 g deflection >= 3 mm). Stress stays at yield / 2 (6061 tube 120 MPa,
  5052 plates 96.5 MPa). All other parts keep the flat 1 mm. The front arm's joint-bolt hot spot is still fixed.
- **Plan:** `product/rover/PLAN.md`, CP-M3c.

## D-037 (2026-11-28): new mass target 9.1 kg, lighter motors, thinner heads and deck (owner, grill)
- **Context:** CP-M7 (Calculated): 9.73 kg after the pockets, 2.23 kg over D-033's 7.5 kg; motors (1.26 kg) and
  wheels (0.78 kg) together are less than the gap. Pololu 25D HP 75:1 motors (about 104 g vs 205 g) save about
  640 g; the 130 mm wheels on sale are listed at 160-173 g, not the 130 g assumed (`product/rover/LIGHTER_PARTS.md`).
- **Decisions (owner, grilled one question at a time):**
  1. **Target 9.1 kg** on the bench (replaces D-033's 7.5 kg). The CAD is designed to **8.9 kg**, wheels counted
     at 170 g each, keeping 200 g spare.
  2. **Motors: Pololu 25D HP 12 V 75:1 with 48 CPR encoder.** A motor is capable when (a) the worst kerb needs at
     most half its stall torque on the pack, (b) it reaches 0.5 m/s at 70 % of its no-load speed, and (c) new:
     the 20 deg slope load stays under the supplier's continuous-load limit. If the 75:1 fails (c), the 25D 99:1
     (same mass and mount, about 0.44 m/s) is used. Bench: a 5-minute slope climb with motor temperature measured.
  3. **Heads: 4 mm -> 3 mm 5052-H32** (about -240 g, Calculated estimate).
  4. **Knuckles: stay 6 mm,** outline trimmed around the 25 mm motor (about -100 g, Assumption); if the FEA fails
     at 1 mm, the knuckle stays as it is.
  5. **Deck: 2 mm -> 1.5 mm 5052-H32** (about -85 g); the tray stays 2 mm.
  6. **Order:** 12 x 25D 75:1 and 2 x 25D 99:1 (bench fallback); the 37D and the generic comparison motors are
     dropped.
  7. Load rule unchanged (D-033 / D-034 / D-036): 3 g, yield / 2, flat 1 mm for plates, 3 mm running gaps for arms.
- **Amended 2026-11-28 (owner, CP-M8):** Pololu's pages give the 25D gearbox a 4 kg.cm continuous-load limit
  (both ratios); the 20 deg slope needs 4.3 kg.cm per wheel at 9.1 kg (Calculated), so both fail rule (c).
  Owner: **back to the Pololu 37D 12 V 70:1 with encoder** (item 4754, 205 g, 10 kg.cm continuous: passes all three
  rules, slope 4.6 kg.cm at 9.73 kg). So:
  - the 9.1 kg target is withdrawn: mass reported, expected about 9.5 kg (Calculated estimate: 9.73 kg + 0.24 kg
    real wheels - 0.43 kg heads, deck);
  - decision 4 (knuckle trimmed to the 25D) and CP-M9 are dropped: knuckle and motor mount stay as built;
  - decision 6: the order goes back to 12 x 37D 70:1 plus the 2 generic bench-comparison motors (same mount);
  - decisions 3 and 5 (3 mm heads, 1.5 mm deck), the 170 g wheels and rule (c) stay.
- **Plan:** `product/rover/PLAN.md`, "Explorer 6 weight reduction M", CP-M8, CP-M10..M13.
- **Result (CP-M10 to CP-M13, 2026-11-28, Calculated):** 9.72 kg in the CAD with 170 g wheels (heads and doublers
  about -160 g, deck -86 g, wheels +240 g); every FEA part and arm running gap passes; 37D 70:1 at x1.72 stall,
  slope 4.59 of 10 kg.cm continuous, run time 6.9 h. The bench sheet adds a 5-minute 20 deg slope heat test.

## D-038 (2026-11-28): Explorer 6 harness, staged bench tests and results feedback (owner, grill)
- **Context:** the bench sheet (`product/rover/BENCH_2A.md`) only checks the finished robot; Explorer 6 has a
  drive-board schematic but no cable list, lengths or routes (the wiring manual is the older carrier robot's), and the
  order carries one assumed "wiring" line.
- **Decision (owner):**
  1. One plan for the harness, a staged bench plan and a test kit with a results log.
  2. A plug at each device and at the body wall: short inside cables, one outside cable per device along its arm,
     service loops at the pivots, steering corners and knees.
  3. GX12 screw-lock panel connectors in drilled 12 mm holes in the 2 mm tray side walls, soldered pins.
  4. Every route drawn in the CAD and checked at every pose (arm stops, steering +/-60 deg, knees up / down): cut
     length = longest stretched + 10 % + loops; >= 3 mm from moving parts; silicone wire, 20 AWG power, 26 AWG signal,
     braided sleeve.
  5. Eight bench stages with hard gates on a current-limited bench supply (board, one motor, servo, knee, sensors,
     harness continuity, first power-up, then the pack and the whole-robot checks).
  6. A results file that feeds measured values back into the sums, labelled "Owner (bench, date)".
  7. A bench kit in the order: measuring tools bought, rigs (kerb block, 20 deg ramp, torque arm, load blocks) made
     from drawings; one kit for both robots.
- **Alternatives:** direct board-to-device cables (fewest joints, harder repairs); one multi-pin plug per arm (one bad
  pin stops an arm); Micro-Fit 3.0 (needs a crimp tool) or JST-XH (no positive latch) at the wall; a list-only harness
  with hand allowances; a loose checklist run on the pack; record-only results.
- **Trade-off:** about 12 more connector pairs and some CAD work against plug-in repairs, bench-testable parts and
  measured numbers in the sums.
- **Falsifier / reopen:** the GX12 holes do not fit the side walls, or a route cannot keep 3 mm from a moving part.
- **Plan:** `product/rover/PLAN.md`, "Explorer 6 harness and bench H", CP-H1..H8.
- **Reopened 2026-11-29 (CP-H2, owner):** the falsifier fired. `cad/rover/gx12_sites.py` (105 poses) found no
  side-wall site: the arms, bogie and knee actuator pass within the plug's 60 mm reach over the whole side wall
  (Calculated; plug size Assumption). Front end wall: 18 sites (laser-file rule), rear end wall 3 (battery lift path).
  **Owner chose the front end wall:** all 15 GX12 plugs in three staggered rows (z 191 / 212.5 / 234, 26 mm across,
  13 mm offset, flanges 3 mm apart), left devices on the left half; 5 spare sites undrilled; hole 12.5 mm (Design).
  The hole-edge rule is the laser files' 2 t / 2 t + r, not the plan's 1.5 x d. Cost: the rear and middle wheel
  cables run outside along the body from the front, checked against the arms in CP-H3. Alternative not taken: fewer,
  larger plugs (GX16 / GX20).
- **Reopened 2026-11-29 (CP-H3, owner):** the route falsifier fired at the arm pivot; the wall plugs are replaced by
  inline plugs at a hollow pivot shaft: see D-039.

## D-039 (2026-11-29): cables cross the arm pivot through a hollow pivot shaft (owner, grill at CP-H3)
- **Context:** CP-H3 run 1 (`cad/rover/e6_routes.py`, 135 poses) found no route from the body to the arms that keeps
  3 mm from moving parts: the tray wall and the rear arm are 12 mm apart at the pivot and the rocker block fills
  10 mm of it; the front arm turns up to +/-44 deg against the body and sweeps every x > -10 mm in the y 100-140 band;
  the best body-to-front hop still overlapped the rear arm by 5.8 mm and the best body-to-rear hop kept 0.34 mm from
  the tray corner (Calculated). Both hops started from an under-floor run, which breaks D-027 (the 165 mm floor must
  free itself from a 150 mm ridge). D-038's falsifier ("a route cannot keep 3 mm from a moving part") fired.
- **Decision (owner):**
  1. Each side's cables cross the pivot through a hollow pivot shaft.
  2. The cables run through the shaft unbroken and plug in inside the tray (the D-038 front-wall GX12 plugs go:
     15 holes and the GX12 parts removed).
  3. Shaft 25 x 2 mm tube, 21 mm bore (Design), on 6705ZZ thin-section bearings 25 x 32 x 4 mm, about 7 g each
     (Supplier-published, to confirm), two per arm hub in the 8 mm seat; hub doubler discs grow from 40 to about
     46 mm (Design, FEA to confirm). Bundle per side about 16.3 mm (1.2 x RSS of the cable diameters, Calculated).
  4. The shaft is fixed to the body: the 10 mm block gets a 25 mm bore with a slit and pinch bolt; both arms turn on
     the shaft. The cables leave the outer end on the axis and hop to each arm there. Fall-back if that hop cannot
     keep 3 mm: a wider rear-to-front hub spacer with a window in the shaft wall for the rear arm's cables.
  5. At the inner end each cable ends in a keyed inline plug (a different type or key per cable kind: motor, servo,
     knee, angle sensor, home switch) clipped to a small bracket; short tails run to the boards. Rubber edge grommets
     at both bore ends (Design default, not an owner choice).
- **Alternatives:** an under-floor channel (relax D-027); the arm stack moved 20+ mm outward; free loops or a drag
  chain; a 20 x 2 mm shaft on 6704ZZ (16 mm bore, under the bundle); a plug at the shaft's outer end (bigger bore and
  bearings); the shaft fixed to the rear arm (bearings move into the block, every cable twists); cables straight to the
  board terminals (breaks the D-038 plug rule).
- **Trade-off:** a mechanical change at both pivots (shaft, block, bearings, hubs, FEA, about +60 g a side,
  Calculated rough) against a clean belly and cables that only twist at the pivot instead of swinging.
- **Falsifier / reopen:** the 6705 hubs or the clamp block fail the 3 g FEA after reasonable thickening; or no route
  from the outer shaft end to either arm keeps 3 mm even with the spacer window; or the bundle does not pass the 21 mm
  bore with its plugs removed.
- **Plan:** `product/rover/PLAN.md`, "Explorer 6 harness and bench H", CP-P1..P3 before CP-H3 resumes.
- **Reopened 2026-11-30 (CP-P2, owner):** points 3 and 4 change. The plates pass the 3 g FEA, but the arm's side
  moment (front 6.54, rear 5.17 N.m) on two 6705ZZ 4 mm apart gives 1647 / 1343 N a bearing (Calculated) against about
  838 N static (Supplier-published listings); the old F688ZZ pair was over too (1270 N against 590-712 N). The 6705
  was recommended with its rating unchecked and the moment left out. **Owner chose:** spread the bearings; the clamp
  block moves INSIDE the tray (the wheels, bogies and actuator band stay put); hub housings from laser-cut plates.
  - Two 61805 (25 x 37 x 7) a hub in a 14 mm seat, centres 7 mm apart: about 950 N front, 865 N rear (hand sums,
    Calculated) against about 2.6 kN static (Supplier-published distributor listings; check the maker's sheet).
  - Rear hub y 102-116: 10 mm ring + the 4 mm arm plate. Front hub y 117-131: 6 mm ring + the 4 mm arm plate + the
    4 mm doubler. Both plates are stock already in the design (clamp block, knuckle). Each hub is bolted, doweled and
    bored together to 37H7 at a shop. No shoulder fits: retaining compound and the inner-ring clamp hold it axially.
    The rear doubler is cut away round the pivot (Design; a 9-pose space check only, not modelled).
  - Gaps: 2 mm wall to rear hub, 1 mm hub to hub, set by spacers.
  - Alternatives: the arms about 12 mm outward a side (24 mm wider robot); accept a 1 g rating; turned housings with a
    shoulder; keep 6705 about 12 mm apart (1.5 margin).
  - Falsifier: the arms fail FEA with the rear doubler cut; a bearing's static margin under 1.5 at 3 g; or the block
    and its bolts do not fit inside the tray.
  - Plan: CP-P1b, then CP-P2 resumes.
  - CP-P1b (2026-11-30): drawn; block and bolts fit (third falsifier did not fire); hubs 60 mm; 9.952 kg. Strength and
    bearing margin are CP-P2's.
- **CP-P2 run 2 (2026-11-30): the falsifier fires again, owner decision needed.** The 61805 hubs pass with no side push
  in all but one case (front 1.45 against 1.5, masses at the body) and fail with a side push (0.80 worst); the 10 mm
  clamp rocks (holds 7.6 N.m, sees 11-35); the body wall is 7 % over (103.2 against 96.5 MPa, masses at the body).
  The 6.54 / 5.17 N.m above are the smaller of the two mass models. The bogie and kingpin F688ZZ pairs are over as
  well. Numbers in PLAN.md, CP-P2.
- **Load rule for the pivot (owner, 2026-11-30): the full rule.** Worse of both mass models, with the side pushes (one
  wheel, and all three of a side), bearing margin at least 1.5, clamp rocking and body wall included. Redesign grill
  open; bogie and kingpin bearings to be settled in it.
  - Grill Q1 (owner, 2026-11-30): wider robot: wheels and arms 8 mm out a side, track 500 mm (was 484), hubs 10 + 4 + 4 mm.
  - Grill Q2 (owner, 2026-11-30): one 20 mm clamp block a side with two M4 pinch bolts; shelf notch for the cables drawn with it.
  - Grill Q3 (owner, 2026-11-30): the clamp block becomes a full-height post (about 76 mm), screwed to wall, floor and lip.
  - Grill Q4 (owner, 2026-11-30): bogie pivot on two 6201 (12 x 32 x 10, C0 3.1 kN Supplier-published) and a 12 mm bolt (the 8 mm bolt is over too: about 400 MPa, hand sum); hub grows outward, flanged seat on the front arm.
  - Grill Q5 (owner, 2026-11-30): kingpins on two 608 (8 x 22 x 7, C0 1.37 kN Supplier-published) with a 1 mm spacer, 15 mm
    seat (6 + 3 + 6 mm plates), 8 mm bolt kept; lock holes move out (about 17 mm, Design).
  - Falsifiers: any bearing margin under 1.5, clamp rocking margin under 1, the body over 96.5 MPa or 1 mm with the side pushes,
    a moving gap under 3 mm, or no room for the post, the bogie hub or the lock bolts.
  - Plan: CP-P1c..P1f, then CP-P2 run 3 (PLAN.md). Owner approved 2026-11-30.
  - CP-P1e (2026-12-01): bogie hub 4 + 10 + 10 mm (Design), not 4 + 4 + 10: the damper's pin hole would cut into a 32 mm seat,
    so the plate keeps a small bore and is the bearings' shoulder. Front pivot margin 1.51: one more mass step breaks 1.5.
  - Owner (2026-12-01): 1 mm spacer between the front pivot's two 61905 (centres 10 mm), margin 1.64 at 11.331 kg.
  - CP-P1f (2026-12-01): kingpin 608s 3 mm apart (Design), not 1 mm: 1 mm falls under 1.5 at the mass now; 1.69.
  - CP-P2 run 3 (2026-12-01): no falsifier fires: body 65.1 / 96.5 MPa, 0.848 / 1 mm with the side pushes; gaps 3.18 with play;
    11.36 kg. The same side push takes the rear arm to 1.40 and the bogie to 1.25 of yield / 2 (under yield).
  - Owner (2026-12-01): rear arm and bogie plate accepted as they are under the side push (safety on yield 1.4 and 1.6).
  - CP-P3 (2026-12-01): inline plugs are Molex Micro-Fit 3.0 (Design; the owner may overrule: D-038 had turned it down for the
    crimp tool), keyed by circuit count; the arm cables' signal wires 24 AWG, not 26 (PS-43650: 26 AWG insulation to 1.27 mm).
  - CP-H3 (2026-12-02): every cable route keeps 3 mm (worst 3.18) once the bogie's front-down stop is 38 deg instead of 55 (a 4.5 mm
    spacer in the damper): the middle motor swept the tube's outer end. Design; the owner may overrule. Point 4's window is not needed.
  - CP-H8 (2026-12-02): D-038 closed on paper (harness, stages, kit, results). The harness weighs 526 g, not 200: 11.69 kg, every rule
    holds (knuckle 0.985 of 1 mm, bogie bolt neck 172.8 of 175 MPa); the accepted side-push overload is now 1.45 (rear arm) and 1.29 (bogie).
  - 2026-12-28: strength sums repeated on the corrected CAD: the same overload is 1.48 (rear arm) and 1.32 (bogie), 28 of 416 cases each,
    still under yield (Calculated). The rule and the parts are unchanged; reported to the owner.

## D-040 (2026-12-02): simulate before any hardware; flowcharts, safety and calibration first (owner, grill)
- **Context:** Explorer 6 is designed on paper (11.69 kg, 561 tests) but nothing is built or measured: every number is
  Calculated, Supplier-published or an Assumption. The carrier and drive PCBs (rev 1) have gerbers and a JLCPCB quote
  but were never ordered. Explorer 6 is only modelled standing still (`sim/rover2_contact.py`, FEA); the moving MuJoCo
  models exist only for earlier test-bed robots. Its only stops are software (Enter in the Serial Monitor, STOP on
  the phone, link watchdogs). The owner builds alone, with little time, experience or money to lose.
- **Decision (owner, eight grill questions):**
  1. **Hold** the PCB orders and all hardware buying until the simulation work below is done.
  2. **Flowcharts first:** an I/O list taken from the CAD and firmware, then operating flowcharts drawn from today's
     firmware (each choice made for the owner marked "?" and reviewed by the owner), including first-time physical
     calibration and tuning of every sensor and actuator, then motion flowcharts.
  3. **Surface setups:** four for now: Flat, Rough (grass, gravel), Slope (to the 20 deg design slope), Kerb (to
     150 mm, straight on). The operator selects the setup; the robot only guards its limits (slows, warns, stops).
     Built so an automatic detector can feed the same selector later (autonomy is a later stage).
  4. **Emergency stop:** a latching hardware e-stop that cuts the motor pack (directly or through a relay), with the
     brain kept powered to log it and a deliberate reset to restart; the software stops stay as a second layer.
     A separate radio kill switch is added before any autonomous run (Design default, owner may overrule).
  5. **One robot description, two simulators:** one script turns the CAD data into a MuJoCo model (engineering checks:
     kerb at speed, kerb drop against the 3 g rule, slope, the 38 deg stop, e-stop power cut) and a Gazebo model
     (driving from ROS 2 with the real robot's topics: `/cmd_vel`, `/odom`, IMU, lasers).
  6. **Software-in-the-loop:** the MuJoCo simulation runs the real C++ firmware logic, compiled for Python, not a copy.
  7. **Languages:** C++ for the firmware and hardware-side logic; Python for simulation, tools and most ROS 2 nodes;
     JavaScript for browser apps later (rosbridge + roslibjs).
  8. **ROS 2 Jazzy + Gazebo Harmonic** in a new WSL Ubuntu 24.04 **on D:** (owner: "as long as on D:"); the existing
     Ubuntu 22.04 / Humble on D: stays untouched.
- **Alternatives:** order the PCBs with the dev kits; Gazebo only or MuJoCo only; simulations before the flowcharts;
  a Python copy of the controller; the robot detecting the surface now; software stops only; reuse Humble with
  Gazebo Fortress (Fortress reached end of life in September 2026, Humble ends in May 2027).
- **Trade-off:** weeks of desk work before anything is bought, against spending money on hardware whose logic,
  safety and limits have never been exercised.
- **Falsifier / reopen:** the simulation cannot represent a key behaviour (for example contact on the kerb does not
  converge, or the firmware cannot be built for the host); or Gazebo does not run usably in WSL on this PC.
- **Plan:** `product/rover/PLAN.md`, "Explorer 6 simulation and flowcharts V" (CP-V1..V15).

## D-041 (2026-12-02): correct the I/O mismatches on paper: own knee channels, knee pots read, no home switch (owner, grill)

- **Context:** the CP-V2 I/O list (generated from the pin map, schematic, harness, CAD and firmware) found both knees
  on one MDD3A channel, the knee pots capped (position a time estimate), one home switch (left), the IMU and lasers
  missing from the CAD, no hardware e-stop, and 'lift' names on the knee channel. The drive board was never ordered,
  so changing it costs only design time. Owner: "Correct it. Make it as practical as possible."
- **Decision (owner, four grill questions):**
  1. **Right knee on the spare channel:** MDD3A 4 M2 (tied low until now), driven from the PCA9685's unused LED6 /
     LED7. No new parts beyond two pull-downs.
  2. **Knee pots on the RP2040's own ADC pins** (GPIO 28 / 29), and **no home switch**: an absolute sensor makes homing
     unnecessary; a pot reading outside its calibrated ends (broken wire) or a move longer than a full stroke (stall)
     stops the knee instead. The heartbeat LED moves to PCA9685 LED8 to free GPIO 29. Each pot is fed through 100 ohm
     and read through 10k + 100 nF, because its wires share the L16's lead with the motor wires.
  3. **Route later:** the schematic, pin map and cables are corrected now; the rev 1 layout and fab pack are marked
     superseded (do not order) and the board is routed once, after the hardware hold (D-040) lifts.
  4. **IMU** flat on the tray near the body's middle; **3 lasers** on one printed bracket behind a window in the front
     wall, tilted up clear of the floor.
  5. **Knee firmware now** (CP-V2c), before the operation flowcharts, so they describe the corrected design.
  The e-stop stays in CP-V3; speed gains are tuned in CP-V11; per-motor currents stay estimated (a firmware wheel
  stall check is added instead); the steering servos stay without feedback.
- **Alternatives:** an ADS1115 I2C ADC and a home switch on each knee (one more chip and more wiring); re-route the
  board now (routed twice if CP-V3 or the flowcharts change it); fold the knee firmware into CP-V8.
- **Trade-off:** a dead I2C bus now also stops the heartbeat LED (the brain still sees the fault over the link); no
  mechanical end reference if a pot fails (caught by its range check and the stroke timer).
- **Falsifier / reopen:** the RP2040 ADC readings on the bench are too noisy for a useful knee position (worse than
  about 1 mm after filtering), or the L16 -P's pot cannot be fed at 3.3 V.
- **Plan:** `product/rover/PLAN.md`, CP-V2a..V2c (before CP-V3).

## D-042 (2026-12-03): the hardware e-stop: a relay hold-in, sensed from the motor voltage (owner, grill)

- **Context:** CP-V3 (D-040) had to add a hardware e-stop to Explorer 6: the motor pack (3S2P, 20 A fuse) feeds six
  wheels, two knees and four servos; the brain runs on its own pack (D-025) and has one free pin (GPIO 47). Typical
  panel e-stop contacts are rated far under the 18 A the wheels can draw. Cutting the motor supply also takes the
  drivers' braking away.
- **Decision (owner, six grill questions):**
  1. **Relay, not a direct break:** the e-stop's NC contact feeds the coils; K1 (40 A automotive relay) switches the
     motor pack + lead. A hold-in with a RESET button gives restart prevention in hardware (CP-V3 adds K2, a small
     control relay, for the hold-in: fed through the e-stop from the supply side, so the drive board's capacitors
     cannot re-close K1 when the e-stop is twisted out quickly).
  2. **Sense from the motor voltage:** the brain reads "motor power off" from the drive board's INA219 (pack under
     5 V); no new pin, GPIO 47 stays free.
  3. **Places:** e-stop on the fixed deck at the rear; RESET on the rear wall beside the motor switch; relays in the
     tray.
  4. **Accept the coast:** the e-stop removes power at once (category 0) and the wheels coast; STOP, link loss and
     faults brake (category 2). On a slope the operator uses STOP first; CP-V10 measures the coast.
  5. **Software reset too:** at power-up and whenever motor power returns, the brain refuses motion until `reset` on
     the console or Reset on the phone (CP-V8).
  6. **CAD later:** the drawing, holes, cables and mass in CP-V3a.
- **Alternatives:** the e-stop in the battery lead (contact over-stressed by 18 A DC); its own contact on GPIO 47 (names
  the e-stop, uses the last pin); a delayed relay drop-out so the brain brakes first (a failed delay could leave the
  power on); hardware RESET only (a stale phone command restarts the wheels).
- **Trade-off:** single channel, not a certified safety function; K1 welding shut is not sensed (the daily e-stop check
  finds it); the brain cannot tell the e-stop from the main switch; the robot may roll on a slope after an e-stop.
- **Falsifier / reopen:** the coast or roll-from-rest on the Slope setup's slope (CP-V10, bench S8.12) is longer than
  the robot's own length, or the bought relays do not pick up at 9.6 V.
- **Plan:** `product/rover/PLAN.md` CP-V3 (done), CP-V3a, CP-V8; `product/rover/E6_SAFETY.md`.

## D-043 (2026-12-03): restore 10 % headroom on the three tightest checks (owner, grill)

- **Context:** after CP-V3a (the e-stop, +106 g, 11.83 kg) three checks sat on their limits: the knuckle bends
  0.999 mm against the 1 mm rule, the bogie bolt's 11 mm neck carries 174.9 MPa against 175, and the pivot bearings'
  static margin is 1.56 against the 1.5 rule. Any later gram would fail one.
- **Decision (owner, four grill questions):**
  1. **Target 10 % headroom** on each: knuckle at most 0.90 mm, bolt neck at most 90 % of its allowable, bearings at
     least 1.65.
  2. **Bogie bolt in titanium grade 5 (Ti-6Al-4V):** yield about 830 MPa (typical, to confirm on the bar's
     certificate), allowable 415 MPa; same shape, non-magnetic, lighter; anti-seize on its M10 thread. First pick,
     1.4057 QT800 stainless, was dropped in CP-V3b: it is magnetic, and the bogie angle sensor's magnet is glued on
     this bolt's end (the CAD keeps fasteners within 30 mm of a magnet non-magnetic).
  3. **Knuckle: 7 mm plate** (was 6 mm; the head doubler and pad stay 6 mm). The first pick, a bolted gusset across
     the bend, was dropped in CP-V3c: the tyre fills the bend's inner corner. At 7 mm the lower windows are closed,
     the upper ones made smaller, the kingpin and its two lock holes drilled and reamed after bending, and the motor
     screws counterbored 1 mm (M3 x 8 kept). FEA 0.616 mm.
  4. **Pivot bearings: 61905 from a maker whose own sheet gives C0 at least 4.6 kN** (the sums used the lowest
     listing, 4.3 kN); no CAD change.
  5. **Bogie and kingpin bearings (owner, after CP-V3b):** also 1.65 or more, by spacing each pair 1 mm wider: an
     inner-ring spacer between the 6201s (the outer one 1 mm proud of its ring) and a 4 mm kingpin spacer (was 3; the
     head shim's nominal 0, so the ISO 7379 8 x 20 still fits).
- **Alternatives:** a 12 mm bolt neck (breaks the 3 mm damper-rod rule); 1.4057 (magnetic); Nitronic 50 (annealed yield too low, the strong grade hard to find); a 7 mm knuckle plate (+137 g, eats the
  bearings' margin, less common plate); revisiting the 1 mm rule; wider bearing spacing (the whole pivot stack moves);
  6005 bearings (+about 300 g); leaving the bearings at 1.56.
- **Trade-off:** the bearings' headroom rests on one maker's sheet and only just clears 1.65; the titanium bolt costs
  more (about RM 120 each, Assumption) and its thread galls without anti-seize; the 7 mm knuckles and closed windows add about 140 g (robot 11.93 kg).
- **Falsifier / reopen:** no 61905 with a published C0 of 4.6 kN can be bought, or the titanium bar's certificate
  shows a yield under 400 MPa.
- **Plan:** `product/rover/PLAN.md` CP-V3b (spec), CP-V3c (gusset).

## D-044 (2026-12-04): MIT license for the whole repository; costs stated as estimates (owner)

- **Context:** the repo went public on 2026-12-04 with no license ("all rights reserved") and RM figures from
  supplier list prices in the parts lists, plan, decisions and scripts.
- **Decision:** everything in this repository is MIT-licensed (`LICENSE`), replacing the per-content plan
  (CC-BY / MIT / CERN-OHL-P). Prices stay, labelled as estimated costs (`NOTICE.md`, README, BOM scripts), because
  removing them would break the parts lists and their checks. Paid courses, guides, kits and services stay outside the repo.
- **Trade-off:** MIT has no patent or hardware-specific terms and lets anyone sell copies of the designs.
- **Falsifier / reopen:** a design needs patent protection, or a kit buyer is misled by a cost figure.

## D-045 (2026-12-05): the firmware logic Explorer 6 keeps and changes (owner, grill)

- **Context:** CP-V4 (`product/rover/E6_COMMISSIONING.md`) found seven commissioning gaps (G1-G7); CP-V5
  (`product/rover/E6_OPERATION.md`) traced the firmware and marked 22 choices made for the owner (Q1-Q22) and nine
  gaps against D-040 (E1-E9). Nine grill questions settled them.
- **Decision (owner):**
  1. **Kept as today:** Q2-Q8, Q10-Q12, Q14, Q16-Q18 (one batch). Q19 (Config resent every 2 s) and Q20 (self-test
     at 40 rpm, within 30 %, the others under 5 rpm) were not put to the owner and stay as they are until reviewed.
     Q13 (wheel stall time) is settled per surface setup in CP-V7.
  2. **Start-up gate (Q1):** no motion until the drive board answers and the IMU is found. Missing lasers only warn,
     with the obstacle stop off and a message on every phone.
  3. **Tilt (Q9, E8):** over 30 deg is a held stop. Only a person's moves at up to 20 % speed are accepted (phone or
     console, repeated every 300 ms); no self-driven moves, recovery or knee moves; full speed again under 27 deg.
  4. **Self-test (Q21):** a failed test refuses motion (Service bench commands excepted) until a later test passes;
     the flag is saved, so a restart does not clear it. No test is forced at each power-up.
  5. **Settings (Q22):** `ctrim`, `azero`, `bpid`, `kpot` and `kstroke` change settings only in Service; showing them
     works anywhere; `knee` moves stay allowed in Manual.
  6. **Stuck detector (Q15):** on Explorer 6 it reads the six measured wheels and the drive board's applied volts,
     not the four side averages.
  7. **Auto job (E7):** `job` is refused on the six-wheel ("no Explorer 6 job yet").
  8. **Commissioning gaps G1-G7:** all fixed (six-wheel `cal`, `bstep`, per-corner servo scale, per-angle sign,
     saved `level` with a start-up check, `izero`, raw wheel counts in `status` and `zero`).
  9. **Angle signs (G4):** the right-hand rule on x forward, y left, z up (ROS REP-103): a bogie's front wheel going
     up reads negative; the differential bar's left side going up reads positive.
  10. **Recorded, decided before:** software reset after motor power returns and at power-up (D-042, E1); the brain
     answers kWheelStall and kKneeFault with a STOP (CP-V3, E3); RP2040 hardware watchdog, reversed-wheel stop, PCA9685
     write fault (CP-V3, E4-E6); surface setups (CP-V7, E2).
- **Alternatives:** all three lasers in the start gate (a dead laser parks the robot); refusing all motion over 30 deg
  (a person must carry it off a slope); a self-test at each power-up (needs the wheels in the air); keeping the side
  averages; letting the forklift job run; "front up positive" angles (sign flips in every simulator).
- **Trade-off:** more refusals the operator must understand (start gate, test flag, Service-only settings); the creep
  mode over 30 deg relies on the person's judgement.
- **Falsifier / reopen:** the creep at 20 % cannot get the simulated robot off a 32 deg slope (CP-V11), or the start
  gate blocks starts in the field because the IMU is slow to answer.
- **Plan:** `product/rover/PLAN.md` CP-V6 (this grill), CP-V8 (the firmware), CP-V9 (angle signs in the robot
  description).

## D-046 (2026-12-06): the four surface setups and how they are selected (owner, grill)

- **Context:** D-040 asked for four operator-selected surface setups (Flat, Rough, Slope, Kerb) with the robot only
  guarding its limits, built so an automatic detector can feed the same selector later. CP-V7 designed them
  (`product/rover/E6_MOTION.md`).
- **Decision (owner, four questions):**
  1. **Power-up in Flat**, not saved across restarts.
  2. **Changes while moving: slower only.** A faster setup, or Kerb, needs the robot stopped; the speed ramps down at
     the soft-start rate.
  3. **Kerb:** entered only when stopped, corners straight and tilt 13.7 deg or less; then 0.15 m/s, steering locked
     straight, obstacle stop off with a warning under 300 mm, forward refused if the tilt passes 13.7 deg before the
     front wheels touch; stays in Kerb until the operator picks another setup.
  4. **Starting values** (to be settled in CP-V11): speed Flat 0.50 / Rough 0.35 / Slope 0.25 / Kerb 0.15 m/s; spin on
     the spot in Flat and Rough only; 3 A everywhere; knees at drive height; stall time 500 / 800 / 500 / 1500 ms; tilt
     warn 10 deg in Flat (with a speed cap), else 20; lasers ignore readings past 90 % of the floor distance for the
     knee position.
- **Alternatives:** last setup saved, or no motion until one is chosen; any change at any time; stopped-only changes;
  Kerb returning to the previous setup by itself.
- **Trade-off:** the operator must remember to leave Kerb (slow, straight-only, no obstacle stop) after the climb;
  "before the front wheels touch" relies on a current rise or the laser (Design, to prove in CP-V11).
- **Falsifier / reopen:** CP-V11 shows a good 150 mm climb tripping the 1.5 s stall, or 0.25 m/s still coasting too
  far down the 20 deg slope after an e-stop.
- **Plan:** `product/rover/PLAN.md` CP-V7, CP-V8 (firmware), CP-V11 (values).

## D-047 (2026-12-25): the steering check asks for the angles the robot can reach (owner)

- **Context:** the set-up guide (`E6_COMMISSIONING.md` section 4) and bench step S3.2 asked every corner for 60 deg both
  ways. No command does that: a front corner reaches 60 deg one way and 46 the other, a rear corner 57 and 43
  (Simulated, 2026-12-25). A builder would fail the check with a perfect servo.
- **Decision (owner):** the check uses those angles, and the servo scale (S3.3) is measured between them: 1179 us of
  pulse at the front, 1105 us at the rear, over the angle turned.
- **Unchanged:** the +/-60 deg steering limit (D-028) and the 10 % scale limit. The two ends use the same 10 %, because a
  servo with a scale inside that limit can miss an end by as much before `cscale` is set.
- **Trade-off:** 60 deg the other way is not tested on any corner. No drive command uses it.
- **Falsifier / reopen:** a changed layout or steering limit (the angles move), or a real servo that reads otherwise.
- **Test:** `base_station/tests/test_e6_turns.py`. **Gap:** `product/rover/E6_GAPS.md` A2.

## D-048 (2026-12-27): Explorer 6 v1.1 sees low things, floor edges and behind it (owner, grill)

- **Context:** Explorer 6 is mainly a teaching robot (Owner, 2026-12-25). Its three lasers sit 218 mm up, point 3 deg
  upwards and all face forward. Blocks of 60 and 100 mm never stop it, it does not notice a floor edge, and in reverse it
  pushed into a wall at the 3 A limit (Simulated; `product/rover/E6_GAPS.md` B1 to B3).
- **Decision (owner, grilled one question at a time):**
  1. **v1.1 before v2:** same frame, motors and wheels. v2 (brakes, motor power, mass) waits for the one-wheel test.
  2. **Low things:** Flat stops for them. Rough, Slope and Kerb only warn, because climbing is their job.
  3. **Floor edges:** stop in every setup, and only reversing away is allowed. The check pauses while the tilt sensor shows
     the nose well up, as on a kerb climb.
  4. **Reverse:** the same protection as the front, at 0.25 m/s at most.
  5. **Sensor:** the ST VL53L5CX grid sensor (8 x 8 zones). The three VL53L0X lasers stay for walls. Two grid sensors at the front
     and one at the back (the count is Design, from geometry sums; CP-N2 checks it).
  6. **A grid sensor that is dead, covered or missing at power-up:** STOP; after `reset`, 0.15 m/s at most in the
     direction it covers.
  7. **Scope:** also a brake fit study (H10), a battery holder and charger with a proper rating, and four text corrections. The
     drive board layout, bumpers and the dead-motor check wait.
- **Pass limits, set before any run (Owner, 2026-12-27; to be Simulated):** at least 50 mm left at the tyre before a block of 50
  or 100 mm, a wall behind it or a floor edge; no false stop in 10 minutes of level driving with sensor noise, nor on ramps up to
  20 deg; the 150 mm kerb climb still works and then stops before the far edge; STOP within 0.5 s of a dead, frozen or
  covered sensor. The full table is in `product/rover/PLAN.md`, "Explorer 6 v1.1".
- **Alternatives:** more VL53L0X lasers tilted down (cheaper, but a blind strip and a shorter view); bumper switches only
  (touch first, and no floor edge); low things stopping in every setup but Kerb; an edge override; no driving at all after a failed sensor.
- **Trade-off:** more parts, a new driver, and one more reason for the robot to stop. In Rough, Slope and Kerb a foot still
  gets only a warning. Nothing right beside a wheel is seen while the robot is parked, so people must still look before moving it.
- **Falsifier / reopen:** a ramp top cannot be told from a floor edge without loosening the edge rule; the 50 mm cannot be kept at
  0.50 m/s; or the real sensor cannot read dark, shiny or sunlit floors.
- **Plan:** `product/rover/PLAN.md`, CP-N1 to CP-N10.
- **Update 2026-12-27 (owner, after CP-N2): two grid sensors at the back, so four in all.** One in the middle does not see a
  50 mm block in front of a rear tyre; two see it about 400 mm away in a room (Simulated, dark grey floor). Rule 5's "one
  at the back" no longer holds. Cost: one more sensor, cable and bracket. Results: `product/rover/E6_GRID_SENSOR.md`.
- **Result 2026-12-27 (CP-N4 to CP-N6, Simulated and Calculated; not a new decision):** every pass limit holds in a room, none was changed, and the
  first falsifier did not fire: a ramp top and an edge are told apart by going nearer slowly. The four sensors sit outside the end
  walls behind an I2C hub. Results: `product/rover/E6_LOOKOUT_CHECKS.md`.
- **Update 2026-12-28 (owner): both speed rules set during CP-N4 and CP-N5 are kept.** (a) While unsure outside Flat: 0.05 m/s in
  a room and STOP in daylight. (b) In strong daylight: 0.10 m/s at most forwards. The numbers are Simulated and the point where
  daylight begins is an Assumption. **Reopen** if a real sensor (bench checks S5.10 to S5.13) shows they are too fast or too slow.
- **Update 2026-12-28 (owner): learners drive only in Flat, at 0.25 m/s or less.** Outside Flat a foot gets only a warning (rule 2), so
  there only the supervisor drives, with everybody clear, and learners use the simulator. It applies once the four sensors are
  fitted and bench-checked. Hazard H18 goes from 4 to 2; the limit of 3 is unchanged. **Trade-off:** this is a rule for people, not a
  stop in the firmware. **Alternatives:** accept 4 for supervised lessons; stop for low things in more setups, which blocks climbing.
  The phone page now opens at 45 % (0.23 m/s in Flat, Simulated) instead of 60 % (0.31 m/s), on every chassis; it can still be raised.

## D-049 (2026-12-28): the map pack, an optional lidar module for the kit (owner, grill)

- **Context:** the owner asked for mapping and localization, and for a cheap lidar. Wheels and gyro alone drifted 5 to 19 cm and up to
  7.5 deg on a 16 m drive; the three wall lasers see too little to correct that (Simulated).
- **Decision (owner, grilled one question at a time):**
  1. **The simulator first:** a live map while a person drives, save and load, and finding its place on a saved map. The robot does not drive itself.
  2. **Finding its place:** it searches the whole map and says "not sure" when two places fit almost equally well. It never guesses.
  3. **An optional kit module.** Without it the robot, its lists and its tests stay as they are.
  4. **Self-contained:** its own small Wi-Fi board, regulator and fuse. The robot gives it only power: no brain pin, no change to the robot's firmware.
  5. **Only maps.** No stop, speed limit or other safety function uses it.
  6. **Design basis:** the LDROBOT D500, bolted to the deck's front sensor holes. After CP-L5 the owner decides whether the real module is designed.
- **Alternatives:** the robot also drives to a clicked point (next step, once the map is proven); a marked start place, or a person clicking the
  place; the lidar on the brain's last free pin (one board less, but work beside the safety code, and not with the forklift or crawler parts);
  a home-made scanner with one VL53L0X (about 12 s a turn, Calculated: the robot moves too far meanwhile); slam_toolbox (needs ROS 2, on hold).
- **Trade-off:** our own small mapping program instead of a well-tested one, one more board to buy, and a small time error between the lidar's and
  the robot's data (60 +-40 ms cost under 2 cm at the end, Simulated).
- **Falsifier / reopen:** a pass limit in `product/rover/PLAN.md`, "Explorer 6 map pack", cannot be met; or a wrong place is ever shown as sure.
- **After the proof runs (owner, 2026-12-28):** the real module is designed, step by step. It takes its power after the main switch and before the e-stop
  relay K1, through its own fuse, so it stays on at an e-stop like the brain. Rejected: switching off with the motors (it loses its place at every
  e-stop) and a power bank (weight up high, one more thing to charge).
- **Plan:** `product/rover/PLAN.md`, CP-L1 to CP-L10.

## D-050 (2026-12-29): the e-stop check on a slope judges the worst case (owner)

- **Context:** six numbers of the simulated e-stop runs changed with the simulator's time step. The cause: steps that were too coarse, soft friction that let
  a held steering joint creep, and one perfectly straight start, from which rounding decided whether the limp front wheels turned outwards and braked the robot.
- **Decision (owner):** finer steps and strict friction. Each slope run starts with five small sets of wheel angles, and the worst one counts. It judges the
  distance and speed after 0.5 and 1 s, the top speed, and whether the robot can roll away. If one start rolls away, the page says so. The 10 % limit stays.
- **Alternatives:** correct only the text and leave the check failing; or remove the slope distances until the ramp test on real parts.
- **Trade-off:** the check takes about 15 min instead of 2. Where a robot stops by itself on a slope is no longer given, because only real parts can show it.
- **Proof (Simulated):** the first run failed on two points: the speed after 1 s in the tightest turn on the slope (10.05 % apart), and the knee force of single
  slope runs. The turn now runs at a finer step. The knee force is judged as the largest of all e-stop runs, the only one the pages use, because in a single
  slope run it peaks when a loose corner hits its end stop. The second run, with 160 new random starts, passed.
- **Falsifier / reopen:** the ramp test S8.12 lands outside its limits, or the real steering friction differs much from the assumed 0.05 N.m.

## D-051 (2026-12-29): the servo turns the wheel through a clamp on the steering bolt (owner)

- **Context:** the picture manual showed that the servo arm in the CAD could not work. It only touched the end of the servo's toothed shaft
  (0 mm of grip), and its hex tip sat where the arm's own screw must go.
- **Decision (owner):** a bought 25-tooth aluminium disc on the servo, and a small aluminium clamp screwed to it that closes on the steering bolt's
  round head with one M3 screw. The bolt's thin M6 nut keeps its 6 N.m (CP-P1f) and gets threadlocker and a paint mark.
- **Alternatives:** a piece of 4 mm hex key in the bolt's socket: nothing to tighten, but about 2 deg of play each way, 4 at worst (Calculated).
- **Trade-off:** one more machined part per steering corner (4), and two joints that hold by friction.
- **Proof (Calculated):** the clamp holds 1.7 to 3.3 N.m and the nut 3.8 to 7.2 N.m; the servo gives 1.08 at stall. No clash from -60 to +60 deg. The
  printed centring pin is no longer needed: the clamp pulls the servo into line before its plate is tightened.
- **Falsifier / reopen:** the bought disc doesn't fit the drawn space, the bolt's head is not round enough to clamp, or the paint mark or the wheel
  moves against the servo on the bench (S3.4, a held wheel at stall).

## D-052 (2026-12-29): two checks after the steering clamps: the rear pivot's margin and the stones test (owner)

- **Context:** the steering clamps (D-051) add 58 g, so the robot is 12.04 kg. Two tests then failed.
- **Rear arm pivot bearings (changes D-043 for this hub only):** the margin is 1.64 (Calculated). The rule stays 1.5; the 10 % extra of D-043 asks
  1.65. The owner accepts 1.64 and sets this hub's limit to 1.60, so more weight still raises an alarm. The other hubs keep 1.65.
- **Stones and the tilt warning:** the old test drove over one layout of stones and expected no false "select Slope" warning. Over 60 new layouts at
  0.5 m/s, 23 gave one, with the old weight and with the new one, and none gave a false stop (Simulated). The test now drives over 16 layouts:
  a false stop always fails it, and so do warnings in more than half of them.
- **Alternatives:** take 20 to 30 g out again; filter the warning in the firmware, which would need the real slopes tested again.
- **Trade-off:** less margin on one bearing pair, and a known weakness: on stones the robot often slows to 0.25 m/s without a slope.
- **Reopen:** the weighed robot is heavier than 12.04 kg, or learners are slowed by the false warning.

## D-053 (2026-12-30): the hardware hold is lifted for the tyre grip test only (owner)

- **Context:** D-040 stopped all buying until the simulation work was done; it was done on 2026-12-08. Nothing on Explorer 6 is measured. The climb
  depends mostly on tyre grip: below about 0.59 no motor gets the robot over the 150 mm kerb (Calculated), and the sums take 0.80 (Assumption).
- **Decision (owner):** the parts on `product/rover/BENCH_GRIP.md` may be bought: one wheel and a luggage scale. Motors, circuit boards, metal and
  everything else stay on hold. The first student try and the start on a Mac have low priority.
- **Alternatives:** two workshop quotes for the 7 mm bend first (RM 0; still open); the whole set of four wheels from a US shop (RM 161).
- **Trade-off:** the wheel found in Malaysia is 60 mm wide and the CAD has 50 mm, so it may only serve the test. That risks about RM 27.
- **Falsifier / reopen:** the third lowest of ten pulls on a dry kerb gives a grip under 0.65, or the tyre is squashed more than 5 mm by 2 kg (the 5 mm
  is Claude's proposal, not yet the owner's).

## D-054 (2026-12-30): a welded 18650 motor pack and a balance charger (owner)

- **Context:** the motors can ask 18 A, 9 A a cell (Calculated), and no current rating was found for hobby cell holders (gap C4).
- **Decision (owner):** the motor pack is a welded 3S2P 18650 pack: cells of 15 A continuous or more on the maker's datasheet, a 30 A
  protection board, a balance lead. The charger is a balance charger for Li-ion and LiPo (Cytron LIP-CR-B6AC, RM 95.00). Not bought: D-040 still holds.
- **Alternatives:** a 3000 mAh LiPo (RM 85, about 3.7 h, no protection board, soft cells); a 5200 mAh LiPo (145 mm, does not fit the tray);
  loose cells in holders (no rating).
- **Trade-off:** it costs more than a LiPo, its price is not known yet (about RM 200 to 370, Assumption), and a shop must build it.
- **Falsifier / reopen:** no builder makes one piece with a cell datasheet; the price is far over RM 370; or the protection board trips when
  the motors brake (test on the bench).
