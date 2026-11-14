# Forklift pack: concept (CP-11, D-021)

Concept only: nothing is bought or built. CAD `cad/rover/build_forklift.py` (checks in
`cad/rover/out/forklift_checks.json`), calculations `sim/forklift_check.py` (`sim/out/forklift_check.json`), tests
[removed: business detail]
test price; [removed] before D-024).

![Forklift pack concept](manual/img/forklift_pack.png)

## Design

- **Mast:** one 2 mm mild steel U-plate (flat 248.7 x 64 mm, 2 bends) bolted flat to the front flange with 4 M3
  bolts in the pack grid (the same holes as the line follower bracket: one pack at a time). Its bottom and top arms
  hold two 8 mm guide rods.
- **Carriage:** one 2 mm plate (flat 153.3 x 100 mm) with two 12 x 80 mm fork tines bent forward from its bottom
  edge. It rides on two SC8UU linear bearing blocks (M4 bolts from the bolt set).
- **Lift drive:** T8 lead screw, 2 mm lead, hanging from an N20 gear motor on the top arm through a flexible
  coupler. The brass nut sits on a small bent nut bracket bolted to the carriage.
- **Travel:** 80 mm. Forks 5 mm above the floor at the bottom (they slide under a pallet or box with a 10 mm gap),
  85 mm at the top.
- **Electrics, on the pack header:** a small dual H-bridge module (MX1508 or DRV8833 class) on GPIO 41 and 42, fed
  from the fused VBAT pin. Two micro limit switches, **normally closed and wired in series** to GPIO 47 with the
  pull-up on. The pin reads low while both switches are closed; it reads high if either limit is reached **or a wire
  breaks**, so a broken wire stops the lift instead of hiding the limit (fail-safe, the same idea as a safety
  circuit in a machine).
- **FYP Pro front laser on the forks:** the mast stands 0.4 mm in front of the deck bracket's front sensor and blocks
  its beam, so with the forklift that sensor moves onto the carriage: upright between the forks, facing forward,
  2 M3 bolts in two vertical slots in the carriage plate, beam 29 mm above the fork tops. It rides with the forks:
  the reading falls as the robot drives up to a load and stays short while the forks carry it, so the firmware can
  tell a lifted load from empty forks. Its beam is clear for 300 mm at both fork heights (CAD check). The pack brings
  a longer `LAS-F` lead (450 mm, with a loop for the lift; `WIRING.md`). The two 45 deg sensors stay on the bracket,
  4 mm clear of the mast.
- Every CAD check passes at both fork positions: bolts on the flange grid, no overlaps with the base or between
  pack parts, 52.5 mm from the wheels, the nut 1.5 mm below the coupler at full lift, every hole at least 6 mm from
  a bend and 4 mm from an edge (the CP-2 rules).

## Steering bogie (D-024: CAD CP-S2, sums CP-S3; firmware and costs follow in CP-S4 and CP-S5)

![Forklift steering bogie](manual/img/steering_bogie.png)

The forklift pack moves the 2 rear motors and wheels off the bottom plate onto a bogie behind the body, so the robot
steers instead of skidding and keeps 4-wheel drive. CAD `cad/rover/build_steering.py`, checks in
`cad/rover/out/steering_checks.json` (Calculated from the CAD; bought-part sizes are Assumptions):

- **Arm:** bent 2 mm steel, 4 bolts into the rear flange grid (4.5 mm clear of the power switch), reaching 178 mm
  back. It carries a 4 in lazy-susan bearing, the servo, the PCA9685 servo board (on J14) and the 6 V servo module
  (fed from J19).
- **Bogie:** a 104 x 168 mm plate under the bearing; the 2 rear brackets hang under it turned over, on 10 mm
  standoffs, so the axle stays at 32.5 mm. Kingpin 237 mm behind the centre; wheelbase 312 mm (was 150 mm).
- **Swing:** +/-90 deg, checked every 5 deg: no overlaps, at least 4 mm from the body and the arm; ground
  clearance 13 mm; motor cables pass through the bearing's centre.
- **Size and mass:** the robot is 180 mm longer with the bogie straight (238 mm at 90 deg). The steering parts add
  892 g (CAD: arm 406 g, bogie plate 269 g; bought parts Assumption), most of it behind the old rear axle. That
  weight works as a forklift's counterweight: the numbers below are with the bogie fitted.

## Numbers (Calculated from the CAD; inputs in `sim/forklift_check.py` ASSUMPTIONS)

| Quantity | Value | Meaning |
|---|---:|---|
| Pack mass | 714 g | mast 35 %, carriage 20 %, rods 20 %; 244 g of it moves up and down (steering adds 892 g) |
| Robot with forklift, steering, control pack and 300 g load | 4.42 kg | |
| Centre of mass behind the front axle, 300 g load | 95.5 mm | the loaded robot does not tip at rest (29.8 mm without the bogie) |
| Static tipping margin, 300 g load | 5.76 | restoring moment / tipping moment about the front wheels (2.19 without the bogie) |
| Largest load before it tips at rest | 3816 g | rated load is 300 g: 12.7x |
| Braking that lifts the rear wheels, load raised | 16.14 m/s² (1.65 g) | grip allows about 6.9 m/s², so a hard stop **cannot** tip it (5.07 m/s² without the bogie) |
| Braking that lifts the rear wheels, load down | 19.48 m/s² | also above the grip limit |
| Axle loads on the flat, load raised | front 30.1 N, rear 13.3 N | 31 % on the bogie |
| Grip on a 15° ramp, lightest wheel | 5.21 N | each wheel must push 3.12 N: enough |
| Sideways tipping while turning, worst bogie angle (75°) | 11.41 m/s² | more than grip: the robot slides before it tips at any angle (centre of mass 58.0 mm high) |
| Servo torque to turn the bogie at standstill, servo alone | 9.72 kg·cm | servo stall 10.2 kg·cm at 6 V (Supplier-published, Cytron 10 kg·cm class): 2.9x a servo's steady limit (a third of stall) |
| Servo torque with the rear motors rolling the bogie round | 0.66 kg·cm | 0.19x the steady limit: the motors must help (D-024) |
| Lift torque at the screw, 300 g load | 4.86 N·mm | motor stall 212 N·mm (Cytron listing): 43.5x margin |
| Screw efficiency | 36 % | most of the motor's work goes into thread friction |
| Self-locking | yes, also well oiled | friction angle 8.8° (5.9° oiled) is more than the 5.2° lead angle: the load stays up with the motor off |
| Lift speed, lift time for 80 mm | 10.4 mm/s, 7.7 s | at 6 V |

Drive motors: with steering, nothing scrubs in a turn, so the loaded forklift (4.42 kg with the control pack, D-025)
needs only 3.72 kg·cm stall per motor, set by the 15° ramp (7.76 kg·cm if it skid-steered at the same mass). The
worst case is the line follower's skid point turn: the motors must give 4.65 kg·cm; the chosen motor gives about 8.3
(Assumption), 1.8x. (`sim/rover_sizing.py`; the tipping numbers above use the CAD masses, which gain the control
pack in CP-B3.)

## What the forklift firmware must do (for the pack's firmware CP)

1. **Ramp stops while the forks are raised.** With the bogie a hard stop cannot tip the robot: lifting the rear
   wheels takes 16.14 m/s², more than the tyres grip. In theory stops over at least 0.03 s are enough; ramp normal
   stops over 0.3 s anyway so a raised load does not slide off the forks. The emergency stop may stay immediate.
2. Cap the lift motor's average voltage at 6 V, as the base does for the drive motors at 7.2 V.
3. Stop the lift on the limit loop (GPIO 47 high) and after a 12 s time-out. The motor's stall current (about
   1.6 A, Assumption) is above the driver's 1.5 A rating, so it must never sit stalled.
4. **Roll the bogie round with the rear motors.** Whenever the bogie angle changes, run the 2 rear motors in
   opposite directions at the speed that turns the bogie at the servo's rate, so the servo only holds the angle
   (0.66 kg·cm instead of 9.72 kg·cm). Never ask the servo to swing the bogie with the rear motors braked.
5. No speed cap is needed for tipping at any bogie angle; keep the rear wheel speeds on the steering geometry
   (each wheel on its own circle round the turn centre on the front axle line) so they do not fight the servo.

6. Home at start: lower until the bottom limit opens, then count lift time (no encoder on the N20).

Rules 4 and 5 are in the firmware (CP-S4, `rover_steer.h`; see `FIRMWARE.md`, "Forklift steering"); rules 1-3 and 6
since CP-S7 (`rover_lift.h`; `FIRMWARE.md`, "Forklift lift and load"): normal stops ramp down over at most 0.5 s
with the forks above 10 mm, the lift's average voltage is capped at 6 V, the limit loop and a 12 s time-out stop
it, and `fhome` homes just above the bottom switch (owner, 2026-11-14).
Safety locks since CP-F5 (owner, 2026-11-14): lift only when stopped (moves wait for the lift), 50 % top speed
above the 20 mm Carry height, and a 0.14 m/s creep while the front laser reads under 300 mm (`FIRMWARE.md`).
Modes (CP-F6: start-up, manual, auto job, taken over, service) and the Auto job (CP-F7: `job`, a pick-and-drop step
chain that pauses for obstacles and can be taken over) are in `FIRMWARE.md`.
Control modes (manual, automatic job, takeover, service) and the interlocks real forklifts and AGVs use: study
[`study/FORKLIFT_MODES.md`](study/FORKLIFT_MODES.md) (CP-F4), to be decided before CP-F5.

## Parts cost (per pack)

| Part | Qty | RM | Evidence |
|---|---:|---:|---|
| 6V 320RPM HP micro metal gearmotor, 100:1 (Cytron) | 1 | 25.00 | Supplier-published, 10 Nov 2026 |
| N20 motor mounting bracket | 1 | 2.00 | Assumption |
| T8 lead screw 2 mm lead, 150 mm, with brass nut (cut to 114 mm) | 1 | 18.00 | Assumption (3D printer part, Shopee) |
| 8 mm smooth rod, 2 x 200 mm (cut to 178 mm, CAD) | 2 | 12.00 | Assumption |
| SC8UU linear bearing block | 2 | 18.00 | Assumption |
| 8 mm shaft collars (hold the rods in the arms) | 4 | 6.00 | Assumption |
| 3 mm to 8 mm flexible coupler | 1 | 5.00 | Assumption |
| Dual H-bridge module (MX1508 / DRV8833 class) | 1 | 4.00 | Assumption |
| Micro limit switch | 2 | 2.00 | Assumption |
| Wires and connectors | | 3.00 | Assumption |
| Steel: mast, carriage, nut bracket (one set) | 3 parts | with the steel quote | DXF in `cad/rover/out/quote/` |
| M3 and M4 bolts, nuts, washers | | from the bolt set | |
| **Bought parts** | | **95.00** | RM 25 seen, RM 70 Assumption |

Steering parts (D-024, `product/rover/kit_bom.csv`):

| Part | Qty | RM (1 kit) | RM (50 kits) | Evidence |
|---|---:|---:|---:|---|
| Steering servo 10 kg·cm metal gear (MG996R class) | 1 | 20.00 | 18.00 | Assumption (Cytron's 10 kg·cm servo: 10.2 kg·cm at 6 V, 2.0 A stall, 56 g, discontinued) |
| PCA9685 16-channel servo board | 1 | 18.90 | 16.10 | Supplier-published (Cytron, 13 Nov) |
| LM2596 module set to 6.0 V | 1 | 3.00 | 3.00 | Supplier-published (Cytron, same part as the 5 V module) |
| Lazy-susan bearing 4 in (100 mm) | 1 | 12.00 | 8.00 | Assumption (no local listing with size and price found) |
| Steel: arm and bogie plate | 2 parts | 60.00 | 20.00 | Assumption; DXFs in `cad/rover/out/quote/` |
| Standoffs, bolts, horn screws | | 8.00 | 5.00 | Assumption |
| Longer rear motor cables (2), servo supply, I2C lead | | 10.00 | 6.00 | Assumption (`WIRING.md`) |

The whole pack (forklift and steering) costs [removed] for 1 kit, [removed] at 10 and [removed] at 50
(`TIERS.md`). At [removed] that is [removed] at 50 kits, under the owner's [removed] rule, so the test price is [removed] ([removed] at 50
[removed: business detail]

## Lesson outline (drafted as [chapter 5](manual/05_forklift.md), CP-S6; corrected after the pack is built and measured)

1. **Why:** the lead screw is a ramp wrapped round a rod: 2 mm of lift per turn gives a large force from a small
   motor, and it is self-locking. Centre of mass and tipping: weigh the robot, find where the load would tip it, and
   check the prediction (3816 g with the bogie, 1177 g without) by weighing the rear axle load instead of tipping it. Why braking tips a forklift
   (inertia acts at the centre of mass, high up). Why the limit switches are normally closed and in series.
2. **Build:** mast to the flange (4 M3 bolts); rods and collars; bearing blocks to the carriage (8 M4 bolts); nut
   bracket and nut; screw, coupler, motor; limit switches at the bottom and top of travel; driver on the deck;
   wiring to the pack header.
3. **Tests with expected readings:** lift time for 78 mm (7.5 s at 10.4 mm/s); motor off with 300 g raised, the forks do not
   drop; cut either limit-switch wire and the lift stops; the robot does not tip on a ramped stop at full speed with
   the load raised.
4. **Fault cards:** carriage sticks (rods not parallel: loosen the collars and re-align); lift stops halfway (limit
   wire loose: that is the fail-safe working); motor hums but nothing moves (coupler grub screw on the flat);
   forks drop when the motor stops (screw too well oiled or worn nut).
5. **Steering (D-024) why:** a skid-steered robot turns by dragging its tyres sideways; a forklift steers its rear
   wheels and turns about a point on its front axle line, so nothing scrubs (the motors need 3.72 kg·cm
   instead of 7.76). The bogie's angle follows from where the kingpin is going (angle = atan2(-L x w, v)); each wheel
   rolls on its own circle round the turn centre. Why the rear motors roll the bogie round while it swings (servo
   alone 9.72 kg·cm, near its stall; with help 0.66). The bogie's weight behind the body is a counterweight: compare
   the tipping margin with and without it (5.76 vs 2.19).
6. **Steering build:** rear motors, brackets and wheels off the bottom plate; brackets turned over onto the bogie
   plate on 10 mm standoffs; lazy-susan bearing between bogie and arm; arm to the rear flange (4 M3 bolts, clear of
   the switch); servo on the arm, horn to the bogie on 3 mm spacers; servo board and 6 V module on the arm; set the
   module to 6.0 V before connecting; cables `MOT-RL-FK`, `MOT-RR-FK`, `SRV-PWR`, `SRV-6V`, `I2C-SRV` (`WIRING.md`).
7. **Steering tests:** the console says "Forklift steering found"; `status` shows the bogie at 0 deg; trim the
   servo centre with `strim` until the bogie is straight; `turn 90` swings the bogie to -90 deg, then pivots about the front
   axle's centre; a figure of eight leaves no rubber marks; front-wheel odometry closes a 1 m square within the gyro's
   error.
8. **Steering fault cards:** the bogie turns the wrong way (servo direction: `strim <centre> -1`); robot crabs
   sideways when driving straight (servo centre trim); bogie judders while swinging (rear motor cables swapped left
   for right: the motors fight the servo); "steering servo board not answering" (I2C lead or 6 V module); the tyres
   scuff while the bogie swings (rear motors not rolling it: check `MOT-RL-FK` / `MOT-RR-FK`).
