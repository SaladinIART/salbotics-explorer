# Forklift pack: concept (CP-11, D-021)

Concept only: nothing is bought or built. CAD `cad/rover/build_forklift.py` (checks in
`cad/rover/out/forklift_checks.json`), calculations `sim/forklift_check.py` (`sim/out/forklift_check.json`), tests
[removed: business detail]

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

## Steering bogie (D-024, CAD from CP-S2; sums, firmware and costs follow in CP-S3 to CP-S5)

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
  about 880 g (arm 406 g, bogie plate 269 g), most of it behind the rear axle line: CP-S3 checks drive torque and
  tipping with it (it also counterweights the load).

## Numbers (Calculated from the CAD; inputs in `sim/forklift_check.py` ASSUMPTIONS)

| Quantity | Value | Meaning |
|---|---:|---|
| Pack mass | 714 g | mast 35 %, carriage 20 %, rods 20 %; 244 g of it moves up and down |
| Centre of mass behind the front axle, 300 g load | 28.9 mm | the loaded robot does not tip at rest |
| Static tipping margin, 300 g load | 2.11 | restoring moment / tipping moment about the front wheels |
| Largest load before it tips at rest | 1118 g | rated load is 300 g: 3.7x |
| Braking that lifts the rear wheels, load raised | 4.81 m/s² (0.49 g) | grip allows about 6.9 m/s², so a hard stop **can** tip it |
| Braking that lifts the rear wheels, load down | 6.16 m/s² | still under the grip limit |
| Lift torque at the screw, 300 g load | 4.86 N·mm | motor stall 212 N·mm (Cytron listing): 43.5x margin |
| Screw efficiency | 36 % | most of the motor's work goes into thread friction |
| Self-locking | yes, also well oiled | friction angle 8.8° (5.9° oiled) is more than the 5.2° lead angle: the load stays up with the motor off |
| Lift speed, lift time for 80 mm | 10.4 mm/s, 7.7 s | at 6 V |

Drive motors: the loaded forklift is now the base's worst case. The sizing re-run with the CAD pack mass asks for
5.97 kg·cm stall per motor (was 5.07; 5.80 before the CP-P5 carrier PCB and IMU); the chosen motor gives about 8.3 (Assumption), 1.4x.

## What the forklift firmware must do (for the pack's firmware CP)

1. **Ramp stops while the forks are raised.** The base firmware stops the motors at once. With a raised load,
   that can lift the rear wheels. With the forks up, normal stops must ramp down over at least 0.10 s from top
   speed. Use 0.3 s for margin, and also slow the top speed. The keyboard emergency stop may stay immediate.
2. Cap the lift motor's average voltage at 6 V, as the base does for the drive motors at 7.2 V.
3. Stop the lift on the limit loop (GPIO 47 high) and after a 12 s time-out. The motor's stall current (about
   1.6 A, Assumption) is above the driver's 1.5 A rating, so it must never sit stalled.
4. Home at start: lower until the bottom limit opens, then count lift time (no encoder on the N20).

## Parts cost (per pack)

| Part | Qty | RM | Evidence |
|---|---:|---:|---|
| 6V 320RPM HP micro metal gearmotor, 100:1 (Cytron) | 1 | 25.00 | Supplier-published, 10 Nov 2026 |
| N20 motor mounting bracket | 1 | 2.00 | Assumption |
| T8 lead screw 2 mm lead, 150 mm, with brass nut (cut to 114 mm) | 1 | 18.00 | Assumption (3D printer part, Shopee) |
| 8 mm smooth rod, 2 x 200 mm (cut to 168 mm) | 2 | 12.00 | Assumption |
| SC8UU linear bearing block | 2 | 18.00 | Assumption |
| 8 mm shaft collars (hold the rods in the arms) | 4 | 6.00 | Assumption |
| 3 mm to 8 mm flexible coupler | 1 | 5.00 | Assumption |
| Dual H-bridge module (MX1508 / DRV8833 class) | 1 | 4.00 | Assumption |
| Micro limit switch | 2 | 2.00 | Assumption |
| Wires and connectors | | 3.00 | Assumption |
| Steel: mast, carriage, nut bracket (one set) | 3 parts | with the steel quote | DXF in `cad/rover/out/quote/` |
| M3 and M4 bolts, nuts, washers | | from the bolt set | |
| **Bought parts** | | **95.00** | RM 25 seen, RM 70 Assumption |

At the [removed] test price of [removed] the bought parts are [removed] before steel, packaging and the manual. Check the
Shopee prices before the pack's build CP.

## Lesson outline (chapter 5, written in the pack's own CP)

1. **Why:** the lead screw is a ramp wrapped round a rod: 2 mm of lift per turn gives a large force from a small
   motor, and it is self-locking. Centre of mass and tipping: weigh the robot, find where the load would tip it, and
   check the 998 g prediction with coins in a cup, stopping before the rear lifts. Why braking tips a forklift
   (inertia acts at the centre of mass, high up). Why the limit switches are normally closed and in series.
2. **Build:** mast to the flange (4 M3 bolts); rods and collars; bearing blocks to the carriage (8 M4 bolts); nut
   bracket and nut; screw, coupler, motor; limit switches at the bottom and top of travel; driver on the deck;
   wiring to the pack header.
3. **Tests with expected readings:** lift time for 80 mm (7.7 s); motor off with 300 g raised, the forks do not
   drop; cut either limit-switch wire and the lift stops; the robot does not tip on a ramped stop at full speed with
   the load raised.
4. **Fault cards:** carriage sticks (rods not parallel: loosen the collars and re-align); lift stops halfway (limit
   wire loose: that is the fail-safe working); motor hums but nothing moves (coupler grub screw on the flat);
   forks drop when the motor stops (screw too well oiled or worn nut).
