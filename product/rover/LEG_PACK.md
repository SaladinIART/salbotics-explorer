# Leg pack check (CP-12, D-021)

**Question:** can the steel rover body walk on test-bed-style legs (4 legs, 2 servos each)?
**Answer (desk check, label torques):** only just, and **not on the MG946R servos the earlier test bed uses**. In leg mode the
steel body weighs about 2.39 kg, twice the earlier test bed's 1.2 kg. Its best chance is 7.4 V bus servos (STS3215 class) **and**
a lighter top deck, and since the second battery pack (D-025, +125 g) even that passes **only if the servo reaches its
higher listed torque** (1.88x at the low listing). The 8 servos cost about [removed] about half of the leg pack's
[removed] test price ([removed], [removed]).
**Status:** the servo choice waits for the earlier test bed Gate A. Gate A judges servos by **measured** torque (the earlier test bed CP-4 for
the MG946R, test X1 for the ST3215), and both are still unmeasured. Calculation: `sim/leg_pack_check.py`
(`sim/out/leg_pack_check.json`), tests `base_station/tests/test_rover_leg_pack.py`.

## How it was checked

the earlier test bed's own screen (`sim/leg_torque_screen.py`) was re-run at the rover's leg-mode mass. It uses 75/75 mm legs,
the low-to-raised transformation, 4-leg and 3-leg support, a stress factor of 1.2 and a dynamic factor of 1.5.
A servo passes when its label stall torque is at least **2x** the worst joint torque, the knee in every case.
Leg-mode mass = the CAD base (2,508 g, with the carrier PCB and IMU since CP-P5 and the control pack since D-025)
- minus the wheel-mode parts: 4 drive motors, 4 wheels, 4 brackets, 2 motor drivers, the steel deck, 20 g of
  bolts (1,270 g in all)
- plus 8 servos, 4 leg sets (30 g each, Assumption), the servo controller and power (35 g), and the chosen deck.

## Results

| Servo (label stall) | Top deck | Robot | Knee worst | Needs (2x) | Label / worst | Result |
|---|---|---:|---:|---:|---:|---|
| MG946R (1.27 N·m) | 2 mm steel | 2,392 g | 1.05 N·m | 2.10 N·m | 1.21 | fail |
| MG946R | 3 mm aluminium | 2,121 g | 0.93 N·m | 1.86 N·m | 1.37 | fail |
| MG946R | 3 mm acrylic | 1,960 g | 0.86 N·m | 1.72 N·m | 1.48 | fail |
| STS3215 7.4 V (1.62-1.91 N·m) | 2 mm steel | 2,392 g | 1.05 N·m | 2.10 N·m | 1.54 | fail |
| STS3215 7.4 V | 3 mm aluminium | 2,121 g | 0.93 N·m | 1.86 N·m | 1.74 | passes only on the higher listing |
| STS3215 7.4 V | 3 mm acrylic | 1,960 g | 0.86 N·m | 1.72 N·m | 1.88 | passes only on the higher listing (best on 2 cells) |
| ST3215 12 V (2.94 N·m) | 2 mm steel | 2,432 g | 1.07 N·m | 2.13 N·m | 2.76 | pass, but needs 12 V |

the earlier test bed for comparison: 1.2 kg, knee 0.53 N·m, needs 1.05 N·m.

## What this means

1. **A lighter leg-mode top plate is needed.** It is the cheapest lever: the 3 mm acrylic deck
   (127 g instead of 560 g of steel) brings the robot to 1.96 kg. Acrylic can crack at screw holes, so use washers
   and do not over-tighten. A 3 mm aluminium deck (289 g) is stronger but only passes if the servo reaches its higher listed
   torque. The deck has the same holes as the steel one (cut from the same DXF).
2. **The 12 V ST3215 has the most margin but does not fit this base.** The robot runs on 2 cells (7.2 V), and a
   12 V supply for 8 servos would mean a 3-cell battery: a base change, not a pack.
3. **Cost:** 8 STS3215 at about [removed] plus a bus adapter is about [removed] (Assumption), against [removed]'s [removed] test
   price. Re-check the price and the 7.4 V torque against the seller's datasheet when Gate A is decided.
4. **Next, after Gate A:** measure one STS3215 7.4 V on the earlier test bed test axis (test X1 style) at 7.4 V; it passes if
   the measured stall is at least 1.72 N·m with the acrylic deck (the 1.62 N·m low listing gives only 1.88x: the carrier PCB and IMU added about 95 g in CP-P5, the control pack 125 g in D-025). Then design the leg brackets on the bottom
   plate's motor-bracket holes, and the acrylic deck (same DXF as the steel deck).
