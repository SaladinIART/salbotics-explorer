# Stage 2 status: Explorer 6 (rover 2A) and Gecko (crawler 2B)

Snapshot, 2026-11-18; Explorer 6 numbers refreshed 2026-12-02 after the harness and bench plan (D-038, CP-H3 to CP-H8),
and the simulation phase added 2026-12-08 (D-040, CP-V1 to CP-V15). Internal page: it uses internal names and checkpoint numbers. The details live in `PLAN.md`
(each CP's status) and `docs/DECISIONS.md` (D-027 to D-037).

## Where things stand

| Robot | Desk work | Waiting on the owner |
|---|---|---|
| **Salbotics Explorer 6** (rover 2A): six wheels, rocker-bogie with knees, 4 steered corners | Sizing, contact, parts list, drive board PCB and firmware, CAD, knees, dampers, brain firmware, stuck ladder, quote pack, draft manual: done | **CP-R12** bench build and test (`BENCH_2A.md`), after ordering (`ORDER2.md`, `QUOTE2_REQUEST.md`) |
| **Salbotics Gecko** (crawler 2B): magnetic wall crawler, placed by hand on a tether | Adhesion, wheels or tracks, floor to wall, decision gate, CAD, parts list, brain firmware, draft manual, magnetic-wheel study: done | **CP-B4** magnet pull rig, **CP-B5** bench build and wall test (`BENCH_2B.md`), after ordering (`CRAWLER_ORDER.md`, `CRAWLER_QUOTE.md`) |

## Owner decisions this stage (D-027 to D-037)

- **Two robots, one brain:** the ESP32-S3 carrier, the phone, the firmware and the FYP guide are shared (D-027).
- **Budget:** reported, not gated, while the concepts are made to work. Cost is cut afterwards (D-029 note).
- **Explorer 6 (rover 2A):**
  - body: 2 mm aluminium (D-033, was 1.5 mm steel), a 500 mm track, steering lock +/-60 deg (D-028, D-029, D-039);
  - 7 mm knuckles (D-043, was 6 mm), stiffer heads and box tube arms (D-034, D-035); arms judged on keeping 3 mm of every running
    gap at 3 g (D-036); pockets cut from the 2D topology maps (CP-M4 to CP-M6);
  - no mass target: the 37D 70:1 motors kept (the 25D failed the 20 deg slope continuous-load rule), 3 mm heads, a
    1.5 mm deck, 170 g wheels in the sums; the mass is reported (D-037);
  - belly lift: a knee in each rocker, on L16 actuators with pots, driving at mid-stroke;
  - dampers with the springs removed (D-029);
  - no hop module for now (D-030);
  - customer name Salbotics Explorer 6, with its own manual (D-031).
- **Gecko (crawler 2B):**
  - about 1.2 kg;
  - a magnet plate first, keeping the bay for a fan later;
  - four 60 mm wheels;
  - placed on the wall by hand;
  - customer name Salbotics Gecko (D-032).

## Numbers to confirm on the bench

| What | The sums say | Why it matters |
|---|---|---|
| Explorer 6 mass | 12.04 kg (steering clamps +58 g, D-051; v1.1 floor sensors +44 g, CP-N6; D-039 full-rule pivots, bogie hubs and kingpins; no target since D-037: 3 mm heads, 1.5 mm deck, 170 g wheels; 37D 70:1 kept) | motor margin x1.39, slope 5.69 of 10 kg.cm continuous, run time 6.1 h, tipping 57 deg |
| Knee actuator force | 107.4 N of 200 N | the L16 class (D-029 correction) |
| Knee stroke time | 6.25 s | the knee estimate and the inchworm's roll speed |
| Servo scale | 11.1 us per deg | corner angles: spin 46 / 43 deg |
| Bogie damper | 2,952 N.s/m at a 17.5 mm arm | soft landing off a kerb |
| Gecko magnet pull at 5 mm | 60.6 N (needs 50.8 N) | everything on the wall; the 60 % leakage factor is a guess |
| N20 torque and the N52 price | 2.4 kg.cm; about RM 25 each | climbing margin x2.31; cost |

## Simulation phase (D-040, 2026-12-02 to 2026-12-08)

Hardware on hold; the robot, its firmware and its guards were checked in simulation instead. One comparison table:
`E6_SIM_SUMMARY.md`.

- **Done:** I/O list, safety (hardware e-stop D-042), commissioning and flowcharts; MuJoCo model from the CAD
  (CP-V9) and engineering checks (CP-V10); the real firmware driving the MuJoCo robot (CP-V11, SIL); ROS 2 Jazzy +
  Gazebo on WSL (CP-V12); Explorer 6 driven from ROS 2 in Gazebo (CP-V13); the four surface setups and every guard
  checked on four Gazebo worlds, 9 of 9 cases (CP-V14).
- **Agrees with the paper:** standing wheel loads (within 17 %), speed caps, tilt warning and hold, the Kerb gate,
  the obstacle stop's trip point, odometry within 30 mm, the knees' stroke time.
- **Changed by the simulation:** the obstacle gap counts the 145 mm the tyres sit ahead of the lasers; the floor
  rule's knees-down line (0.45 m) and a 0.15 m/s cap with the knees under 400 (F5); parking on a slope holds the
  wheels' counts; speed-loop gains kp 0.2, ki 2; Flat warning 12 deg; Kerb touch 2.5 A.
- **Open for the owner:** H10 (the robot runs away down 20 deg after an e-stop), the kerb drop (9.2 to 21.8 times
  static against the 3 g rule), F3 (the kerb climb works in MuJoCo, not in Gazebo), F4 (a ramp's foot reads as the
  kerb touch).

## Known limits (stated, not hidden)

- **Explorer 6:**
  - A 150 mm kerb from a slope steeper than 13.7 deg lifts its front wheels (CP-R2).
  - The bogie's front-down stop is 38 deg, not 55 (CP-H3): the middle motor would sweep the cables at the pivot tube's end.
  - The harness (560 g in the sums) is calculated on assumed wire masses; every route is drawn straight between clips.
  - Margins at 12.04 kg (D-043, 10 % target, met except the rear arm pivot, accepted in D-052): knuckle 7 mm, 0.623 of 1 mm; bogie bolt titanium, neck 177.9 of 415 MPa; bearings: arm pivots 1.64 rear and 1.65 front (4.6 kN 61905), bogie 6201 1.72 and kingpin 608 1.74 (pairs 1 mm wider); rule 1.5.
  - The knees have their own channels and read their pots (D-041, on paper: the drive board is not made).
  - The self-test (`test`) checks each wheel's direction and encoder, not the steering or the knees.
  - Simulated only: the kerb climb (simulators disagree), stopping distance (120 mm in MuJoCo, about 30 mm in
    Gazebo), the slope runaway after an e-stop (H10, open).
- **Gecko:**
  - It cannot drive itself from the floor onto a wall (CP-W3).
  - A self-climbing version would need magnetic wheels: 1.5-2.2 kg and bigger motors (CP-B7).
- **Firmware:** one full host-test run in this stage showed a single failure that three re-runs did not repeat:
  treat it as a runner hiccup unless it comes back.

## Next, when the parts arrive

1. Order the parts and the shop-cut parts (the order lists and shop requests are kept outside this repository).
2. Explorer 6 first (CP-R12): stage by stage with `BENCH_2A_STAGES.md` (tools and rigs: `E6_BENCH_KIT.md`), the harness from `E6_WIRING.md`,
   readings into `bench_2a_results.json` (`bench_results.py`), then `BENCH_2A.md`.
3. Gecko: the magnet rig (CP-B4) before the build (CP-B5).
4. Then the drive-board revision for the knees, and the price-down pass (generic motors, batch prices).
