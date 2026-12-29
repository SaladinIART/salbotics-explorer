# Explorer 6 safety: hazards, safe states, stop layers, e-stop (CP-V3, D-042)

Internal page. Written before any logic changes (D-040): the operation and motion flowcharts (CP-V5, CP-V7) and the
firmware (CP-V8) follow it. Every number is labelled; the e-stop's ratings are checked by `e6_estop.py`
(`e6_estop.json`), the timings against the firmware by `base_station/tests/test_e6_safety.py`.

The robot: 11.98 kg (Calculated, CAD), six wheels at up to 0.50 m/s (Calculated: 73.5 rpm on 130 mm wheels,
`sim/out/rover2_check.json`), two knee actuators rated 200 N (Supplier-published, Actuonix L16), four steering servos,
a 3S2P Li-ion motor pack (9.0-12.6 V, 20 A fuse) and a 2S control pack for the brain. It is a teaching and research
robot, not a certified machine: this page uses the ideas of machine safety (hazard list, stop categories, restart
interlock) at the level a 12 kg robot at walking speed needs. The e-stop is single-channel and not a certified
safety function.

## 1. Hazard list

Severity (S): 1 minor (bruise, light pinch), 2 moderate (cut, burn or pinch needing first aid; robot damaged),
3 serious (injury needing medical care, fire). Likelihood (L): 1 unlikely, 2 possible, 3 likely. Risk = S x L:
1-2 low, 3-4 medium, 6-9 high. "Before" is without the control; "after" with it.

| ID | Hazard | Cause | S | L | Before | Control | S | L | After | Checked by |
|---|---|---|---|---|---|---|---|---|---|---|
| H1 | Moving wheels catch fingers, hair or a loose cable | hands near a turning wheel; wheel-to-body gap | 2 | 2 | 4 | wheels off the ground on the bench until stage 8; software STOP; e-stop; speed cap 0.50 m/s | 2 | 1 | 2 | bench rules, S8.8 |
| H2 | Pinch at the rocker pivot, bogie pivot and balance bar | the suspension moves as the robot drives or is lifted | 2 | 2 | 4 | no hands in the linkage while it is powered; lift by the body only; motion only on command | 2 | 1 | 2 | manual 2.3 |
| H3 | Pinch between a knee and the body or rocker | a knee moves (200 N rated, 8 mm/s) | 2 | 2 | 4 | knees move only on a target (hold at power-up); 3 knee stops (DRIVE_BOARD.md 6); slow actuator; e-stop | 2 | 1 | 2 | host tests (CP-V2c), S7.5 |
| H4 | Pinch at a steering corner | a servo swings the corner (about 2.6 kg.cm needed, MG996R) | 1 | 2 | 2 | servos limp until the first Drive frame; e-stop | 1 | 1 | 1 | host test (CP-R8) |
| H5 | Runaway: the drive board's firmware hangs with the wheels at their last duty | a firmware fault or a brown-out lock-up on the RP2040 | 2 | 2 | 4 | **new for CP-V8:** RP2040 hardware watchdog (a hang resets it; the PWM pull-downs then brake the wheels); e-stop | 2 | 1 | 2 | CP-V8 host test, bench |
| H6 | Runaway: the brain hangs or its link to the drive board breaks | firmware fault, J18 cable | 2 | 2 | 4 | drive board watchdog: no Drive frame for 100 ms, wheels braked, knees off | 2 | 1 | 2 | host test (CP-R8), S7.6 |
| H7 | Runaway: the phone, a program or ROS 2 stops sending | Wi-Fi drop, app closed, node died | 2 | 2 | 4 | drive commands (`rc`, `vel`) must repeat within 300 ms or the robot stops | 2 | 1 | 2 | host tests (CP-P9) |
| H8 | Runaway: a wheel's encoder reads backwards or not at all | swapped encoder wires, a broken encoder | 2 | 2 | 4 | 3 A current clamp; wheel stall stop (no counts, 0.5 s, CP-V2c); **new for CP-V8:** measured speed opposite to the command for 0.5 s stops that wheel; bench S2.2 checks every direction | 2 | 1 | 2 | S2.2, CP-V8 |
| H9 | The robot tips or rolls over | too steep a slope or kerb, sideways on a slope | 2 | 2 | 4 | tipping needs 56.7 deg (Calculated); tilt guard stops at 30 deg (IMU); kerb refused when already tilted over 13.7 deg; surface setups (CP-V7) | 2 | 1 | 2 | CP-V7, CP-V10 |
| H10 | The robot rolls away after the e-stop on a slope | the e-stop cuts the drivers, so the wheels coast (D-042) | 2 | 2 | 4 | on a slope use STOP first (it brakes); the e-stop is for emergencies; coast distance and roll-from-rest measured (CP-V10, S8.12) | 2 | 1 | 2 | CP-V10, S8.12 |
| H11 | Battery fire | a damaged, over-charged or over-discharged Li-ion cell | 3 | 1 | 3 | a protection board (BMS) on each pack; firmware pack-low stop at 9.6 V; the battery rules in section 5 | 3 | 1 | 3 | section 5 |
| H12 | Short circuit, wires overheat | a chafed cable, a tool across terminals | 3 | 2 | 6 | 20 A fuse on the drive board; 3 A PTC on the servo supply; 1 A fuse on the e-stop coils; the pack's BMS for the lead before the fuse; sleeved cables, 3 mm clearance to moving parts (CP-H3) | 3 | 1 | 3 | S1.4, S8.5 |
| H13 | Stored energy: the body drops when the knees let go | power cut with the body on raised knees | 2 | 1 | 2 | the L16's lead screw holds without power (Assumption: to be measured, S8.11); the knees never move at power-up; no hands under the body | 2 | 1 | 2 | S8.11 |
| H14 | Burns from a hot motor, driver or actuator | a stall held for a long time | 1 | 2 | 2 | 3 A clamp; wheel stall stop 0.5 s; knee progress stop 1 s; IR thermometer checks on the bench | 1 | 1 | 1 | BENCH_2A.md |
| H15 | A knee keeps running when the I2C bus to the servo board fails | the PCA9685 keeps its last output | 2 | 1 | 2 | the knee stops at its own mechanical end (inside its range); **new for CP-V8:** a failed PCA9685 write is a fault and the brain stops; e-stop | 2 | 1 | 2 | CP-V8 |
| H16 | Unexpected restart after a stop or when power returns | a phone still holding "forward", a script still running | 2 | 2 | 4 | hardware: e-stop latches, power needs RESET (K2 hold-in); software: reset needed at power-up and whenever motor power returns (D-042, CP-V8) | 2 | 1 | 2 | S8.9, S8.10 |
| H17 | Lifting strain, dropped robot | 11.98 kg carried by one hand | 2 | 2 | 4 | both hands under the body, switch off first; never lift by an arm or a wheel | 2 | 1 | 2 | manual |
| H18 | It drives into a foot, a pet or a person behind it | the lasers look ahead, level: low things and everything behind were not seen (gaps B1, B3) | 2 | 3 | 6 | **v1.1 (CP-N4):** in Flat the floor sensors stop it for things of 50 mm and up; reverse is watched and held to 0.25 m/s; teaching rules (1 m away, look behind). In Slope, Rough and Kerb a low thing gives only a message, so **learners drive only in Flat**; there only the supervisor drives, with everybody clear (Owner, 2026-12-28) | 2 | 1 | 2 | Simulated (CP-N5) and a rule people must follow; **the real sensors are not tried** |
| H19 | It drives off a stair or a table | nothing looked for a floor edge (gap B2) | 3 | 2 | 6 | **v1.1 (CP-N4):** stops before a floor edge in every setup; teaching rules (2 m from stairs, never on a table) stay | 3 | 1 | 3 | Simulated (CP-N5); **the real sensors are not tried** |
| H20 | It rolls back on a slope after a fault stop, or because motors are dead | a dead motor cannot brake or hold; the wheels were only braked while waiting for `reset` | 2 | 2 | 4 | the wheels hold their place after a fault stop; dead motors are named, and with 4 or more it does not drive (`motor_check.h`); block the wheels ([what to do](manual_e6/what_to_do.md)). **Not covered:** with 4 or more dead it can roll away on 20 deg even after STOP, so nobody stands below it | 2 | 1 | 2 | Simulated (E6_GAPS B5); **not tried on hardware** |

**H18 is 2 only with both controls:** the four floor sensors fitted and bench-checked (S5.10 to S5.13), **and** the
[teaching rules](manual_e6/teaching_rules.md) followed: learners only in Flat (Owner, 2026-12-28, D-048). Outside Flat the firmware still only
warns, and nothing in it keeps a learner in Flat. Without the sensors, or if a learner drives in another setup, H18 is 4 or more, over this page's limit of 3.

Not a hazard here: the VL53L0X lasers are Class 1 (Supplier-published, ST).

## 2. Safe state of each part when motor power is cut

Motor power is cut by the e-stop, the main switch, the fuse or a flat pack. The brain and the drive board's logic stay
on (control pack, D-025).

| Part | What it does | Why | The simulation must confirm (CP-V10) |
|---|---|---|---|
| Wheels | coast; only gearbox drag | the MDD3A drivers need the motor supply to brake | stopping distance from 0.50 m/s on flat ground; whether the robot rolls from rest on the Slope setup's steepest slope, and how far it rolls from 0.50 m/s there |
| Steering | limp | the 6 V servo supply is fed from the motor pack | the heading change while the robot coasts with limp corners |
| Knees | hold where they are | L16 lead screw (Assumption) | the knee force with the body at rest on raised knees (106.8 N worst, Calculated) against the L16's holding force (bench S8.11) |
| Drive board | stays on; reports the pack under 5 V | powered from the brain over the link (D-025) | - |
| Brain | stays on; "motor power off", reset needed | control pack (D-025) | - |

CP-V10 results (Simulated, `E6_SIM_CHECKS.md` section 5): wheels: 234 mm from 0.50 m/s on the flat; on the 20 deg
slope they do **not** stop: from rest 408 mm in 1 s, from 0.25 m/s 655 mm in 1 s (H10 open). Steering: the heading
turns 18-35 deg while coasting in the tightest arc on the flat. Knees: up to 144 N on the L16 (rolling back off the kerb).
On the slope some simulated starts stop by themselves, because the limp front wheels turn outwards and plough. **Never count on that:** it
depends on small wheel angles and friction, so the worst of several starts is what counts (Owner, 2026-12-29).

When the **control pack** is cut (brain off): the drive board loses its 5 V; the RP2040 stops, the 10 k pull-downs hold
every driver input low (braked while the motor pack is on), and the PCA9685 loses power (knees stop, servos limp).

## 3. Stop layers

Stop categories as IEC 60204-1 names them: **0** power removed at once; **1** controlled stop, then power removed;
**2** controlled stop, power left on.

| Layer | Trigger | What stops | Category | Reaction (Design unless marked) |
|---|---|---|---|---|
| Hardware e-stop | mushroom pressed (or a coil wire, F2 or K2 lost) | motor pack cut by K1: wheels coast, steering limp, knees hold | 0 | relay release about 20 ms (Assumption), then the coast |
| Software STOP | Enter on the console, STOP on the phone, `stop`, a program's stop | wheel targets 0 (slowed under the 3 A clamp, then braked), steering holds, knees hold | 2 | next Drive frame (10 ms) plus the drive board's scan (10 ms), then the deceleration |
| Guards | obstacle (lasers), tilt 30 deg, tipped 60 deg, pack low, stuck | as software STOP | 2 | as software STOP |
| Lost sensor (E6_GAPS A4, A5, 2026-12-25) | a laser found at start-up, or the tilt sensor (IMU), gives no believable reading for 0.25 s (Design) | as software STOP, then no motion before `reset`. After a lost laser, `reset` lets a person drive on without it; after a lost IMU, `reset` is refused until it answers | 2 | 0.25 s, then as software STOP. Rules confirmed by the owner, 2026-12-25 |
| Floor sensors (v1.1, `grid on`; CP-N4, D-048) | floor edge, low thing in Flat, wall behind, or a floor sensor lost, covered or missing | as software STOP. At an edge only straight back is allowed; after a lost sensor `reset` allows 0.15 m/s that way; reverse 0.25 m/s at most, forwards 0.10 m/s in strong daylight | 2 | about 0.2 s (Simulated). Not in v1.0; the owner kept the "unsure" and daylight rules on 2026-12-28 (D-048) |
| Drive board faults | kWheelStall, kKneeFault | the stalled wheel / both knees, at once on the drive board; **new for CP-V8:** the brain then stops everything (software STOP) and shows why | 2 | wheel stall 0.5 s (Owner, D-041); knee stops 30 ms to 1 s |
| Link: brain to drive board | no Drive frame | wheels braked, knees off, servos hold; if the brain itself was late while moving, it says for how long afterwards | 2 | 100 ms (kTimeoutMs) |
| Link: drive board to brain | no Status frame | brain software STOP, "drive board not answering" | 2 | 200 ms (kLinkLostMs) |
| Link: phone, program, ROS 2 | `rc` or `vel` not repeated | software STOP | 2 | 300 ms (kRemoteHoldMs) |
| Drive board hang | firmware stops running | **none today**; **new for CP-V8:** RP2040 watchdog resets the board, pull-downs brake | 0 then braked | watchdog time set in CP-V8 (about 50 ms) |
| Motor power off (D-042) | Status pack_mv under 5 V | brain software STOP, motion refused until reset | - | 10 ms after the reading (CP-V8) |
| Power-up | brain or motor power comes on | nothing moves: knees hold, servos limp until the first frame, reset needed (CP-V8) | - | - |

**Restart (D-042):** after any e-stop, power returns only with the hardware RESET button. After RESET, and at every
power-up, the brain still refuses motion until `reset` on the console or Reset on the phone page (CP-V8). PLC view:
the restart interlock after an e-stop, in hardware and in software.

## 4. The e-stop (D-042)

With the optional map pack fitted (D-049), its lidar module **stays on** when the e-stop is pressed, like the brain; the main switch turns it off. It has no
wire to the motors or to this circuit's nodes A and B ([E6_MAP_PACK.md](E6_MAP_PACK.md)).

```
pack + -- main switch (20 A DC) -- K1 contact 30-87 -- XT60 -- drive board J1 (F1 20 A, motor bus)
pack + -- main switch -- F2 1 A -- E-stop NC -- node A
node A -- RESET (NO) -- node B          node A -- K2 NO contact -- node B   (hold-in)
node B -- K2 coil -- GND                node B -- K1 coil (86-85) -- GND    (1N4007 across each coil)
```

- **Press:** node A opens, both coils drop, K1 cuts the motor pack. The e-stop breaks only the coils' 0.18 A
  (Calculated), so a small panel e-stop is enough: its contacts never carry the motor current.
- **Twist out:** node A closes, but K2's contact is open and RESET is not pressed: nothing comes back.
- **RESET:** both coils pick up; K2's own contact holds them after RESET is let go.
- **Why a second relay (K2):** a hold-in taken from K1's switched side (87) would be held live by the drive board's
  bulk capacitors (940 uF, Design) for a moment after the press, so an e-stop twisted out quickly could re-close K1
  without RESET. K2's hold-in is fed from the supply side, through the e-stop.
- **Fail-safe:** a broken coil wire, a blown F2, a dead K2 or a flat pack all leave the motor power off.
- **Not covered:** K1's contact welding shut. Nothing senses it, so the **daily e-stop check** (section 5) finds it.
- **Sense (D-042):** the brain sees "motor power off" from the drive board's INA219 (pack_mv under 5 V): no new pin;
  GPIO 47 stays free. It cannot tell the e-stop from the main switch, and it does not need to: both mean "stopped,
  reset needed". While the wheels coast, their back-EMF can hold the bus up for a moment, so the brain may see it a
  little late; the relay has already cut the power.
- **Places (D-042):** e-stop on the fixed deck at the rear (not the battery hatch, so opening the hatch never pulls its
  wires), seen and reached from above and behind; RESET on the rear wall beside the motor switch, where a hand will not
  press it by accident; K1 and K2 inside the tray near the motor switch. Drawn in the CAD (CP-V3a): the e-stop at x -118, y -75 with a **30 mm head** (a 40 mm head would overlap the battery hatch and stop it lifting off), the tray lip cut back under its ring nut; RESET at y -83, z 225; the relays on the floor in the rear right corner; a 60 mm x 80 mm space above the head kept clear over every arm and corner pose.

Rating checks (`e6_estop.py`, part values are Assumptions typical of each part class: confirm on the bought parts):

| Check | Have | Need |
|---|---|---|
| K1 contact against the main fuse | 40 A | 20 A |
| K1 contact against all six wheels at their limit | 40 A | 18 A |
| E-stop contact against both coils | 1 A | 0.18 A |
| RESET contact against both coils | 0.5 A | 0.18 A |
| K2 contact against both coils | 10 A | 0.18 A |
| F2 against both coils (twice) | 1 A | 0.36 A |
| K1 picks up at the pack-low cut-off (9.6 V) | 9.6 V | 8.0 V |
| K2 picks up at the pack-low cut-off (9.6 V) | 9.6 V | 9.0 V |

Below the 9.6 V cut-off RESET may not pick K2 up: power stays off, the safe side. Once latched, K2 holds far lower.

## 5. Battery and bench rules

The bench rules are in [`BENCH_2A_STAGES.md`](BENCH_2A_STAGES.md) (its header): current-limited supply with the limit
set before the output is on; each stage gated on the one before; wheels off the ground until stage 8; safety glasses
for stalls; packs on charge never left alone. First power-up of the robot is stage 7 (bench supply, 12 V, 2 A limit, a
hand on the switch); the first time on the pack is stage 8 with the e-stop in reach. In addition:

- **Charging:** a balance charger set for Li-ion at the pack's cell count, on a non-flammable surface (tile or a
  fire-resistant bag), in sight. Never charge a pack that is swollen, dented, hot, wet or was in a crash.
- **Storage and transport:** packs at about 3.7-3.8 V a cell for storage; main switch off and the e-stop pressed for
  transport; packs out of the robot if it travels in a car.
- **Each use:** the **daily e-stop check** before driving: wheels in the air, `wstep 30 2000`, press the e-stop: the
  wheels must lose power at once; twist it out: nothing may restart until RESET (and `reset`). A fail means K1 or the
  wiring is faulty: do not drive.
- **Working on it:** main switch off and the e-stop pressed before a hand goes into the linkage or the tray.
- **Damage:** a cell that was shorted, punctured or overheated is taken out, kept outside on a non-flammable surface for
  a day and recycled, never reused.

## 6. Handed on

- **CP-V3a (CAD):** done: e-stop, RESET, K1, K2 drawn; deck and rear-wall holes; the cables cut; mass +106 g (robot 11.83 kg; 11.77 kg after the titanium bogie bolt, D-043).
- **CP-V7:** the Slope setup tells the operator to use STOP first on a slope (H10); the wheel stall time per setup.
- **CP-V8 (firmware):** motor-power-off state and the software reset (console and phone); RP2040 hardware watchdog
  (H5); speed opposite to the command stops a wheel (H8); a failed PCA9685 write is a fault (H15); the brain stops
  everything on kWheelStall or kKneeFault (section 3).
- **CP-V10 (simulation):** done 2026-12-06 (`E6_SIM_CHECKS.md`, Simulated). H10 is **open**: on the 20 deg slope the
  coasting robot rolls from rest (408 mm in the first second, over 2 m/s after 3 m); a dynamic brake (motors
  shorted when K1 drops) only slows it to about 0.1 m/s; the owner's preferred direction is below. H13: the knees see up to 144 N
  rolling back off the kerb after an e-stop (more than the 106.8 N at rest); S8.11 checks the L16 against it.
  Flat coast from 0.50 m/s: 234 mm (117-468 mm with the gearbox drag x2 to x0.5).
- **H10, preferred direction (Owner, 2026-12-25; not a design decision yet, no D-number):** a mechanical holding brake
  that a **spring applies and power releases**, so losing the motor power for any reason makes it grip. **H10 stays
  open** until a brake is chosen, built and tested; nothing is bought while the hardware is on hold.
  - Holding torque on 20 deg at 11.98 kg, shared by six wheels: 0.43 N.m a wheel, about 6.2 mN.m at each motor shaft
    before the 70:1 gearbox (Calculated; gearbox losses ignored, no safety margin). Fewer brakes must each hold more.
  - To check first: room on the motor (the encoder may be using the rear shaft), mass, release current, and what
    releases it with K1.
  - Proposed step before it (not decided): short the motors when K1 drops. It needs no brake parts, but it only slows
    the robot: 0.31 m in 3 s, where coasting passes 3 m, from rest on 20 deg (Simulated).
  - Until then: STOP first on a slope, wheel chocks when parked, nobody below the robot, a safety rope on slope tests.
- **Board routing (after the hold):** a 1 M pull-down on each knee pot wiper, so an open wiper is caught at rest too
  (DRIVE_BOARD.md section 6).
