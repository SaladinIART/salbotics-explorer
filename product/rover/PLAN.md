# Modular steel robot kit ("rover", working name): plan

> Costs in this plan are **estimates** from supplier list prices on the dates shown (see `NOTICE.md`), not quotes or sale prices.

Decision: D-021 (2026-11-09).
Working name only. Never use "TorqueLab" or a public product name until it is chosen and MyIPO-checked.

**Product:** one standard 2 mm mild steel 4-wheel body (ESP32-S3, 2S 18650 with cells bought locally) plus add-on
packs: line follower first, remote control, forklift, legs last. Users: FYP, polytechnic and university students.

**Defaults set by Claude, confirmed by the owner 2026-11-09 (CP-1):**
- Wheels: 4 rubber wheels about 65 mm on 25 mm-class geared motors with encoders, skid steering. Mecanum wheels are a
  possible later pack.
- One mounting hole grid on the top and front of the body, so every pack bolts to the same holes.
- Work lives in this repo: `product/rover/` (plan, BOM, manual), `cad/rover/` (FreeCAD scripts),
  `firmware/rover/` (ESP32-S3 code).

Rule: one checkpoint per run, then stop for approval (owner's CLAUDE.md).

### CP-1: Base requirements and sizing
- Goal: write the base body's spec as data and size the motors, battery and regulator by calculation.
- Acceptance criteria:
  - `cad/rover/rover.json`: body size, wheel and motor, battery, ESP32-S3 and board positions, pack hole grid,
    material table (2 mm mild steel; aluminium and acrylic for later), target masses.
  - `sim/rover_sizing.py` with tests: mass budget, wheel torque for 0.5 g acceleration and a 15° ramp with a 300 g
    forklift load, motor current, run time on 2 x 2,500 mAh cells, regulator peak current. Every number is labelled.
  - Owner confirms the defaults above.
- Recommended model: opus-4-7 medium
- Token estimate: about 50k (approximate)
- Status: done 2026-11-09; owner confirmed the defaults the same day
- Model used: opus-5.5 (Claude Code)
- Results (`sim/out/rover_sizing.json`, Calculated from Assumptions; 7 tests in `base_station/tests/test_rover_sizing.py`):
  - Mass: steel body about 1,214 g; base about 2.0 kg; with line follower 2.05 kg; forklift with 300 g load 2.6 kg.
    Same body in 3 mm aluminium 626 g, in 3 mm acrylic 276 g.
  - Turning on the spot is the hardest case for every configuration (not the 15° ramp). It needs wheelbase <= track:
    150 mm wheelbase / 200 mm track = 0.75.
  - Motor to buy (CP-4): at least 4.6 kg·cm stall torque and 210 rpm no-load at 7.2 V, about 2.5 W peak output
    each. A 12 V motor run on 2S loses about 40 % of its torque and speed, so look for a 6 V winding or check the
    12 V table at 7.2 V.
  - Power: peak about 8.2 A if all 4 motors stall (stall current 2 A each is an Assumption), so a 10 A fuse, a 2S
    protection board and cells rated at least 10 A continuous. The 5 V 3 A logic regulator runs at about 10-20 %.
  - Run time on 2 x 2,500 mAh: about 3.7-4.6 h per charge (duty Assumption).
  - Forklift static tipping margin 5.7 with 300 g at 100 mm ahead of the front axle (lift height not included).

### CP-2: Base body CAD (2 mm steel)
- Goal: FreeCAD model of the body as bent sheet-metal parts, with motors, wheels, battery and boards placed.
- Acceptance criteria: no overlaps; bend radii and minimum flange lengths valid for 2 mm mild steel; mass and centre of
  mass from CAD within 10 % of CP-1; pack hole grid matches `rover.json`; render and 3D viewer data.
- Recommended model: sonnet-4-6 high
- Token estimate: about 90k (approximate)
- Status: done 2026-11-09
- Model used: opus-5.5 (Claude Code)
- Results (`cad/rover/build_rover.py`, `cad/rover/out/rover_checks.json`, `cad/rover/README.md`):
  - Tray (one bent sheet, 994 g) + top deck (523 g); bends inner radius 2 mm, flanges 18-45 mm, holes at least
    6.0 mm from bends; no overlaps; pack grid 20 mm (73 deck holes); ground clearance 16 mm (lowered from 18 mm so
    the motors clear the floor bend).
  - Mass: CP-1's estimate was 25 % light on the body (1,214 g vs 1,516 g CAD), so the robot was 15.8 % over. Fixed by
    feeding the CAD mass back into the sizing: CAD and sizing now agree within 0.5 %. New motor requirement:
    at least 5.1 kg·cm stall and 210 rpm no-load at 7.2 V (was 4.6 kg·cm).
  - Centre of mass within 1.2 mm of the middle.

### CP-3: Quote pack for steel shops
- Goal: everything a Malaysian shop needs to quote: flat patterns and a drawing.
- Acceptance criteria: DXF flat pattern per part; PDF drawing with bend lines, bend directions, hole sizes,
  tolerances, material and finish (powder coat or zinc); quote request text for 1, 10 and 50 sets. Owner sends it to at
  least 3 shops (Lasertec, Toyomi, Oh Tung Sang, Sunlink, Kitsumetal).
- Recommended model: sonnet-4-6 medium
- Token estimate: about 50k (approximate)
- Status: files done 2026-11-09; waiting for the owner to send them to 3 shops (2026-11-15: QUOTE_REQUEST.md now also asks for the forklift pack's 5 steel parts and the off-road pack's 4, as two optional packs at 1 / 10 / 50, in English and Malay; the off-road deck cover got its own flat pattern, `deck_cover_flat.dxf`; `test_quote_request_lists_every_pack_part`)
- Model used: opus-5.5 (Claude Code)
- Results (`cad/rover/quote_pack.py`, `cad/rover/features.py`, `cad/rover/out/quote/`, `product/rover/QUOTE_REQUEST.md`):
  - `tray_flat.dxf` (flat 292.7 x 275.3 mm, 88 cut-outs, 6 bend lines on layer BEND) and `deck_flat.dxf`
    (210 x 164 mm, 87 holes); both re-imported in FreeCAD at the right size.
  - `rover_steel_drawing.pdf`: tray flat pattern with bend lines and directions, cut-out table and notes (material,
    finish, tolerances, K = 0.38, gooseneck question); deck; bent sections with outside dimensions.
  - `tray.step`, `deck.step` for shops that unfold themselves.
  - Flat mass within 0.7 % of the CAD mass. Holes and slots now come from one shared list (`features.py`) used by
    both the 3D CAD and the flat patterns.
  - Quote request in English and Malay, for 1, 10 and 50 sets, powder coat and zinc priced separately, with a log
    table for replies.
  - Before sending: check the motor screw spacing (17 mm) and boss hole (8 mm) against the motor chosen in CP-4.

### CP-4: Electronics and power BOM
- Goal: the base's electronics, priced from Malaysian sellers.
- Acceptance criteria: BOM with seller, price and date for each part; wiring diagram; power path (2S cells, protection
  board, fuse, switch, 5-6 V regulator, motor drivers).
- Recommended model: sonnet-4-6 medium
- Token estimate: about 50k (approximate)
- Status: done 2026-11-09 (steel price is a RM 250 placeholder, Assumption)
- Model used: opus-5.5 (Claude Code)
- Results (`product/rover/bom.csv`, `product/rover/BOM.md`):
  - 20 lines with seller, ships-from, price and date (Cytron, Shopee, Lazada, 9 Nov). Total about RM 688.54 including
    the RM 250 steel placeholder (estimate).
  - Motor: JGA25-370 6 V 170 rpm with encoder, RM 29.48 (estimate 8.3 kg·cm stall, 204 rpm at 7.2 V; firmware caps
    the average motor voltage at 7.2 V). One 6 V 280 rpm bought to compare at CP-9.
  - Power path (2S cells, 15 A protection board, 10 A fuse, switch, 2 x MDD3A, LM2596 5 V, battery divider) and
    ESP32-S3 pin map in BOM.md. Encoders on 3.3 V.
  - CAD change: motor screw holes are now 6 mm slots and the boss hole 9 mm, because no datasheet confirmed the
    motor's screw spacing; steel can be ordered before the motors arrive. All CAD checks still pass.

### CP-5: Market check (kept outside this repository)
- Status: done 2026-11-09. The market and pricing work is kept outside this repository.

### CP-6: Prototype buy list (owner)
- Status: buy list made 2026-11-09, final pack 2026-11-13; the order list and its totals are kept outside this
  repository. The two vague cable lines became the parts to make the cables in `cables.csv` (JST-XH set, Dupont
  housings, JST-PH motor plugs, XT30 lead, IDC socket, spades, 18/24/26 AWG wire, pin and ferrule crimpers); the
  inline fuse holder was dropped (the fuse holder is on the carrier, F1). The carrier PCB waits until the LM2596
  legs, DevKit rows and XT30 polarity are checked on real parts.
- Model used: opus-5-5 (list); opus-5.5 (final pack)

### CP-7: Base firmware and self-test
- Goal: ESP32-S3 firmware for driving, encoders and a self-test the manual can use.
- Acceptance criteria: drive and encoder code; serial test console; self-test that checks each motor and encoder and
  the battery voltage and prints PASS/FAIL with the expected range; host tests; safe stop on low battery or lost link.
- Recommended model: sonnet-4-6 medium
- Token estimate: about 60k (approximate)
- Status: done in code (2026-11-10); not run on a board yet (parts not ordered). The ESP32-S3 build passes in CI
  (`pio run -e rover`, commit d8582b0). CP-8 fixed two console messages (battery state shown at boot; true voltage
  shown at switch-on) and added a test.
- Model used: opus-5-5
- Results ([`FIRMWARE.md`](FIRMWARE.md), `firmware/lib/rover_core/`, `firmware/src/rover/main.cpp`, env `rover`):
  - 50 Hz scan: battery -> encoders (4 hardware pulse counters, 4 counts per pulse) -> console -> self-test or
    drive -> safety gates -> MDD3A PWM at 20 kHz. Motor voltage capped at 7.2 V from the measured battery voltage;
    0.5 s soft start; stops are immediate.
  - Console: status, watch, test, drive, motor, rc, zero, cal, stop; Enter on an empty line stops.
  - Safe stop: battery cut-off 6.4 V for 2 s (latched until 7.0 V), no battery, command time over, lost link
    (no `rc` for 300 ms).
  - Self-test: battery at rest, each wheel forward and reverse at 3.6 V (60-140 rpm, Assumption), battery sag;
    PASS/FAIL line with the expected range and a fix for each fault (wrong wheel, backwards, crossed, no counts,
    too slow/fast, weak battery).
  - Counts per wheel turn measured by hand turn (`cal`), saved in the board; default 1,496 (Assumption).
  - 38 host tests in 4 groups (`test_rover_*`), including a simulated robot with each wiring fault; pass under
    g++ 11 with address and undefined-behaviour sanitizers.

### CP-8: Manual chapters 1-3
- Goal: the first lessons: build the body, first power-up, motor and encoder test.
- Acceptance criteria: each chapter = lecture (why), build steps with pictures from CAD, test with expected readings,
  fault cards; reviewed against CP-2 and CP-7 outputs.
- Recommended model: sonnet-4-6 medium
- Token estimate: about 60k (approximate)
- Status: done as a draft (2026-11-10); nobody has built from it yet (CP-9 does).
- Model used: opus-5-5
- Results ([`manual/`](manual/README.md)):
  - Chapter 1 build the body (steps 1-3, rolling chassis about 1.45 kg), chapter 2 wiring and first power-up
    (steps 4-6, power path, pin table, power-up checks one at a time with meter readings, flashing), chapter 3 motor
    and encoder test (PWM and quadrature, hand-turn encoder check, `cal`, self-test, predicted vs measured drive
    of 0.65 m, lost-link demo). Each has why, parts, steps, a test table and fault cards.
  - 9 pictures drawn from the CAD (`cad/rover/render_steps.py`): one per assembly stage plus the foot and column
    joints pulled apart. The CAD now writes `out/parts_map.json` for it.
  - Review against CP-R1/R3 and CP-7 is a test: `base_station/tests/test_rover_manual.py` (18 checks: parts per
    step vs the CAD joints, pin table vs `rover_config.h`, test ranges vs the self-test, console commands and
    quoted messages vs the firmware, CAD masses and clearances, pictures).
  - Found while reviewing: (1) USB and the 5 V regulator meet at the board's 5V pin during the self-test, so a
    1N5819 diode was added in the 5 V line (regulator now set to 5.2 V); `bom.csv` about RM 762.23.
    (2) Two firmware messages fixed (see CP-7).
  - Assumptions to check at CP-9: encoder wire colours, motor face thread depth, holder and regulator hole
    positions, whether the DevKitC-1 blocks USB back-feed, BMS wake-up, step times.

### CP-9: Build and test the prototype
- Goal: owner builds the prototype from the manual; Claude records results.
- Acceptance criteria: build time; every self-test result; mass and drive tests against CP-1; list of manual fixes.
  Evidence level becomes Bench-tested.
- Recommended model: sonnet-4-6 medium
- Token estimate: about 40k (approximate)
- Status: blocked (2026-11-10): needs the parts (CP-6 orders) and the steel. Ready for it: [`BUILD_LOG.md`](BUILD_LOG.md),
  a fill-in sheet with every expected reading from manual chapters 1-3 and 5, the Assumptions to check, self-test
  paste area, drive tests against CP-1 and the manual-fix list. Updated 2026-11-14 for D-025 and CP-S7: both packs'
  power-up checks, INA219 current check across R11 by multimeter, pack resistance, control pack current, brown-out
  and run-time checks from the phone log, the forklift's steering, lift and load tests, and a table of the firmware
  numbers to send back (`kMotorCurrentScale`, `kLiftMmPerS`, `kForkLoadMm`, servo trim). Kept in step with the
  manual and firmware by `test_rover_manual.py` (build-log tests).
- Model used: opus-5-5 (log sheet only)

### CP-10: Line follower pack
- Goal: IR sensor bar bracket, firmware and lesson.
- Acceptance criteria: bracket CAD on the pack hole grid; calibration and PID code; lesson with lap-time test and
  fault cards; tested on a printed track.
- Recommended model: sonnet-4-6 medium
- Token estimate: about 60k (approximate)
- Status: done (2026-11-10) except the real track test, which needs the built prototype (CP-9). Tested on a
  simulated printed track instead.
- Model used: opus-5-5
- Results ([`manual/04_line_follower.md`](manual/04_line_follower.md)):
  - Finding: the pack header has no analogue input (the ESP32-S3's ADC pins are GPIO 1-20, all used), so the 4 IR
    modules (Cytron RM 1.90 each, analogue out) are read by an ADS1115 (Cytron RM 19.50, backorder) on the I2C bus.
  - CAD `cad/rover/build_line_pack.py`: one-bend 2 mm steel bracket on the front flange grid, sensors 20 mm apart,
    6.4 mm above the floor, 72 mm ahead of the front axle; all checks pass; DXF + STEP for the steel quote; pack
    138 g fed back into the sizing (motor need 4.26 kg·cm).
  - Firmware `rover_line.h`: per-sensor calibration while spinning (finds polarity), weighted position, PID
    steering with slow-down in curves, stop when the line is lost for 0.5 s; non-blocking ADS1115 reads; console
    `lcal`, `lshow`, `lgo`, `lpid` (gains saved).
  - 11 host tests incl. a simulated robot on the printed oval (600 mm straights, R 250 mm, 19 mm tape): 2 laps
    both ways at 40 % (13.6 s per lap, bar within 14 mm of the line); a too-soft controller loses the line and stops.
  - Printable track `manual/track_oval_a4.pdf` (plan + 13 A4 tiles at 1:1); lesson with predict-then-measure lap
    table, tuning table and fault cards; `test_rover_manual.py` checks it against the CAD, firmware and track.
  - Parts added to `bom.csv` (about RM 789.33 in all) and the bracket to the steel drawings.

### CP-11: Forklift pack concept
- Goal: mast, lift drive and forks for the same body.
- Acceptance criteria: CAD; tipping limit and lift torque calculated; parts cost; lesson outline.
- Recommended model: sonnet-4-6 high
- Token estimate: about 70k (approximate)
- Status: done (2026-11-10), concept only
- Model used: opus-5-5
- Results ([`FORKLIFT.md`](FORKLIFT.md)): bent steel mast on the front flange grid, 8 mm rods, SC8UU blocks, T8 2 mm
  lead screw on a Cytron N20 6 V 320 rpm motor, 80 mm lift; CAD passes at both fork positions; pack 715 g.
  Static margin 1.95 with 300 g (tips at rest only above 998 g). **Finding:** with the load raised, a hard stop over
  4.3 m/s² lifts the rear wheels, so the forklift firmware must ramp stops (at least 0.11 s) while the forks are
  up. Lift torque margin 43x, self-locking, 7.7 s for 80 mm; bought parts RM 95 (RM 70 Assumption). Drive motor need
  with the loaded forklift is now 5.80 kg·cm (sizing re-run). 8 tests.

### CP-12: Leg pack check
- Goal: decide whether the steel body can walk on the earlier test bed's legs.
- Acceptance criteria: mass with legs; joint torque need from the earlier test bed's screen; servo choice with 2x margin; cost of
  8 servos; lighter leg-mode top plate if needed. Waits for measured servo torque.
- Recommended model: opus-4-7 medium
- Token estimate: about 50k (approximate)
- Status: desk check done (2026-11-10); servo choice blocked on measured servo torque
- Model used: opus-5-5
- Results ([`LEG_PACK.md`](LEG_PACK.md)): leg-mode mass about 2.17 kg with the steel deck. The MG946R
  fails 2x with any deck. The 7.4 V STS3215 class passes only with a 3 mm acrylic leg-mode deck (1.74 kg, 2.12x on
  its lower listed torque). The 12 V ST3215 passes easily but needs a 3S battery. 8 servos about RM 715 (estimate).
  6 tests reuse the earlier test bed's torque screen.

## Model and token table

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-1 | Base requirements and sizing | opus-4-7 medium | 50k |
| CP-2 | Base body CAD (2 mm steel) | sonnet-4-6 high | 90k |
| CP-3 | Quote pack for steel shops | sonnet-4-6 medium | 50k |
| CP-4 | Electronics and power BOM | sonnet-4-6 medium | 50k |
| CP-5 | Market check (kept outside this repository) | sonnet-4-6 medium | 40k |
| CP-6 | Prototype buy list and order | haiku-4-5 low | 15k |
| CP-7 | Base firmware and self-test | sonnet-4-6 medium | 60k |
| CP-8 | Manual chapters 1-3 | sonnet-4-6 medium | 60k |
| CP-9 | Build and test the prototype | sonnet-4-6 medium | 40k |
| CP-10 | Line follower pack | sonnet-4-6 medium | 60k |
| CP-11 | Forklift pack concept | sonnet-4-6 high | 70k |
| CP-12 | Leg pack check | opus-4-7 medium | 50k |
| | **Total** | | **about 635k** |

## Redesign R (D-022, 2026-11-09): two-deck sandwich on M3 hardware

Supersedes the CP-2 bent tray and the CP-3 quote pack. **Do not send the old tray drawings to steel shops.**
Hardware: Shopee 800-piece stainless hex bolt/nut/washer set (M3-M6) and M3 brass male-female hex standoffs.
Bolt lengths in the set are not listed in text (photos only): CP-R1 uses common lengths (M3 x 8, 10, 12, 16, 20 mm)
as an Assumption and CP-R3 checks them against the set when it arrives.

### CP-R1: Two-deck body CAD
- Goal: rebuild the base as bottom plate + top deck on M3 standoff columns, 4 bent L-brackets for the motors, with
  the bolts, nuts, washers and standoffs modelled.
- Acceptance criteria:
  - Bottom plate (front and rear bumper flanges), top deck, L-bracket (one design, 4 off); M3 holes only; 20 mm pack
    grid kept on the deck and the front and rear flanges.
  - Standoff lengths chosen from the listed sizes (3-100 mm); bolt lengths from standard M3 lengths.
  - No overlaps; spanner and nut-driver clearance around every nut (at least 5 mm free around a 5.5 mm nut);
    bend radius, flange and hole-to-bend rules from CP-2; wheels on the ground; wheelbase and track as the spec.
  - Mass and centre of mass from CAD fed back into `sim/rover_sizing.py`; motor requirement re-checked against the
    CP-4 motor estimate.
  - `features.py` updated so the quote pack follows; render and 3D viewer data.
- Recommended model: sonnet-4-6 high
- Token estimate: about 100k (approximate)
- Status: done (2026-11-15; geometry updated by CP-R2). `sim/rover2_check.py` (`sim/out/rover2_check.json`): a
  quasi-static side-view rocker-bogie model (front, middle, rear wheel at the step; climbable if some split of the
  drive forces stays inside grip, checked exactly), plus CP-R2's rules (the top wheel keeps its share with the bogie
  tilted; the arms clear the kerb edge). Of 432 layouts, the lightest that passes: **130 mm wheels, axles 230 + 260
  mm, bogie pivot 80 mm above the axles, tray floor 165 mm, about 620 x 390 mm, 7.88 kg** (the 2 mm steel body
  3.2 kg; 1.5 mm would save 0.79 kg: for the owner); climbs up to 213 mm (target 150); below about 0.6 grip it
  cannot (the classic rocker-bogie rule). Worst wheel torque 0.58 N.m: need 11.8 kg.cm stall. With CP-R3's
  sourced table, **Pololu 37D 12 V 70:1** meets both: x2.12 torque, 0.66 m/s top speed on 3S (the firmware can cap
  it at 0.5). Servo x5.4; about 7.6 h run time on a 3S2P pack; tipping 47.1 deg at the lowest.
- Model used: opus-5-5

### CP-R3: Hardware list and parts cost
- Goal: count every bolt, nut, washer and standoff and update the parts list.
- Acceptance criteria: fastener table per joint (size, length, quantity); standoff lengths and counts with prices;
  `bom.csv` updated; assembly order notes for the manual (CP-8).
- Recommended model: sonnet-4-6 medium
- Token estimate: about 30k (approximate)
- Status: done (2026-11-09). `product/rover/HARDWARE.md` generated from the CAD joints (7 joint types, 36
  joints incl. 4 not modelled yet), 18 brass standoffs RM 53.68 at the listing's top price, 800-pc bolt set
  RM 38.01; `bom.csv` total about RM 761.73 (estimate).
- Model used: opus-5-5

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-R1 | Two-deck body CAD | sonnet-4-6 high | 100k |
| CP-R2 | Quote pack v2 | sonnet-4-6 medium | 50k |
| CP-R3 | Hardware list and budget | sonnet-4-6 medium | 30k |
| | **Total** | | **about 180k** |

## Upgrade P (D-023, 2026-11-11): FYP platform

Users: university and polytechnic FYP students. Lead tier FYP Pro. Tiers: Body kit, Starter, FYP Pro, packs.
Carrier PCB replaces hand wiring (rev 1 with the MDD3A modules on standoffs above it, CP-P4). The wiring and assembly manuals the owner asked for on 2026-11-11 land in CP-P10, once the PCB and the
body changes are fixed.

**Order now (owner):** everything in ORDER.md except the wire/connector line, the resistor/buzzer/diode line and the
6 mm standoffs (all change with the PCB). Order the ADS1115 early (backorder).

### CP-P1: Tier spec and costing
- Goal: fix what is in each tier and what each costs at 1, 10 and 50 kits.
- Acceptance criteria:
  - Contents per tier (Body kit, Starter, FYP Pro, forklift).
  - IMU and laser distance sensor models chosen with local prices and links (Supplier-published or Assumption).
  - Parts cost per tier at 1/10/50 (generated from `bom.csv` by a script, with tests).
- Recommended model: sonnet-4-6 medium
- Token estimate: about 50k (approximate)
- Status: done 2026-11-11
- Model used: opus-5.5 (Claude Code)
- Results (the tier costing script and its tests are kept outside this repository):
  - Sensors: GY-521 MPU6050 IMU RM 10.50 (RM 9.90 for 10+) and VL53L0X V2 laser sensor RM 25.00 (RM 22.50 for 10+),
    both Cytron, Supplier-published 11 Nov. Three VL53L0X share address 0x29: the carrier PCB needs XSHUT lines to
    give them new addresses at start (CP-P3).
  - Prototype parts: about RM 1,139.83 (estimate).

### CP-P2: Market check v2 (kept outside this repository)
- Status: done 2026-11-11. The market and pricing work is kept outside this repository.

### CP-P3: Carrier PCB rev 1 schematic
- Goal: one board that joins every electrical part with keyed plugs.
- Acceptance criteria:
  - Schematic (KiCad, or a scripted netlist if KiCad is not installed) with: ESP32-S3-DevKitC-1 socket, 2 MDD3A
    plug-on sockets, 4 motor + encoder plugs, battery input with fuse, LM2596 plug-on or footprint, diode, divider,
    buzzer, at least 4 I2C ports (3.3 V), pack header (5 V, 3.3 V, GND, SDA, SCL, GPIO 41/42/47, VBAT).
  - A test checks the netlist against `rover_config.h` pins.
  - Current per trace and connector rating listed (motor current stays on the MDD3A side).
- Recommended model: opus-4-7 high
- Token estimate: about 80k (approximate)
- Status: done (2026-11-11). `product/rover/pcb/carrier.py` is the schematic (KiCad not installed): 38 parts,
  38 nets, rule check (one net per pin, no forbidden ESP32 pins, boot pins only on XSHUT lines), writes
  `carrier.net` (KiCad netlist for CP-P4) and `CARRIER.md` (plug pinouts, power path, laser start-up order,
  current table with IPC-2221 widths: battery bus 8.2 A needs about 5.5 mm on 1 oz). 5 I2C ports (2 plain, 3
  laser with XSHUT), 2x6 pack header. `rover_config.h` gains kI2cSda/Scl, kPackGpio, kTofXshutPins (GPIO 0, 3);
  9 tests check the netlist against it. Owner choices logged as a D-023 amendment. Open for CP-P4: DevKitC-1 and
  MDD3A pin order and footprints, connector ratings, rocker switch DC rating (all Assumptions).
- Model used: opus-5.5 (Claude Code)

### CP-P4: Carrier PCB layout and fab pack
- Goal: a board a PCB maker can build and assemble.
- Acceptance criteria: 2-layer layout, DRC clean; mounting holes on the 20 mm deck grid; Gerbers, BOM and placement
  files for assembled boards; quote for 5 and 50 boards; 3D model for the CAD.
- Recommended model: sonnet-4-6 high
- Token estimate: about 80k (approximate)
- Status: done (2026-11-12). `product/rover/pcb/layout.py` (KiCad 10 + Freerouting 1.9.0) places, routes, pours
  and exports: 160 x 106 mm, 2 layers, 1 oz; DRC 0 errors, 0 unconnected (silkscreen warnings only). Holes at
  deck grid (-100, +/-40), (40, +/-40); 26 mm cable hole. High-current copper drawn first: 6 mm for 8.2 A (needs
  5.47), 3.5 mm for 5.2 A. MDD3As move onto 10 mm standoffs with a 6-wire cable (their pins point up); XT30 and
  diode pin order fixed against KiCad. Fab pack in `pcb/fab/` (Gerber zip, JLCPCB BOM and placement, DRC
  report), `carrier.step` for CP-P5, `LAYOUT.md`. JLCPCB price 12 Nov: about RM 31.82 a board for 5 boards with
  shipping, about RM 10.43 a board for 50 (estimates). 12 tests in `test_rover_layout.py`. Open: measure the LM2596 legs, DevKit
  rows and pin order before ordering (LAYOUT.md list).
- Model used: opus-5.5 (Claude Code)

### CP-P5: Body CAD update for the carrier and sensors
- Goal: fit the carrier PCB, the IMU and 3 laser sensors on the body.
- Acceptance criteria: carrier on the deck with MDD3A modules; laser sensor bracket (front, front-left, front-right);
  IMU near the centre; clearances and spanner checks pass; DXFs and HARDWARE.md regenerated; steel quote pack
  updated if any hole changes.
- Recommended model: sonnet-4-6 high
- Token estimate: about 70k (approximate)
- Status: done (2026-11-12). `build_rover.py` reads the carrier from `pcb/layout.py`: carrier on 4 x 6 mm standoffs
  (deck rear half), MDD3As on 8 x 10 mm standoffs above it, ESP32 in sockets, LM2596 on legs; the old driver,
  regulator and ESP32 mounts are gone. IMU (GY-521) on 2 x 5 mm standoffs on the bottom plate near the centre (one
  grid hole + one new 7 mm slot: plate now 103 cut-outs). `build_laser_bracket.py`: one 2 mm steel bracket on 3
  deck grid holes with 3 bent tabs (front, +/-45 deg), slotted for 14-26 mm sensor holes; all beams clear of the
  base; the forklift mast blocks the front beam when fitted (2026-11-13: with the forklift that sensor moves onto the
  fork carriage, FORKLIFT.md). All CAD checks pass (no overlaps, spanner room, bolt
  engagement); base 2,382 g, sizing re-run (CAD and sizing agree). Line and forklift packs rebuilt (pass; forklift
  static margin 2.12, was 1.95). Leg pack: margin narrowed (recommended STS3215 + acrylic still passes, 2.01x).
  HARDWARE.md, quote pack (plate DXF, QUOTE_REQUEST part 5), manual pictures (new steps 6-8 and laser), chapter 2
  steps and costs updated (10 mm standoffs drop out in rev 2). 5 tests in
  `test_rover_body_p5.py`. Open: measure the GY-521 and VL53L0X boards' hole spacing before ordering steel.
- Model used: opus-5.5 (Claude Code)

### CP-P6: Firmware: speed control, odometry, sensors
- Goal: real robot motion from the encoders and the new sensors.
- Acceptance criteria: per-wheel speed PID; odometry (x, y, heading) with IMU heading fusion; `drive_cm`,
  `turn_deg`; laser distance reading and obstacle stop; host tests including a simulated square drive.
- Recommended model: sonnet-4-6 high
- Token estimate: about 80k (approximate)
- Status: done (2026-11-12). New in `lib/rover_core`: `rover_speed.h` (per-wheel PI on rpm with feedforward and
  anti-windup), `rover_odom.h` (odometry; heading 98 % gyro + 2 % encoders; gyro bias learnt at rest; MPU6050
  registers), `rover_motion.h` (go / turn with speed profiles, heading hold, finish on position, time-out),
  `rover_tof.h` (3 x VL53L0X start-up plan on GPIO 0/3 open-drain, median filter, speed-dependent obstacle stop).
  `main.cpp`: commands `go`, `turn`, `square`, `pose`, `home`, `laser`, `obst`, `spid`; obstacle stop also on
  open-loop forward drive; Pololu VL53L0X library (MIT). Host tests: `test_rover_motion` (simulated square: 2 mm
  and 0.3 deg from the start with the gyro, 250 mm and 39 deg without), `test_rover_tof`, console tests; all 158
  host tests pass locally (Zig compiler, `firmware/tools/zigcc`), firmware builds (RAM 7.8 %, flash 6.6 %).
  Open (CP-9): real floor skid factor, speed gains, gyro sign and the VL53L0X boards on hardware.
- Model used: opus-5.5 (Claude Code)

### CP-P7: Firmware: Wi-Fi phone dashboard
- Goal: drive, watch and tune from a phone browser, no app install.
- Acceptance criteria: ESP32-S3 access point serving one page: drive pad, live graphs (wheel speed, battery, line
  position, distances), PID sliders, CSV log download; link-loss stop within 300 ms (MotionGuard); CI build passes.
- Recommended model: sonnet-4-6 high
- Token estimate: about 80k (approximate)
- Status: done (2026-11-12). Owner (grill): unique hotspot name + password per robot from the MAC; first phone
  drives, others watch. ESP-IDF esp_http_server with WebSockets (built into the core, Apache-2.0; the usual async
  libraries are LGPL). `rover_web.h`: credentials, channel spread, driver lock, phone allowlist, telemetry JSON, CSV
  ring; `web_server.cpp`: hotspot, page, /ws, /log.csv, queue to loop(); `firmware/web/dashboard.html` (14 KB,
  offline): drive pad, STOP from any phone, moves, graphs, pose path, gain sliders, CSV download. Console `wifi`.
  Tests: `test_rover_web` (7), console, `test_rover_dashboard.py` (page vs firmware, Node smoke test); all 166 host
  tests and 239 Python tests pass; firmware builds (RAM 15 %, flash 16 %). CI build not yet run (not pushed).
  Open (CP-9): real phone, Wi-Fi range in a lab, motor noise vs Wi-Fi.
- Model used: opus-5.5 (Claude Code)

### CP-P8: Arduino library and examples
- Goal: students write their own robot code in a few lines.
- Acceptance criteria: public header (drive, turn, read sensors, log); 6 example sketches (square drive, wall
  follow, obstacle avoid, line follow, data log, dashboard); every example builds in CI.
- Recommended model: sonnet-4-6 medium
- Token estimate: about 60k (approximate)
- Status: done (2026-11-12). Owner (grill): blocking moves first plus startGo/busy for advanced students; Arduino
  IDE and PlatformIO. The firmware moved into `firmware/lib/SalboticsRobot` (object `robot`; "rover" stays internal);
  `src/rover/main.cpp` is now its 3-line default sketch. API: begin/update/wait, go/turn (blocking), startGo/
  startTurn/busy/lastMoveOk, drive/stop/paused, followLine/lineSeen/linePosition, pose, wheel rpm, encoder counts,
  laser distance, obstacleStop, beep, logToSerial, lastMessage, Wi-Fi name and password. A person's STOP pauses
  the sketch until `resume`. Examples: SquareDrive, WallFollow, ObstacleAvoid, LineFollow, DataLog, Dashboard, all
  building locally with `firmware/tools/build_examples.py` (now a CI step); Arduino zip from
  `firmware/tools/make_arduino_zip.py`. 7 tests in `test_robot_library.py`; 166 host tests pass. Not yet checked:
  the zip in the real Arduino IDE, CI run (not pushed). Open: the zip shows the internal `rover_*.h` file names.
- Model used: opus-5.5 (Claude Code)

### CP-P9: ROS 2 (micro-ROS)
- Goal: university students drive and read the robot from ROS 2 on a laptop.
- Acceptance criteria: micro-ROS over Wi-Fi with cmd_vel, odom, imu, range and battery topics; laptop guide
  (Docker agent); CI build; one test on hardware at CP-9.
- Recommended model: opus-4-7 medium
- Token estimate: about 70k (approximate)
- Status: done (2026-11-13), with the owner's change of approach (grill): no micro-ROS on the ESP32 (its PlatformIO
  build needs Linux, about 200 KB more firmware and a second network protocol). Instead a ROS 2 bridge node on
  the laptop (`ros2/salbotics_robot_bridge`, ament_python, Jazzy) talks to the robot over the dashboard WebSocket;
  the laptop joins the robot's hotspot. Firmware: new `vel <m/s> <rad/s>` (closed-loop wheel speeds via
  `twist_to_wheels`, 300 ms hold, obstacle stop) and `vx` / `wz` in the telemetry. Topics: /cmd_vel (held 0.5 s
  then one stop), /odom + TF, /imu/data, 3 x /range, /battery_state, /robot/note, static TF for the sensors from
  the CAD. Dockerfile (ros:jazzy-ros-base + teleop), guide [`ROS2.md`](ROS2.md), CI job builds the package in the
  ROS 2 container. Tests: 7 in `test_ros2_bridge.py` (constants vs firmware, hold logic, telemetry keys, laser
  frames vs CAD), host tests for `vel` and twist; node smoke-tested with stand-in ROS modules. Not run with real
  ROS 2 here (no Docker on this PC); CI not run (not pushed); hardware checklist in ROS2.md for CP-9.
- Model used: opus-5.5 (Claude Code)

### CP-P10: Wiring and mechanical assembly manuals
- Goal: the owner's 2026-11-11 request: complete electrical and mechanical assembly manuals for the new build.
- Acceptance criteria: wiring manual (power path diagram, carrier plug map, cable list with plug types, checks);
  mechanical assembly manual (all stages, pictures from the CAD, fastener tables, checks); chapters 1-4 updated;
  manual tests updated; shareable page published.
- Recommended model: sonnet-4-6 medium
- Token estimate: about 70k (approximate)
- Status: done (2026-11-13). Owner (grill): pre-made labelled cable set with crimping as an optional lesson;
  English now, Bahasa Malaysia after the first build. `product/rover/wiring.py` generates the wiring manual
  [`WIRING.md`](WIRING.md) (power path, carrier plug map, 15 cables with tags, colours, both-end pins and lengths
  calculated along the CAD route, wiring order, checks, crimping lesson) and `cables.csv` for kitting. The PCB
  silkscreen now prints each cable tag by its plug (layout re-run: DRC 0 errors, 0 unconnected). Chapter 2
  rewritten for the carrier (steps 4-9, cables, pin tables, power-up checks, fault cards); chapters 1, 3, 4 and the
  manual README updated. Shareable page: `manual/make_page.py` (mechanical stages with CAD pictures and fastener
  tables + wiring + checks). Tests:
  `test_rover_wiring.py` (7), `test_rover_build_page.py` (3), manual tests pass. Open: the cable kit cost in
  `kit_bom.csv` is still the CP-P1 Assumption; wire colours and motor/sensor pin orders checked at CP-9.
- Model used: opus-5.5 (Claude Code)

### CP-P11: FYP guide
- Goal: the reason students buy: experiments and report material.
- Acceptance criteria: 6 experiments with predicted results (from the sims) and blank result tables; report
  templates; 20 project ideas with difficulty; competition notes (FIRA Malaysia, UTP RoboTrack).
- Recommended model: sonnet-4-6 medium
- Token estimate: about 60k (approximate)
- Status: done (2026-11-13). Owner (grill): the broad set of 6 experiments plus wall following as experiment 6B,
  an alternative to the battery run (students pick); templates in Markdown only; predictions shown to students
  with the rule that the report explains the gap. Guide in [`fyp/`](fyp/README.md): `EXPERIMENTS.md` (generated by
  `fyp/guide.py`: wheel speed step, odometry square gyro on/off, line follower speed and gains, laser accuracy,
  obstacle stop vs speed, battery run time, 6B wall following; each with method, labelled prediction, blank result
  tables, analysis), `REPORT_TEMPLATES.md` (lab report, FYP chapters 1-5, one-page proposal), `PROJECT_IDEAS.md` (20
  ideas, Diploma / Degree / Advanced, kit, extra parts, baseline experiments), `COMPETITIONS.md` (FIRA Malaysia Cup
  2026 and UTP PETROBOTS RoboTrack GP 2026, sources seen 13 Nov; RoboTrack's Expert category uses the organisers'
  robots, so the kit is a training platform there). Predictions come from the firmware's own sims: the motion and
  line sims moved to `firmware/test/sim/*.h`; `test_fyp_predict` runs the sweeps and `fyp/predict.py` saves
  `predictions.json`. New for the experiments: console `wstep <rpm> [ms]` (50 Hz step CSV) and the `BatteryTest`
  example (7 examples now). Finding (Simulated): the default wheel gains overshoot about 30-40 % on a hard step
  because the I term winds up behind the 0.5 s soft start; normal moves ramp their targets so they do not see it.
  Left as is and offered as FYP idea 9; check at CP-9. Tests: `test_fyp_guide.py` (8), console test for `wstep`;
  174 host tests and 271 Python tests pass; firmware and all 7 examples build. Open: predictions.json is regenerated
  by hand (`predict.py`) after a sim change; VL53L0X accuracy is an Assumption until checked against ST's datasheet.
- Model used: opus-5.5 (Claude Code)

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-P1 | Tier spec and costing | sonnet-4-6 medium | 50k |
| CP-P2 | Market check v2 (kept outside this repository) | sonnet-4-6 medium | 35k |
| CP-P3 | Carrier PCB rev 1 schematic | opus-4-7 high | 80k |
| CP-P4 | Carrier PCB layout and fab pack | sonnet-4-6 high | 80k |
| CP-P5 | Body CAD update for carrier and sensors | sonnet-4-6 high | 70k |
| CP-P6 | Firmware: speed control, odometry, sensors | sonnet-4-6 high | 80k |
| CP-P7 | Firmware: Wi-Fi phone dashboard | sonnet-4-6 high | 80k |
| CP-P8 | Arduino library and examples | sonnet-4-6 medium | 60k |
| CP-P9 | ROS 2 (micro-ROS) | opus-4-7 medium | 70k |
| CP-P10 | Wiring and mechanical assembly manuals | sonnet-4-6 medium | 70k |
| CP-P11 | FYP guide | sonnet-4-6 medium | 60k |
| | **Total** | | **about 735k** |

## Steering S (D-024, 2026-11-13): twin-motor steered bogie for the forklift

The forklift pack moves both rear motors and wheels onto a servo-steered bogie on a lazy-susan bearing behind the
body. The servo (PCA9685 on J14, 6 V module in the pack) sets the angle; the rear motors roll the bogie round.

### CP-S1: Carrier rev 1 servo supply and plan
- Goal: put the servo's fused battery output on carrier rev 1 before it is ordered, and record D-024.
- Acceptance criteria:
  - D-024 in `docs/DECISIONS.md`; CP-S1..S5 here.
  - `carrier.py`: F3 (1.1 A hold PTC) from VBAT to J19 (2-pin screw terminal, net VBAT_SERVO); J14 named for the
    PCA9685; rules and current check pass.
  - `layout.py`: F3 and J19 placed, routed; KiCad DRC 0 errors, 0 unconnected; fab pack, BOM/CPL, renders and
    `LAYOUT.md` regenerated; board parts cost updated.
  - Wiring manual plug table lists J19; tests pass.
- Recommended model: opus-5-5 high
- Token estimate: about 90k (approximate)
- Status: done (2026-11-13). Owner (grill): the 6 V module goes in the forklift pack, not on the carrier (43.5 x
  21.5 mm needed, about 16 x 17 mm free). `carrier.py`: F3 (1.1 A hold PTC, same part as F2) from VBAT to J19
  (2-pin 5.08 mm terminal, net VBAT_SERVO, label SERVO), J14 named for the PCA9685; 40 parts, 39 nets, rules pass;
  F1 note: all motors, lift and servo stalled together (about 10.4 A) can blow F1, by design. `layout.py`: J19 at
  (17, 22.5), F3 at (29, 23) beside the IMU plug; Freerouting + KiCad DRC 0 errors, 0 unconnected (25 silkscreen
  warnings, unchanged); fab pack, BOM/CPL, renders, STEP regenerated. Carrier parts RM 18.65 -> 19.95; kit carrier
  RM 71.77 / 56.96 / 45.39 (1 / 10 / 50, estimates). Wiring manual plug map lists
  J14 and J19 as forklift-pack plugs; landing page carrier model and print re-exported. 281 tests pass.
- Model used: opus-5.5 (Claude Code)

### CP-S2: Bogie CAD
- Goal: model the steering arm, lazy-susan bearing, bogie plate with the 2 moved motor brackets, servo mount and
  link, in the forklift setup.
- Acceptance criteria: arm bolts on the rear flange grid clear of the switch; +/-90 deg swing clear of body, deck
  and wheels at every 5 deg; motor cables through the bearing; bend and hole rules; flat DXFs for the steel quote;
  length and wheelbase recorded; manual picture.
- Recommended model: opus-5-5 high
- Token estimate: about 120k (approximate)
- Status: done (2026-11-13). `cad/rover/build_steering.py` on `forklift.FCStd`: arm (tab on rear flange grid
  holes (+/-20, 28/46), 4.5 mm clear of the switch; top plate z 69-71, 110 mm wide, side flanges up, reaches 178 mm
  back), 4 in lazy susan (z 61-69), bogie plate 104 x 168 mm (z 59-61), rear brackets turned over about the axle
  on 10 mm standoffs, servo on 8 mm standoffs with a 16 mm spline hole, horn on 3 mm spacers, PCA9685 and 6 V
  module on the arm. Kingpin x = -237 (wheel corners 117.6 mm out clear the tab by 5 mm); wheelbase 312 mm.
  Checks (all pass): no overlaps straight or every 5 deg across +/-90 deg, min gap 4.0 mm to body and arm,
  wheel-to-arm 4.0 mm, ground clearance 13 mm, cable holes inside the 60 mm bearing opening, flats pass (arm
  225.3 x 126.7 mm, hole-to-bend 6.4 mm; plate 104 x 168 mm). Robot 180 mm longer straight, 238 mm at 90 deg
  (D-024 guessed about 220). Added mass about 880 g (arm 406 g, plate 269 g, Assumptions for bought parts): CP-S3
  must check drive torque and tipping with it. Picture `manual/img/steering_bogie.png` in `FORKLIFT.md`; DXFs in
  `out/quote/` beside the forklift's (the pack is quoted with them later). 5 tests in `test_rover_steering.py`;
  286 pass.
- Model used: opus-5.5 (Claude Code)

### CP-S3: Steering sums
- Goal: check tipping, drive torque and servo torque with the bogie.
- Acceptance criteria: static and turning tip margins with the rated load raised; drive sizing re-run for the
  forklift setup; servo torque with and without motor help; `FORKLIFT.md` numbers from the sums; tests.
- Recommended model: opus-5-5 medium
- Token estimate: about 60k (approximate)
- Status: done (2026-11-13). `build_steering.py` now writes CAD mass points (rear drive parts leave the base and
  come back on the bogie; net added 893 g, into `rover.json` packs.steering with the 312 mm wheelbase).
  `sim/forklift_check.py` (steered setup, forks raised, 300 g): robot 4.30 kg; centre of mass 96.7 mm behind the
  front axle; static tipping margin 5.69 (2.11 without the bogie); hard stops cannot tip it (16.09 m/s^2 needed,
  grip 6.87); axle loads front 29.1 N / rear 13.1 N, ramp grip OK (lightest wheel 5.13 N vs 3.03 N needed);
  sideways tipping worst 11.17 m/s^2 at 75 deg, above grip, so no speed cap by angle; servo alone 9.57 kg.cm
  (2.6x its steady limit, 11 kg.cm stall Assumption), with the rear motors rolling the bogie 0.65 kg.cm (0.18x).
  `sim/rover_sizing.py`: the forklift is steered (rolling turns): 3.61 kg.cm per motor (5.97 as skid steer); the
  hardest case is now the line follower's point turn, 4.42 kg.cm (motor about 8.3, 1.9x). `FORKLIFT.md` numbers,
  firmware requirements 4-5, `BOM.md` note; tests in test_rover_forklift / sizing / steering; 288 pass.
- Model used: opus-5.5 (Claude Code)

### CP-S4: Steering firmware
- Goal: drive the steered 4-wheel robot from speed and turn-rate commands.
- Acceptance criteria: kinematics to front wheel speeds, rear wheel speeds and bogie angle; coordinated bogie turn
  (rear motors roll it, servo holds); PCA9685 driver on J14; odometry from encoders and angle; servo limits and
  a safe stop; host tests.
- Recommended model: sonnet-5-5 high
- Token estimate: about 90k (approximate)
- Status: done (2026-11-13). `firmware/lib/rover_core/src/rover_steer.h`: bogie angle from (v, w) (atan2 of the
  kingpin's motion; +-90 deg = pivot about the front axle), wheel speeds on the steering geometry (rear wheels
  carry the bogie's own turn rate, so the rear motors roll it round), SteerController (120 deg/s servo rate, body
  waits while the bogie is over 20 deg off, top-speed scaling of the body only, hold() on stops), servo pulse and
  PCA9685 register plan (50 Hz prescale 121). `rover_odom.h`: steered mode (front wheels, true track, centre's
  sideways move about the front axle). `rover_config.h`: geometry from the CAD, servo figures as Assumptions.
  `SalboticsRobot`: finds the PCA9685 on J14 at start-up; moves, `vel`, `drive()`/`rc` all run through the
  steering; servo board lost for 0.1 s = stop and refuse; `hasSteering()`, `steeringAngle()`, `status` shows the
  bogie. 8 host tests in `test_rover_steer` (all 179 native tests pass; `test_limits` needed a re-run after a
  one-off build error); `pio run -e rover` builds (RAM 15.1 %, flash 16.2 %). `FIRMWARE.md` section; 288 Python
  tests pass. Bench (CP-9): trim the servo centre and check its direction.
- Model used: opus-5.5 (Claude Code)

### CP-S5: Forklift pack documents and page
- Goal: bring the forklift pack's documents, costs and the landing page up to the steered design.
- Acceptance criteria: `FORKLIFT.md`, manual chapter, kit BOM and cost, servo and longer
  rear motor cables in the wiring manual, landing page 3D forklift setup with the bogie; tests.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 70k (approximate)
- Status: done (2026-11-13). Kit BOM: 7 steering lines (PCA9685 RM 18.90 and LM2596 RM 3.00 Supplier-published,
  Cytron 13 Nov; servo, bearing, steel, hardware, cables Assumption); forklift pack parts RM 311.90 / 235.00 / 190.10
  at 1 / 10 / 50 (estimates; D-024 amendment). Servo sums now use Cytron's published 10.2 kg.cm (servo alone 2.8x its steady limit, helped 0.19x).
  Wiring manual: forklift pack cables `MOT-RL-FK`, `MOT-RR-FK` (500 mm with a 100 mm swing loop), `SRV-PWR`,
  `SRV-6V`, `I2C-SRV`; the arm's cable hole grew 12 -> 16 mm so a JST-XH 4P passes (CAD re-run, all pass, 892 g).
  The full chapter 5 stays with the pack's build CP (as planned in CP-11); `FORKLIFT.md` outline gains steering
  lessons, build, tests and fault cards. Landing page: rear drive on its own layer, bogie and arm from the steering
  mesh, bogie swinging +/-35 deg about its kingpin; detail parts exported as outline boxes; model.js 3.02 MB (test
  cap 3.5 MB). 289 tests pass; checked in the browser (forklift and FYP Pro setups, no console errors).
- Model used: opus-5.5 (Claude Code)

### CP-S6: Manual chapter 5, forklift pack (draft)
- Goal: draft the forklift pack's build chapter (lift and steering bogie) before the pack is built.
- Acceptance criteria: `manual/05_forklift.md` with why, parts, build steps, wiring, servo trim, tests with expected
  readings and fault cards; numbers from the CAD and the sums with evidence labels; console commands that exist,
  or marked "Lift firmware pending" for the lift; tests in `test_rover_manual.py`.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 60k (approximate)
- Status: done (2026-11-14) as a draft. Owner (2026-11-14): the lift tests are written with the planned commands
  (`fork <mm>`, `fhome`) and marked pending until CP-S7. Steering steps and tests use today's firmware (start-up
  message, `status` bogie angle, servo trim by `kServoCentreUs` / `kSteerServoSign`). New no-firmware checks: the
  limit loop by multimeter, self-locking by hand, and the rear axle load on a kitchen scale (predicted 13.04 N,
  1.33 kg, Calculated). Found while drafting: `drive`'s turn is + = right (`turn` is + = left), so the direction
  check says so; the servo board is only written when the angle changes, so a lost board is not noticed while
  driving straight; with a box on the forks the front laser stops every forward move (obstacle stop), so the
  chapter says `obst off` until CP-S7. `FORKLIFT.md`: rod length corrected to 178 mm (CAD; was 168), the stale
  998 g tipping figure replaced (3757 g with the bogie, 1118 g without), firmware list renumbered. 3 new tests (292 Python tests pass);
  nobody has built from the chapter yet (CP-9 and the pack build check it).
- Model used: opus-5.5 (Claude Code)

### CP-S7: Forklift firmware: lift, load sensing, servo trim
- Goal: the lift and the forklift's own safety rules in the firmware, so chapter 5's pending tests can run.
- Acceptance criteria: lift on GPIO 41/42 (H-bridge), limit loop on GPIO 47 (pull-up; high = stop), lift found at
  start when the loop reads closed; `fhome` (down until the bottom limit opens) and `fork <mm>` (0..80, height by
  time from home: no encoder) with the average voltage capped at 6 V and a 12 s time-out; normal stops ramped over
  0.3 s while the forks are up; the obstacle stop tells a carried load (front laser short and steady while the forks
  are up) from an obstacle; the servo board written every scan or on a heartbeat so a lost board is noticed driving
  straight; servo centre and direction trimmed from the console and saved; `status` shows fork height and the limit
  loop; host tests; chapter 5's "pending" marks removed (the manual test lists the planned commands).
- Recommended model: sonnet-5-5 high
- Token estimate: about 90k (approximate)
- Status: done (2026-11-14). Owner (grill): forks home just above the bottom switch (open loop at power-on locks
  the lift); with the forklift the front laser is a load sensor only and the obstacle stop uses the side lasers.
  New `rover_lift.h`: `Lift` state machine (absent / locked / unhomed / homing down, up / idle / moving / backing off
  the top switch / fault), height from run time at 10.4 mm/s (Calculated), targets 0-78 mm, loose-wire and 12 s
  stall faults; `LoadSensor` (front laser under 90 mm for 0.5 s); `lift_density` (6 V average cap). The 4 drive
  motors use all 8 LEDC channels, so the lift's H-bridge inputs (GPIO 41 / 42) use sigma-delta outputs at 20 kHz.
  Library: lift found at start (loop closed) or locked (open with the steering board present); lift stepped every
  scan, stopped by any stop with a reason and by the power gate; normal ends of `drive` / `rc` ramp down when the
  forks are above 10 mm (`soft_stop`); obstacle stop ignores the front laser with the forklift; servo board written
  at least every 0.2 s (heartbeat) and its centre / direction set by `strim` (saved). Console `fhome`, `fork <mm>`,
  `strim [us] [sign]`; `status` shows fork height, loop and load; API `hasLift`, `homeLift`, `liftTo`,
  `forkHeight`, `hasLoad`. Chapter 5: no pending marks (homing step, `strim` trim, lift and load tests, new fault
  cards); FIRMWARE.md "Forklift lift and load"; FORKLIFT.md rules 1-3, 6 done. Host tests 206 pass (15 new lift
  tests); ESP32 build RAM 15.2 %, flash 16.4 %; 304 Python tests pass. Bench checks left for CP-9: `kLiftUpSign`,
  `kLiftMmPerS`, the H-bridge on 20 kHz sigma-delta pulses, `kForkLoadMm` with a real box.
- Model used: opus-5.5 (Claude Code)

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-S1 | Carrier rev 1 servo supply and plan | opus-5-5 high | 90k |
| CP-S2 | Bogie CAD | opus-5-5 high | 120k |
| CP-S3 | Steering sums | opus-5-5 medium | 60k |
| CP-S4 | Steering firmware | sonnet-5-5 high | 90k |
| CP-S5 | Forklift pack documents and page | sonnet-5-5 medium | 70k |
| CP-S6 | Manual chapter 5, forklift pack (draft) | sonnet-5-5 medium | 60k |
| CP-S7 | Forklift firmware: lift, load sensing, servo trim | sonnet-5-5 high | 90k |
| | **Total** | | **about 580k** |

## Power split B (D-025, 2026-11-14): separate control and motor batteries

Owner (grill, 2026-11-14): every robot gets two identical 2S 18650 packs. The **motor pack** (today's pack, BMS,
10 A fuse) feeds the two MDD3As, the forklift's 6 V servo module (J19) and the pack header's VBAT (lift). The
**control pack** feeds the 5.2 V regulator: ESP32, sensors, encoders, buzzer, servo-board logic, pack header 5 V /
3.3 V; its own small fuse on the carrier. One common ground, joined at a single point on the carrier. **Two
switches** on the rear flange (control, motor): with the motor switch off the robot stays on and refuses to move.
Measuring: the GPIO 1 divider moves to the control pack; an **INA219** on the motor bus (I2C) reads motor-pack
volts and current. Reason: motor and servo stalls sag the shared pack and can reset the ESP32 (brown-out) and put
noise on the logic. Order: CP-B1..B5 first, then CP-S7. Until CP-B5 updates `ORDER.md`, order only parts this does
not change.

### CP-B1: Decision and power sums
- Goal: record D-025 and size both packs before any drawing changes.
- Acceptance criteria: D-025 in `docs/DECISIONS.md`; current budget per pack (control: ESP32 with Wi-Fi, lasers,
  IMU, encoders, buzzer, servo-board logic, line pack; motor: 4 motors, servo, lift); run time per pack; control
  fuse size; brown-out margin (lowest control-rail voltage at a 4-motor plus servo stall) before and after;
  `rover.json` battery section for two packs and the sizing re-run (mass); tests.
- Recommended model: opus-5-5 medium
- Token estimate: about 60k (approximate)
- Status: done (2026-11-14). D-025 in `docs/DECISIONS.md`. `sim/power_split.py` (`sim/out/power_split.json`, every
  input labelled): pack path 0.138 ohm (Assumption: cells, BMS, fuse, switch, wires); the ESP32 needs 5.65 V at the
  regulator input (3.0 V chip, 1.0 V DevKit regulator, 0.45 V diode, 1.2 V LM2596 dropout: Assumptions). One shared
  pack resets the ESP32 below 6.83 V on a 4-motor stall (8 A) and below 7.14 V with the forklift's servo and lift
  (10.2 A, limited by the PTCs), against a 6.4 V cut-off; the split control pack sags 0.08 V and resets only below
  5.73 V (0.67 V under the cut-off). Control fuse: 1.1 A PTC (same part as F2 / F3), 1.9x the controllers' 0.57 A
  peak at the cut-off. Run times (lesson duty): motor pack 5.8 h base, 5.5 h line follower, 8.2 h forklift (with the
  servo holding); control pack 8.7-12.9 h; one shared pack 3.4-5.0 h. `rover.json` `control_battery` (identical pack,
  BMS, switch, INA219: 132 g, Assumption); `rover_sizing.py` counts it and reports both run times; worst motor case
  now the line follower's point turn, 4.65 kg·cm (motor about 8.3, 1.8x); forklift 3.72 (7.76 if skid-steered).
  Updated: `BOM.md`, `FORKLIFT.md`, chapters 4 and 5, FYP guide predictions (`guide.py`; the battery experiment's
  text is CP-B5's). The forklift tipping numbers still use CAD masses without the second pack (CP-B3). 9 new tests
  (`test_rover_power_split.py`); 301 Python tests pass.
- Model used: opus-5.5 (Claude Code)

### CP-B2: Carrier PCB rev 1: split rails
- Goal: the carrier takes both packs and both switches, measures both, and keeps motor current out of the logic.
- Acceptance criteria: second XT30 input and fuse, second switch terminal; nets VMOT (MDD3As, J19 via F3, pack
  header VBAT via F2) and VCTRL (U2 regulator, divider to GPIO 1); INA219 (module or chip) on the motor bus at an
  I2C address clear of 0x29-0x2B, 0x40, 0x48, 0x68; single ground tie; `carrier.py` checks and current table; layout
  re-routed, DRC 0 errors / 0 unconnected; fab pack regenerated; `CARRIER.md`.
- Recommended model: opus-5-5 high
- Token estimate: about 120k (approximate)
- Status: done (2026-11-14). Owner (grill): a standard INA219 module with its 0.1 ohm shunt removed, reading a
  carrier shunt (D-025 amendment). `carrier.py`: J20 (control pack in, 2P terminal: + from its switch, - from the
  pack), F4 (1.1 A PTC), nets CTRL_IN / VCTRL (U2 regulator, R1 divider: GPIO 1 now reads the control pack);
  motor path J1 - F1 - J2 (motor switch) - VMOT_SW - R11 (0.01 ohm 2 W, standing) - VMOT (J3, J4, C1, F2, F3);
  U3 6-pin socket for the INA219 (VCC, GND, SCL, SDA, VIN-, VIN+; pin order Assumption). New rule: every I2C address
  on the bus is unique (VL53L0X 0x29-0x2B, PCA9685 0x40 / 0x70, INA219 0x41, ADS1115 0x48, MPU6050 0x68). Current
  table: shunt 0.67 W at 8.2 A (rated 14.1 A), control input 0.57 A on a 1.1 A PTC. `layout.py`: J2 moved 6.2 mm
  down to make room for R11 between it and J4; 4 mm necks through the shunt (under 8 mm long, sized for a 20 C rise:
  3.6 mm needed); Kelvin lines from R11's pads to U3 (VIN- on the bottom through a slot in the ground keepout);
  J20 / F4 in the front-left corner with VCTRL hand-drawn along the top edge to the regulator's input; U3 at the
  front-right corner, wired by hand to the laser plug J16 above it (3V3, SDA, SCL). Freerouting 1.9.0 then routes
  the rest: KiCad DRC **0 errors, 0 unconnected** (silkscreen warnings only); Gerbers, JLC BOM / CPL, STEP and
  renders regenerated. Board parts RM 23.25 (was 19.95); assembled carrier RM 75.07 / 59.76 / 47.87 at 1 / 10 / 50
  (`kit_bom.csv`, `bom.csv`, `TIERS.md` regenerated; prices unchanged, CP-B5 re-checks them). Wiring: J2's OUT wire
  is VMOT_SW; new cable `CTRL` (control pack and its switch to J20, length provisional until CP-B3), listed in
  chapter 2. Not done here: the body CAD still shows the old carrier and one pack (CP-B3). 301 Python tests pass.
- Model used: opus-5.5 (Claude Code)

### CP-B3: Body CAD: second pack and switch
- Goal: fit the second holder, BMS and switch on the body.
- Acceptance criteria: second 2-cell holder and BMS on the bottom plate, second switch on the rear flange clear of
  the steering arm's tab (today 4.5 mm from the switch) and of the bogie's swing; all CAD checks pass (overlaps,
  hole rules, steering swing); mass points and sizing updated; render steps and the landing page's 3D model
  re-exported; tests.
- Recommended model: sonnet-5-5 high
- Token estimate: about 100k (approximate)
- Status: done (2026-11-14). No free 77 x 41 mm spot was left on the bottom plate, so the IMU moved from the centre
  to grid hole (-40, 20) under the carrier (`rover.json` imu_mount; the gyro reads yaw rate anywhere on the rigid
  plate) and the control pack's holder went in lengthwise in front of the motor pack's (x 13..54, y -10..67), its
  protection board at the rear-left corner (x -54..-9, y 60..76), its switch in the rear flange at y +40 (mirror of
  the motor switch; `features.py`: two switch cut-outs, grid holes skipped at y +/-40). CAD re-run: base, line pack,
  laser bracket, forklift and steering all pass (no overlaps; the arm's tab 4.5 mm from both switches; bogie swing
  clear); base CAD 2,508 g vs sizing 2,515 g. Forklift sums with the CAD masses: static margin 5.76 (2.19 without
  the bogie), tips at rest above 3,816 g, braking tip 16.14 m/s², servo alone 9.72 / helped 0.66 kg·cm, rear axle
  13.27 N (`FORKLIFT.md`, chapter 5, `FIRMWARE.md` updated). **Finding:** the leg pack (CP-12) loses its 7.4 V
  pass: STS3215 with the acrylic deck now 1.88x at the low listing (needs 2x), so it passes only on the higher
  listing; Gate A's measured torque decides (`LEG_PACK.md`, `leg_pack_check.py` handles "no 2-cell pass").
  Step 4 render shows both packs and switches; `CTRL` cable routed from the control protection board through its
  switch (18 AWG, 1.0 m; the prototype's 18 AWG line grows to 4 m); IMU cable longer (26 AWG 4.8 m); landing page
  model re-exported (3.05 MB) with both holders drawn as cells, both protection boards and switches (control rocker
  black, motor rocker red); checked in the browser, no console errors. Chapter 1 / 2 masses updated. 301 tests pass.
- Model used: opus-5.5 (Claude Code)

### CP-B4: Firmware: two packs
- Goal: the firmware watches both packs and knows when the motor switch is off.
- Acceptance criteria: control pack on GPIO 1 (warning, shut-down message), motor pack and current from the INA219
  (warning, cut-off, "motor pack off: motor switch" state that refuses every move); `status`, phone dashboard, CSV
  log and self-test show both; ROS 2 battery message from the motor pack; host tests; ESP32 and examples build.
- Recommended model: sonnet-5-5 high
- Token estimate: about 80k (approximate)
- Status: done (2026-11-14). New `rover_power.h`: INA219 register maths (config 0x1E67: 16 V range, gain /8 = +-32 A
  on R11, 16-sample averaging; bus 4 mV and shunt 1 mA per count; Supplier-published register map, check on the
  bench), motor-pack state words ("off (motor switch)"), `PowerGate` (motors need the motor pack ok / low, a
  working monitor and a control pack not at cut-off; without an INA219 the control pack decides, as before D-025)
  and a current filter; `kInaAddr` 0x41, `kMotorShuntOhm`, `kMotorCurrentScale` (Assumption: set at CP-9).
  `SalboticsRobot.cpp`: INA219 found at start-up, read every scan; 5 missed reads stop the robot until restart;
  **the motor PWM duty now uses the motor pack's voltage** (it used the one battery before); self-test checks the
  motor pack ("motor pack at rest / under load"); messages `Control pack: ...`, `Motor pack: ...`,
  `Motors off: <why>`; `status` shows both packs and the motor current. Telemetry keeps `v` / `batt` as the motor
  pack (ROS 2 `battery_state` unchanged, now with current) and adds `ma`, `cv`, `cbatt`; CSV log adds `motor_a`,
  `control_v`; phone dashboard chip shows both packs. Library: `controlVolts()`, `motorAmps()`, `motorSwitchOn()`;
  `batteryVolts()` is the motor pack. Docs: `FIRMWARE.md`, library README, chapter 2 and 3 messages. Host tests:
  `test_rover_power` (9 new), web and self-test updated, all suites pass (Zig cache errors on some runs pass on
  retry); ESP32 build RAM 15.1 %, flash 16.3 %; all 7 examples build; 303 Python tests pass. Not done here: the
  BatteryTest experiment text for two packs (CP-B5); nothing run on a board (CP-9).
- Model used: opus-5.5 (Claude Code)

### CP-B5: Parts, costs and manuals for two packs
- Goal: bring the BOMs, costs and manuals up to two packs.
- Acceptance criteria: parts lists (second BMS, holder, INA219, switch, fuse, 2 more cells for the prototype);
  tier costs; `WIRING.md` power path and new cables; manual chapters 1-2 and 5; FYP guide battery experiment; landing
  page; tests.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 80k (approximate)
- Status: done (2026-11-14). Parts list (one robot): 2 protection boards, 2 holders,
  2 rocker switches, 4 cells, INA219 breakout (Cytron RM 29.00, Supplier-published 14 Nov; header order still an
  Assumption), crimps for 2 switches; prototype about RM 1,318.94 (estimate). Kit parts: BMS, holder and switch x 2, INA219 RM 29.00 / 27.50 / 27.50 (rev 2:
  the chip on the board, RM 5 Assumption), cable set + RM 2 for `CTRL`. Every tier with electronics costs
  about RM 45 more in parts at 1 kit. "You bring" is now 4 cells. `WIRING.md` power path drawn as two packs (and why), the build page's power diagram as two chains.
  Manual: chapter 2 (two packs and why, INA219, step 4 with 2 holders / boards / switches and the moved IMU, cable
  table, power-up checks 1-7 per pack, `status` with both packs), chapter 1 (two switches), chapter 5 (motor switch
  for the servo module, both switches). FYP experiment 6: two packs, predicted motor pack 7.1 h vs control pack
  9.8 h, analysis from the logged motor current. 303 Python tests pass.
- Model used: opus-5.5 (Claude Code)

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-B1 | Decision and power sums | opus-5-5 medium | 60k |
| CP-B2 | Carrier PCB rev 1: split rails | opus-5-5 high | 120k |
| CP-B3 | Body CAD: second pack and switch | sonnet-5-5 high | 100k |
| CP-B4 | Firmware: two packs | sonnet-5-5 high | 80k |
| CP-B5 | Parts, prices and manuals for two packs | sonnet-5-5 medium | 80k |
| | **Total** | | **about 440k** |

## Forklift on the phone F (2026-11-14): dashboard card, data, sketch, then a study of forklift modes

Owner (grill, 2026-11-14): one **Forklift card** on the phone dashboard for lift, load and bogie; the forks move by
**presets and a slider** (`fork <mm>`, today's firmware; no hold-to-jog). Extras in the same run of CPs: `log.csv`
columns, the ROS 2 bridge fields and a Forklift example sketch. Then a **study of forklift control modes** (manual
and automatic, as real forklifts and warehouse AGVs split them), whose findings we grill before planning the
auto-mode firmware and the student tutorials (CP-F5 onwards). Order: card first, then the study. Claude's defaults
(owner may change): the Carry preset is 20 mm (above the 10 mm soft-stop height); lifting from the phone needs
"Take control" like every move, STOP from any phone stops the lift; the card is hidden without a forklift; servo
trim (`strim`) stays console-only, like `cal`.

### CP-F1: Firmware: phone lift commands and lift telemetry
- Goal: a phone can run `fhome` and `fork`, and the telemetry and log carry the forklift's state.
- Acceptance criteria:
  - `web_allowed` adds `kFork` and `kForkHome` (not `kServoTrim`); only the phone holding the driver lock may lift.
  - Telemetry keys: `"lift"` is `null` without a lift, else `{"h": mm, "st": state, "homed", "loop", "load"}`;
    `"bog"` is the bogie angle in deg or `null`. New `lift_state_name()` in `rover_lift.h`.
  - `log.csv` gains `fork_mm`, `load`, `bogie_deg` (empty when that part is absent).
  - Host tests (web, lift) for the allow-list, the JSON and the CSV; ESP32 build passes.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 45k (approximate)
- Status: done (2026-11-14). `web_allowed` adds `fork`, `fhome` (`strim` stays out). `lift_state_name()` in
  `rover_lift.h`. Telemetry `"lift"` / `"bog"` keys (h is null until homed, load null without the lasers);
  `log.csv` adds `fork_mm`, `load`, `bogie_deg` (row packed to 56 bytes; widest row under 180 characters, both CSV
  buffers 224 and refuse a cut-off row instead of copying past it). Lift notes and refusals now reach the phones
  (`g_note` 160 characters, JSON buffer 768; the longest frame is tested under 700). Driving phone disconnecting
  or releasing control while the lift moves stops it. Host tests: web 9 (2 new, plus allow-list, no-forklift JSON and widest-row checks), all suites pass; ESP32 build ok.
  FIRMWARE.md "Forklift from the phone".
- Model used: opus-5-5 (Claude Code)

### CP-F2: Dashboard Forklift card
- Goal: students home, raise and lower the forks from the phone and see height, load and bogie angle.
- Acceptance criteria:
  - The card shows only when a lift or a bogie is found.
  - Home button; presets Down (0 mm), Carry (20 mm), Top (78 mm); a 0-78 mm slider that sends `fork <mm>` on release.
  - Live height bar, lift state, loop state, a load chip and the bogie angle.
  - Height buttons disabled until homed and when this phone does not drive.
  - `firmware/web/dashboard.html` edited, `embed.py` run; checked at phone width with mocked telemetry.
  - Manual chapter 5 gets the phone steps; FIRMWARE.md updated; FORKLIFT.md's stale outline lines fixed (7.7 s lift,
    `kSteerServoSign` now `strim`).
- Recommended model: sonnet-5-5 medium
- Token estimate: about 40k (approximate)
- Status: done (2026-11-14). Forklift card under the drive pad, hidden until `"lift"` or `"bog"` arrives: height
  and bar (80 mm travel), state, loop and load chips, bogie angle; Home, Down 0 / Carry 20 / Top 78, slider 0-78
  sends one `fork` on release (a preset moves the slider too); height controls off until homed and without control.
  Page 17.1 kB (limit 20 kB), embedded; ESP32 build ok. Checked in the browser at 375 px with a mock robot (fake
  WebSocket): Home then Top / Carry sent `fhome`, `fork 78` / `fork 20`, live height and load followed, no
  sideways scroll. Tests: dashboard smoke test feeds forklift frames (hidden without, unhomed, homed, commands),
  `test_forklift_card_matches_the_lift` (presets vs `kLiftMaxTargetMm` / `kForkRaisedMm`, bar vs `kLiftTopMm`, no
  `strim`), phone commands vs `web_allowed`. Manual chapter 5 step 7 "From the phone" (how to join the hotspot,
  the card) and a test row, copied into `BUILD_LOG.md`; FIRMWARE.md; FORKLIFT.md outline fixed (78 mm in 7.5 s,
  `strim`). 314 Python tests pass.
- Model used: opus-5-5 (Claude Code)

### CP-F3: ROS 2 bridge fields and Forklift example sketch
- Goal: the bridge and the Arduino examples keep up with the forklift.
- Acceptance criteria:
  - Both `protocol.py` copies parse fork height, lift state, load and bogie angle, with tests; no new ROS topics.
  - `firmware/lib/SalboticsRobot/examples/Forklift/Forklift.ino`: home, drive to the box, lift, carry, set down;
    uses the laser load sense when fitted, a fixed distance otherwise.
  - `build_examples.py` compiles it; library README updated.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 40k (approximate)
- Status: done (2026-11-14). Only the ROS 2 bridge's `protocol.py` reads the robot's telemetry (the base station's
  is an older binary packet), so one copy changed: `Telemetry.lift_state`, `lift_homed`, `fork_mm`,
  `lift_loop_closed`, `load`, `bogie_deg` (`None` without that part); tests for no forklift, not homed, homed with a
  load, steering without the lift, and every key read is one the firmware sends. ROS2.md: the fields, no topics yet.
  `examples/Forklift/Forklift.ino`: a step chain HOME, APPROACH (lasers: until `hasLoad()`, else 30 cm), LIFT
  (20 mm), CARRY, SET DOWN; any failed step stops all with 3 beeps; the box on two 15 mm blocks as a pallet.
  All 8 examples build (Forklift 94 s); library README row; 315 Python tests pass.
- Model used: opus-5-5 (Claude Code)

### CP-F4: Study: forklift control modes (manual and automatic)
- Goal: a research note on how real forklifts and warehouse AGVs split control into modes, ending in a recommended
  mode set for the robot.
- Acceptance criteria:
  - `product/rover/study/FORKLIFT_MODES.md` covers operator modes and interlocks, slow-down with a raised load, AGV
    manual / auto / maintenance modes and safety zones, pick-and-place sequences, and how teaching kits handle it.
  - Every claim has a source; every number carries its evidence label; sources are read and cited, never copied.
  - Ends with the recommended modes and the open decisions to grill before planning CP-F5 onwards (auto-mode
    firmware; student tutorials for phone, console and sketch).
- Recommended model: opus-5-5 high
- Token estimate: about 80k (approximate)
- Status: done (2026-11-14). [`study/FORKLIFT_MODES.md`](study/FORKLIFT_MODES.md): today's robot (manual only;
  the lift may move while driving; no speed cap with the forks raised; the robot slides before it tips, so its
  interlocks protect the load and teach the habit); OSHA operator rules and fork-height speed limits; ISO 3691-4
  automatic / manual / maintenance modes and zones; VDA 5050 modes (AUTOMATIC ... TEACH_IN) and action states
  (PAUSED, FAILED, RETRIABLE); manual takeover (Crown dual mode); the AGV pick sequence with load checks; teaching
  kits (LEGO, VEX) teach none of this. Recommends 5 modes (Start-up, Manual, Auto job, Taken over, Service), 7
  interlocks, a pick-and-drop job and 6 tutorials (T1-T6); scale 1:5 gives a muted-laser speed of about 0.14 m/s
  and a 20 mm lift-to-clear (Calculated from Assumptions). 9 open decisions to grill before CP-F5.
- Model used: opus-5-5 (Claude Code)

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-F1 | Firmware: phone lift commands and lift telemetry | sonnet-5-5 medium | 45k |
| CP-F2 | Dashboard Forklift card | sonnet-5-5 medium | 40k |
| CP-F3 | ROS 2 bridge fields and Forklift example sketch | sonnet-5-5 medium | 40k |
| CP-F4 | Study: forklift control modes | opus-5-5 high | 80k |
| | **Total** | | **about 205k** |

## Forklift modes M (2026-11-14): safety locks, modes, Auto job, phone controls, tutorials (CP-F5..F9)

Owner (grill on [`study/FORKLIFT_MODES.md`](study/FORKLIFT_MODES.md), 2026-11-14): **five modes** Start-up, Manual,
Auto job, Taken over, Service (VDA 5050 / ISO 3691-4). **Auto job set up by phone parameters** (approach limit cm,
drop turn deg, drop distance cm; saved on the robot; console `job` takes the same). **Lift while driving: waits**
until the wheels stop, and drive commands wait while the lift moves. **Speed cap 50 % above Carry (20 mm), every
mode.** **Creep 0.14 m/s** (Calculated from Assumptions, checked at CP-9). **Obstacles in Auto: pause, resume by
itself** after 3 s clear, retriable (waits for a person) after 30 s blocked. **Service is a real mode**, console
only: bench commands (`test`, `cal`, `motor`, `strim`) only in it; phones cannot drive or lift in it. **Tutorials:**
manual chapter 6 (T1, T3, T4, T6) + FYP experiments (T2, T5). **Order:** locks, modes, job, phone, docs. Claude's
defaults from the study (owner confirmed): the creep cap applies when the front laser sees something within 300 mm
(a warning field); 2 s start warning beep before a job's first move and on resume; with the lasers the job checks
the load after the lift, during the carry and after the drop (without them it runs open-loop and says so); the
driving phone leaving pauses a job; touching the drive pad (or Take over) during a job hands control to the person,
Resume job hands it back.

### CP-F5: Forklift safety locks
- Goal: the forklift obeys the real lift and travel rules: lift only when stopped, slow with the forks raised,
  creep near a load.
- Acceptance criteria:
  - `fork` / `fhome` while the wheels turn wait until they stand still; drive commands wait while the lift moves;
    the console and phones show `waiting for the robot to stop` / `waiting for the lift`.
  - Above 20 mm (`kCarryMm`) the top speed is 50 % (`kRaisedSpeedFactor`), in every mode.
  - With the forklift, forward speed is capped at 0.14 m/s (`kCreepMps`, Assumption) while the front laser reads
    under 300 mm (`kCreepZoneMm`).
  - Host tests for each lock; ESP32 build; FIRMWARE.md, FORKLIFT.md rules, manual chapter 5 and BUILD_LOG checks.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 50k (approximate)
- Status: done (2026-11-14). `rover_lift.h`: `LiftTravelInterlock` (one-deep lift and move latches, newest wins,
  cleared by a stop with a reason), `travel_caps()` / `twist_cap_factor()` (one factor for v and w, so curves keep
  their radius); `rover_console.h` `is_motion_cmd()` / `is_lift_cmd()`; `rover_motion.h` `slowed()` so a capped
  move does not time out. Firmware: lift commands while the wheels turn wait (under 5 rpm = standing, the
  self-test's `kStillRpm`), moves wait for the lift, the wheels hold while the forks run (a sketch's drive too),
  `liftTo()` / `homeLift()` wait up to 3 s for the wheels then refuse; caps applied to `go` / `turn`, `vel`,
  `drive` / `rc` (steered and skid); waiting messages reach the phones. Consequence noted for the owner: with the
  lasers a box on the forks keeps the front laser under 300 mm, so the robot creeps while carrying (fault card
  added). Host tests: lift 3 new, motion 1 new; all 212 pass; ESP32 build ok. Chapter 5 rows and fault cards,
  `BUILD_LOG.md` rows, FIRMWARE.md, FORKLIFT.md; manual and dashboard tests check the numbers (315 Python pass).
- Model used: opus-5-5 (Claude Code)

### CP-F6: Mode machine and Service mode
- Goal: the robot always knows who is in charge: Start-up, Manual, Auto job, Taken over or Service.
- Acceptance criteria:
  - Host-testable mode machine (`rover_modes.h`): the transitions in the study, refusals with a reason.
  - Console `service` / `service off`; `test`, `cal`, `motor`, `strim` refused outside Service with
    `type service first (robot on its stand)`; phones may not drive or lift in Service.
  - Mode in telemetry (`"opm"`), `status`, `log.csv`; the ROS 2 bridge reads it.
  - Manual chapters 2, 3 and 5 updated for `service`; `test_rover_manual.py` and the dashboard tests pass.
- Recommended model: sonnet-5-5 high
- Token estimate: about 70k (approximate)
- Status: done (2026-11-14). `rover_modes.h`: `OpMode`, `ModeMachine` (started, enter/leave service with the robot
  standing, start_job / take_over / resume_job / job_ended for CP-F7) and permissives for the console, the phones
  and ROS 2 (`remote_may_move`), and sketches (`sketch_may_move`); `is_bench_cmd` (`strim` alone still shows).
  Console `service` / `service off`; refusals print `Refused: <why>.` and reach the phones; any key still stops a
  move. Mode in `status` (`| mode manual`), telemetry `"opm"`, `log.csv` `op_mode` (row now 60 bytes, not 56: the
  test says so), ROS 2 `Telemetry.op_mode`. Manual chapter 3 (service around `cal` and `test`), chapter 5 (service
  for `strim`), FIRMWARE.md (command table, a modes section), FYP guide regenerated. Chapter 2 needed no change.
  Host tests: `test_rover_modes` 5 new, web updated; all 217 pass; ESP32 build ok; 317 Python tests pass.
- Model used: opus-5-5 (Claude Code)

### CP-F7: Auto job firmware
- Goal: the robot runs a pick-and-drop job by itself, pauses safely, and hands over to a person and back.
- Acceptance criteria:
  - `rover_job.h`: steps HOME, APPROACH, LIFT, CARRY, DROP, WITHDRAW, DONE; states running, paused, failed,
    retriable, finished (VDA 5050).
  - Obstacle pause and resume after 3 s clear, retriable after 30 s; 2 s start warning on start and resume; load
    checks with the lasers; takeover (drive pad or `take over`) and `job resume`; the driving phone leaving pauses.
  - Console `job [approach_cm turn_deg drop_cm]`, `job pause`, `job resume`, `job stop`; settings saved in flash.
  - Host tests with a simulated robot: a full job, an obstacle pause, a lost load, a takeover and resume.
- Recommended model: opus-5-5 high
- Token estimate: about 90k (approximate)
- Status: done (2026-11-14). `rover_job.h`: `Job` step chain HOME, LOWER, APPROACH, LIFT, BACK OUT, TURN, CARRY,
  DROP, WITHDRAW; states warning, running, paused, retriable, taken over, finished, failed, stopped; one action per
  scan (beep, home, lift, go, turn, stop) so the firmware stays in charge of the hardware; an obstacle pause
  resumes the remaining distance, a takeover restarts the step. Console `job [cm deg cm]` (saved: `job_a`,
  `job_t`, `job_d`), `job pause|resume|stop|take`. Firmware: `job_scan()` each scan, the move obstacle stop is left
  to the job in auto mode, any stop with a reason ends the job, the driving phone leaving pauses it, the phone's
  drive pad takes over; job commands and read-outs do not count as "any key stops". Host tests: `test_rover_job`
  9 (full job with the exact action sequence, no box, obstacle pause and resume with the carry still 40 cm,
  blocked 30 s, box falls off, takeover restarts the step, no lasers, settings and a person's pause, console); all
  suites pass; ESP32 build ok. FIRMWARE.md "Forklift Auto job"; FORKLIFT.md. Phone controls are CP-F8, tutorials
  CP-F9.
- Model used: opus-5-5 (Claude Code)

### CP-F8: Phone job controls
- Goal: students start, pause, take over and resume an Auto job from the phone.
- Acceptance criteria:
  - Forklift card: mode chip; Start job with its three settings; Pause, Resume, Take over; the job step and state.
  - `web_allowed` and the dashboard tests updated; checked at phone width with the mock robot.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 50k (approximate)
- Status: done (2026-11-14). `web_allowed` adds `job` (`service` stays out). Telemetry `"job"` (`null` without a
  lift, else the saved settings, step and state; worst-case frame tested under 740 of 768 bytes). Forklift card
  "Auto job": mode and job chips, approach / turn / drop fields (limits and defaults as the firmware), Start job,
  Pause, Resume, Take over, Stop job enabled by the job's state; lift buttons off during a job. Page 19.2 kB (limit
  20 kB), embedded; ESP32 build ok. Checked at 375 px with the mock robot: Start job sent `job 45 90 40`, Take over
  `job take`, chips and buttons followed; the settings row was re-laid so each field stays on one line. Tests: web
  host tests (job JSON, allow-list), smoke test (idle and running job, start command),
  `test_job_controls_match_the_firmware`; 318 Python pass. FIRMWARE.md.
- Model used: opus-5-5 (Claude Code)

### CP-F9: Forklift modes tutorials
- Goal: students learn the modes and the real rules with the robot.
- Acceptance criteria:
  - Manual chapter 6 "Forklift modes": T1 drive by hand, T3 your own step chain, T4 Auto job and takeover, T6
    Service mode; why, steps, expected readings, fault cards.
  - FYP guide experiments: T2 box slide with and without the speed cap, T5 drop accuracy over 10 jobs; predictions
    from the sums.
  - BUILD_LOG rows; `test_rover_manual.py` checks commands and messages against the firmware.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 70k (approximate)
- Status: done (2026-11-14). [`manual/06_forklift_modes.md`](manual/06_forklift_modes.md): 6.1 why (the 5 modes and
  the 4 operator rules built in; the robot cannot tip, the rules protect the load), 6.2 the pallet (two 15 mm
  blocks), 6.3 T1 by hand on the phone, 6.4 T3 the `Forklift` sketch (add a RETURN step, make a step fail), 6.5 T4
  Auto job (obstacle pause, take over, stop), 6.6 T6 service mode, 6.7 test (9 rows), 6.8 fault cards (9); manual
  README row. FYP guide: experiment 7 (T2, box slide: soft stop 0 mm, hard stop 19-34 mm at full speed, 5-9 mm
  with the cap, 1-2 mm creeping; Calculated from friction 0.3-0.4, Assumption) and experiment 8 (T5, drop accuracy:
  the approach stops about 70 mm after the box first reads under 90 mm; error budget about ±14 mm across the carry,
  ±5 mm along; Calculated). `BUILD_LOG.md` section 7b. Tests: chapter 6 commands and every quoted message against
  the firmware, the 6.7 rows in BUILD_LOG, experiments 7 and 8 against the constants; 322 Python pass. No firmware
  change. Plan M (CP-F5..F9) complete.
- Model used: opus-5-5 (Claude Code)

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-F5 | Forklift safety locks | sonnet-5-5 medium | 50k |
| CP-F6 | Mode machine and Service mode | sonnet-5-5 high | 70k |
| CP-F7 | Auto job firmware | opus-5-5 high | 90k |
| CP-F8 | Phone job controls | sonnet-5-5 medium | 50k |
| CP-F9 | Forklift modes tutorials | sonnet-5-5 medium | 70k |
| | **Total** | | **about 330k** |

## Off-road pack O (2026-11-14): pivoting front axle for uneven ground (CP-O1..O7)

Owner (grill, 2026-11-14): **terrain** campus outdoors: short grass, paving, gravel, kerbs up to about 40 mm, slopes
to 20 deg. **Mechanism:** a pivoting front axle (tractor / beam-axle style): the two front motors on a steel beam that
rocks about one long bolt, so all four wheels keep the ground; no springs. **Product:** an **off-road pack** for the
Starter / FYP Pro body (not combined with the line follower or the forklift). **Wheels:** 100 mm off-road tyres
(about 32 mm clearance). **Motors:** if the sums show the 170 rpm JGA25-370 too weak, the pack swaps to a lower-rpm
gearbox variant (same body, mount, encoder; firmware motor-type setting). **Protection:** a dry-weather deck cover,
no IP rating, "dry ground only". **Firmware:** saved chassis setting (wheel size, motor type), IMU tilt warning and
stop, and wheel-slip warnings. **Cost:** costed first. **Teaching:** manual chapter 7, FYP experiments 9 and 10, BUILD_LOG rows, the
product page and 3D viewer. Claude's defaults (CP-O1 sums confirm or change them): axle swing about +/-15 deg on
stops; tilt warning 20 deg, stop 30 deg; cover of 1 mm steel on the existing deck columns with slots for the
switches, USB and laser beams.

### CP-O1: Decision and off-road sums
- Goal: D-026 recorded and the numbers that size the pack: torque, motor, swing, clearance and tilt limits.
- Acceptance criteria:
  - D-026 in `docs/DECISIONS.md`.
  - `sim/offroad_check.py` + `sim/out/offroad_check.json`: step climbing (40 mm, 4WD) and 20 deg slope torque on grass
    (rolling resistance labelled Assumption); 170 rpm motor enough or the gearbox variant (Supplier-published);
    swing angle, ground clearance, tilt warning and stop angles from the centre of mass.
  - Tests in `base_station/tests/`.
- Recommended model: opus-5-5 medium
- Token estimate: about 60k (approximate)
- Status: done (2026-11-14). D-026 in `docs/DECISIONS.md`. `sim/offroad_check.py`:
  mass 3.15 kg, centre of mass 56 mm up; 2D 4WD step statics (front and rear axle in turn); worst load a point
  turn on paving, 8.5 kg·cm stall per motor at 7.2 V: the kit's 1:35 (170 rpm) gearbox gives 6.0 (one seller's 6 V
  table, Supplier-published), too weak; the **77 rpm 1:78** gives 12.0 (x1.41), 0.41 m/s, 3,432 counts per turn.
  **Steps straight on: about 24 mm** (rear axle limits; 30 mm with soft tread, 17 mm on grass; 130 mm wheels only
  26 mm): **the 40 mm target is not met straight on**. Owner (after CP-O1): keep the design; claim about 25 mm
  straight on and 40 mm only at an angle once CP-9 measures it (CP-O5 adds the angled-kerb check to BUILD_LOG). Tipping on the pivot triangle: 54 deg sideways
  (rigid 61), 52 nose down; warn 20 / stop 30 deg keep 22 deg margin. Clearance 31 mm, front wheel travel +/-26 mm.
  `test_rover_offroad.py` (8). Found too: the same seller table puts the base motor at 6.0 kg·cm, not BOM.md's 8.3
  estimate (base needs 4.42: still x1.36); BOM.md not changed until the seller confirms.
- Model used: opus-5-5 (Claude Code)

### CP-O2: CAD: pivot axle, wheels and cover
- Goal: buildable steel parts for the off-road pack.
- Acceptance criteria:
  - FreeCAD: pivot beam, front motor brackets on the beam, pivot bolt with a bushing, swing stops, 100 mm wheels and
    hubs, deck cover; parts map for the manual.
  - Clearances checked at full swing (wheels against the body, cables); DXF + STEP for the steel quote.
- Recommended model: sonnet-5-5 high
- Token estimate: about 100k (approximate)
- Status: done (2026-11-14). Found first: the front motors sit on the plate under the deck (4 mm below, 11 mm
  above), so the axle cannot rock in today's body. Owner: the pack brings its own plate and 70 mm deck columns
  (D-026 amendment). `cad/rover/build_offroad.py`: off-road plate (windows under the front motors, central strip,
  narrowed to +/-74 mm by the front tyres), one-piece axle cradle (motor holes as the brackets, ears with flanged
  bushings), two pivot hangers from the deck grid, M6 pivot bolt and spacers, two M3 stop bolts, 100 mm tyres,
  deck cover (1 mm steel, |y| <= 72 so the tyres can lean in). Checks: no overlaps at rest or inside the axle;
  swing clear to 11 deg (the motors then meet the window edges), **stops at +/-10 deg** (front wheel travel
  +/-18.6 mm); clearance 27.5 mm; windows 4 mm from the control holder, hangers 12.5 mm above it; flats pass
  (hole-to-bend >= 6 mm, hole-to-edge >= 4 mm). Mass 3.18 kg, centre of mass 73 mm up. `sim/offroad_check.py` now
  reads the CAD: 8.58 kg·cm per motor (77 rpm gearbox x1.4), steps 22 mm straight on, lowest tipping 45.5 deg
  (stop 30 keeps 15.5). Outputs `offroad.FCStd/.step`, `offroad_checks.json`, `offroad_parts_map.json`, DXFs
  `offroad_plate_flat`, `axle_cradle_flat`, `pivot_hanger_flat`. Tests: `test_cad_checks_pass_and_feed_the_sums`
  and updated sums tests (9); 331 Python pass. Not looked at as a picture yet (CP-O5 draws the manual's pictures).
- Model used: opus-5-5 (Claude Code)

### CP-O3: Firmware: chassis setting, tilt and slip
- Goal: the robot drives correctly on 100 mm wheels and warns before it rolls or slips.
- Acceptance criteria:
  - Console `chassis std|offroad` (saved): wheel diameter, counts per turn and speed per volt by motor type.
  - IMU accelerometer tilt: warning and stop at the CP-O1 angles (FYP Pro).
  - Slip detection: wheel speeds against the gyro turn rate and against each other.
  - Telemetry, `log.csv` and the phone show them; host tests; ESP32 build.
- Recommended model: opus-5-5 high
- Token estimate: about 90k (approximate)
- Status: done (2026-11-14). `rover_chassis.h`: chassis table (std 65 mm / 170 rpm 1:34; offroad 100 mm / 77 rpm
  1:78, 3,432 counts per turn, top 0.41 m/s); `rpm_to_mps`, `mps_to_rpm`, `max_wheel_mps`, the speed loop's
  feed-forward, odometry, `wstep`'s limit and the self-test's rpm window read the active chassis (standard values
  unchanged: all old host tests pass as they were). `TiltGuard`: gravity at rest = level, any IMU orientation,
  0.2 s filter, warn 20 / stop 30 deg with 3 deg hysteresis, edge-triggered stop (`STOP: tilted ... rollover
  guard`). `SlipDetector`: wheel against its same-side partner (30 % and 20 rpm) and encoder turn rate against the
  gyro, 0.5 s to report and to clear; warning only. Console `chassis [std|offroad]` (setting: service mode, saved;
  a `cal` value per chassis). Status, telemetry (`tilt`, `tst`, `slip`, `chas`; JSON buffer 896), `log.csv`
  (`tilt_deg`, `slip`; row 64 bytes), phone tilt and slip chips (page 19.6 kB of 20), ROS 2 bridge fields, library
  `tiltDegrees()` / `wheelSlip()`. Host tests: `test_rover_chassis` (6), web updated; all pass; ESP32 build ok
  (an Arduino `degrees()` macro clash fixed). FIRMWARE.md section, library README. 331 Python pass. The library
  examples were not rebuilt (no example changed).
- Model used: opus-5-5 (Claude Code)

### CP-O4: Parts and costing
- Goal: the pack's parts list and its cost.
- Acceptance criteria:
  - Parts list rows (links, Supplier-published prices with dates).
  - Cost at 1, 10 and 50 kits.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 50k (approximate)
- Status: done (2026-11-15). Kit parts, off-road tier (6 rows): steel (plate,
  cradle, hangers, cover; Assumption until the steel price is known), 4 x JGA25-370 77 rpm 1:78 (same seller and price as
  the 170 rpm, Assumption: Shopee needs a login), 4 x 100 mm tyres (Assumption: no local listing with size, hub
  and price; must take the kit's 4 mm hex coupler, Cytron RM 4.50-5.50, 15 Nov), pivot hardware, 6 x 70 mm
  standoffs, packaging. Parts per pack RM 407.56 / 321.56 / 246.00 / 209.80 (1 / 10 / 50 / rev 2,
  estimates). The pack's parts are **not** in the prototype parts list; they are bought separately after CP-9.
  332 Python tests pass.
- Model used: opus-5-5 (Claude Code)

### CP-O5: Manual chapter 7 "Off-road pack"
- Goal: students build and test the pack.
- Acceptance criteria:
  - Why (the pivoting axle), parts, build steps with CAD pictures, the chassis setting, tests on a 25 mm step
    straight on, a 40 mm kerb at an angle (D-026: measured, not promised) and a 20 deg slope, fault cards.
  - BUILD_LOG rows; `test_rover_manual.py` checks commands, messages and numbers.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 70k (approximate)
- Status: done (2026-11-15). [`manual/07_offroad.md`](manual/07_offroad.md): 7.1 why (pivoting axle, the
  table against today's body, why the slower gearbox and the high pivot, steps 22 mm straight on, tipping 45.5
  deg), 7.2 parts, 7.3 build (10 steps: strip, move the plate's parts, motors into the cradle, 70 mm columns,
  hangers, pivot, stop bolts 27 mm below the deck, tyres, cable slack, cover), 7.4 `chassis offroad` + `cal` +
  `test`, 7.5 tilt and slip, 7.6 test (14 rows incl. the 40 mm kerb at an angle, measured not promised), 7.7
  fault cards (10); manual README row. Pictures from the CAD: `offroad_axle.png` (deck lifted off) and
  `offroad_robot.png` (cover on); `build_offroad.py` now writes the full parts map and `render_steps.py` splits
  big triangles for the off-road pictures (the cover drew with painter's-sort spikes). `BUILD_LOG.md` section 7c
  and an off-road counts-per-turn row in section 8. Tests: chapter 7 commands and quoted messages against the
  firmware, numbers against the sums and the CAD, 7.6 rows in BUILD_LOG; 335 Python pass. Open for CP-9: the cover
  has no fixing in the CAD yet (the chapter says so).
- Model used: opus-5-5 (Claude Code)

### CP-O6: FYP experiments 9 and 10
- Goal: two off-road experiments with predictions.
- Acceptance criteria:
  - Experiment 9: step height and slope, axle free against locked; experiment 10: wheel slip on grass and gravel.
  - Predictions from the CP-O1 sums; `test_fyp_guide.py` updated.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 50k (approximate)
- Status: done (2026-11-15). `fyp/guide.py` (EXPERIMENTS.md regenerated): **experiment 9**, steps and slopes with
  the axle free and locked (straight-on limits per axle from `sim/offroad_check.py`: 22 / 27 / 16 mm; at an angle
  the model does not apply, the students' result; grip-limited slopes 38 / 27 / 14 deg on paving / grass / gravel,
  Assumptions; tilt warn 20 / stop 30; locking the axle = stop bolts 38 mm below the deck, worked out from the CAD;
  paper test for wheel contact); **experiment 10**, wheel slip on grass and gravel (acceleration and slope before
  slip per surface, the firmware's 0.5 m/s² moves far below them, the slip warning's thresholds, odometry error
  against a tape, the `slip` column of `log.csv`). Head table and intro updated; `test_offroad_experiments_use_the
  _sums_and_the_cad`; 336 Python tests pass.
- Model used: opus-5-5 (Claude Code)

### CP-O7: Product page and 3D viewer
- Goal: customers see the off-road pack.
- Acceptance criteria:
  - Off-road preset and layer in the 3D viewer; a pack card; "Packs that bolt on" line.
  - Site tests pass; checked in the browser.
- Recommended model: sonnet-5-5 high
- Token estimate: about 80k (approximate)
- Status: done (2026-11-15). Page: a pack card "Off-road pack" (kerbs about 25 mm straight on, D-026),
  "Packs that bolt on" line, FYP guide list items 9 and 10; configurator: preset "Pro + Off-road", pack toggle
  "Off-road" (takes the line follower and the forklift off, and they take it off),
  its own note; preset tabs 4 across (2 x 2 on phones). Viewer: a simplified off-road model `offroad.js`
  (`model_export.py --offroad`, 58 parts, 1.61 MB, no cables or detail, M3 hardware out) loaded only when picked
  and shown in place of the robot. Checked in the browser: loads with no console errors, framed on first load and
  after switching, toggles right, phone width fine. Tests: off-road pack in the configurator,
  `test_offroad_pack_on_the_page` (card, preset, lazy load, parts, materials, size, no internal names, experiments);
  internal plan ids kept out of the page; 337 Python pass. Site README. **Plan O (CP-O1..O7) complete.**
- Model used: opus-5-5 (Claude Code)

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-O1 | Decision and off-road sums | opus-5-5 medium | 60k |
| CP-O2 | CAD: pivot axle, wheels and cover | sonnet-5-5 high | 100k |
| CP-O3 | Firmware: chassis setting, tilt and slip | opus-5-5 high | 90k |
| CP-O4 | Parts, costing and price proposal | sonnet-5-5 medium | 50k |
| CP-O5 | Manual chapter 7 "Off-road pack" | sonnet-5-5 medium | 70k |
| CP-O6 | FYP experiments 9 and 10 | sonnet-5-5 medium | 50k |
| CP-O7 | Product page and 3D viewer | sonnet-5-5 high | 80k |
| | **Total** | | **about 500k** |

## Keep moving T (2026-11-15): traction control, stuck recovery, tipped over, self-righting (CP-T1..T4)

Owner (grill, 2026-11-15, after the off-road pack): the design already keeps all four wheels on the ground within
the axle's swing, and every wheel drives on its own speed loop, so a lifted wheel does not steal drive (no springs:
they would make it bouncy). Added: **self-recovery only while the robot drives itself** (go, turn, square, line
following, the Auto job); a person driving (phone pad, console drive, rc, ROS 2) gets a "stuck" report and the
wheels stop spinning. **Recovery: 3 tries** (back off 10 cm, turn 20 deg left / right / left, carry on with the
move), then stop, 3 beeps, "stuck: help me" (an Auto job goes retriable). **Traction control on by default on every
robot** (a spinning wheel is capped to its partner's speed); console `traction off` (saved) for the slip experiment.
**Tipped over at 60 deg** (FYP Pro IMU): motors and the lift off, 3 beeps, "Tipped over: set me back on my wheels",
moves refused until under 30 deg for 2 s, an Auto job fails. **Self-righting:** sums and a concept "turtle shell"
cover in CAD, then the owner decides. **Teaching:** manual chapter 7 section and FYP experiment 11 (the phone already
shows the messages as its note). Claude's default: stuck is detected from signs the spinning wheels cannot fake:
all wheels stalled while driven; with the lasers, the front distance unchanged while the wheels count more than
10 cm; in a turn, the gyro not turning.

### CP-T1: Traction control and tipped-over state
- Goal: a spinning wheel stops digging, and a tipped robot switches itself off safely.
- Acceptance criteria:
  - Host-testable traction control: a wheel spinning faster than its same-side partner is capped to the partner's
    speed (plus a margin); console `traction on|off`, saved; on by default.
  - Tipped over above 60 deg: motors and the lift off, 3 beeps, `Tipped over: set me back on my wheels` (console
    and phone), moves refused until under 30 deg for 2 s, an Auto job fails.
  - Host tests; ESP32 build; FIRMWARE.md.
- Recommended model: sonnet-5-5 high
- Token estimate: about 60k (approximate)
- Status: done (2026-11-15). `traction_limit` and `TipLock` in `rover_chassis.h`, `traction [on|off]` (saved, on by
  default), tipped over latches at 60 deg (motors and lift off, 3 beeps, moves and `job` refused, Auto job fails),
  clears after 2 s under 30 deg. 3 new chassis tests; 235 host tests and 338 Python tests pass; ESP32 build passes;
  FIRMWARE.md "Keep moving".
- Model used: opus-5-5

### CP-T2: Stuck detection and self-recovery
- Goal: the robot notices it is stuck and, while it drives itself, frees itself or asks for help.
- Acceptance criteria:
  - Detection from independent signs: stalled wheels; with the lasers, the front distance unchanged while the
    encoders count more than 10 cm; in a turn, the gyro not turning.
  - Self-driving moves: 3 tries (back 10 cm, turn 20 deg alternating, carry on), then stop, 3 beeps,
    `stuck: help me`; an Auto job goes retriable. A person driving: the wheels stop and `stuck` is reported only.
  - Host tests with a simulated robot: beached, dug in, blocked, freed on try 2, gives up after 3.
- Recommended model: opus-5-5 high
- Token estimate: about 90k (approximate)
- Status: done (2026-11-15). `rover_stuck.h`: `StuckDetector` (stalled 1 s; front laser unchanged under 4 cm over
  10 cm of encoder travel; gyro under a quarter of a 30 deg wheel turn; the planner's time-out) and `Recovery`
  (back 10 cm, aim 20 deg left / right / left for a go, carry on along the planned line, turn back; turns and line
  following skip the aim; 3 tries, then `Stuck: help me`, 3 beeps, an Auto job retriable). A person driving: the
  wheels stop and `Stuck: ...` only. 8 tests on a simulated robot (beached, dug in, blocked, freed on try 2, gives
  up after 3); 243 host tests and 338 Python tests pass; ESP32 build passes; FIRMWARE.md. Thresholds are
  Assumptions until the bench (CP-9).
- Model used: opus-5-5

### CP-T3: Self-righting study
- Goal: know whether a rounded cover can make the robot roll back onto its wheels, and what it would take.
- Acceptance criteria:
  - `sim/righting_check.py`: lying on its side (and on its roof), which way it rolls with today's box cover and with a
    rounded one; how round the shell must be; every input labelled.
  - Concept "turtle shell" cover in CAD with mass, and how it could be made (bent segments, rolled sheet, plastic).
  - A recommendation for the owner to decide.
- Recommended model: opus-5-5 medium
- Token estimate: about 70k (approximate)
- Status: done (2026-11-15). `sim/righting_check.py`: the robot's front view rolled through 360 deg, every dip in the
  CoM height is a rest pose. Today it rests on both sides and its roof (78 mm rise to roll off the roof). Rule: the
  arc's centre above the CoM, wrapped 20 deg down past the tyres, light. Found (robust to the CoM 5 mm off): a
  1.5 mm polycarbonate shell R 156 (240 mm tall, 312 wide, 81 g lighter than today), PETG R 160, or two steel roll
  hoops R 160 (+327 g); a steel shell fails the tipping margin. `cad/rover/build_shell.py`: shell and hoops on
  struts, no clash with the off-road pack. `product/rover/study/SELF_RIGHTING.md`: recommendation (do not build
  yet; if wanted, the roll hoops) for the owner. 7 Python tests; 345 pass.
- Model used: opus-5-5

### CP-T4: Manual section and FYP experiment 11
- Goal: students learn and measure traction control, stuck recovery and the tipped-over state.
- Acceptance criteria:
  - Manual chapter 7 section: what each does, tests, fault cards.
  - FYP experiment 11 "Getting unstuck": success rate on sand, a ridge and a hole, traction control on and off, with
    predictions.
  - BUILD_LOG rows; manual and FYP tests check commands, messages and numbers.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 60k (approximate)
- Status: done (2026-11-15). Manual 7.8 "Keep moving": traction control, the stuck signs and the 3 tries (the robot
  driving itself) against stop-and-report (a person driving), tipped over; 9 test rows and 6 fault cards, all
  messages quoted from the firmware. FYP experiment 11 "Getting unstuck": 20 / 35 mm ridges, a 30 mm hole and sand,
  traction on and off, predictions from the firmware rules (stall 1.0 s, laser 0.9 s, time-out 10.6 s on `go 50 30`)
  and the CAD (27.5 mm clearance, 18.6 mm axle travel). BUILD_LOG 7d rows. 2 new tests; 348 Python tests pass.
  Plan T is complete; the self-righting cover waits for the owner (study: do not build yet).
- Model used: opus-5-5

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-T1 | Traction control and tipped-over state | sonnet-5-5 high | 60k |
| CP-T2 | Stuck detection and self-recovery | opus-5-5 high | 90k |
| CP-T3 | Self-righting study | opus-5-5 medium | 70k |
| CP-T4 | Manual section and FYP experiment 11 | sonnet-5-5 medium | 60k |
| | **Total** | | **about 280k** |

## Off-road stage 2 (2026-11-15): rover 2A and wall crawler 2B (D-027)

Owner (grill, 2026-11-15): the cost is reported with each CP and does not gate it (D-027, D-029: make the concept
work first, cut the cost later).
**Rover 2A** first: six wheels on a rocker-bogie with soft dampers, the 4 corner wheels steered, a 150 mm kerb
straight on, 0.5 m/s, steel body and aluminium linkage, a 12 V drive board under the ESP32-S3 brain, the FYP Pro
sensors plus linkage angles, an active belly lift and an inchworm gait to get unstuck (a jump leg studied later).
**Crawler 2B** as desk studies: placed on the wall with a tether, a swappable magnet or fan module; wheels against
tracks and floor-to-wall are studied, then the owner decides. One CP per run; nothing is bought.

### CP-R1: Rover 2A sizing sums
- Goal: know the size, mass, motors and battery that meet the 150 mm kerb and 0.5 m/s.
- Acceptance criteria:
  - `sim/rover2_check.py`: mass budget, wheel size (130-150 mm), rocker-bogie link lengths for a 150 mm step, torque per wheel (kerb, 20 deg slope, steering), motor and gearbox choice (12 V class), 3S battery run time, tipping angles.
  - Every input labelled; a first cost split sketched (parts per robot against tooling).
  - Python tests: output current, inputs labelled, the kerb and speed targets met or the gap stated.
- Recommended model: opus-5-5 high
- Token estimate: about 100k (approximate)
- Status: done (2026-11-15). `sim/rover2_check.py` (`sim/out/rover2_check.json`): a quasi-static side-view
  rocker-bogie model (front, middle, rear wheel at the step; the climb is possible if some split of the six drive
  forces stays inside grip, checked exactly). Of 144 layouts, the lightest that climbs 150 mm: **130 mm wheels,
  axles 190 + 200 mm, bogie pivot 155 mm up, about 520 x 390 mm**; it climbs **164 mm** (the 55 deg bogie stop
  limits it), on grass grip too; below about 0.6 grip it cannot (the classic rocker-bogie rule). **Mass 7.1 kg**,
  of which the 2 mm steel body is 2.6 kg (1.5 mm would save 0.65 kg: for the owner). Worst wheel torque 0.56 N.m
  (the middle wheel at the kerb): need 11.4 kg.cm stall. **JGA37-520 1:56** (Assumption table) is strong enough
  (x1.47) but on 3S reaches **0.47 m/s, not 0.5** (stated gap). Servo x6; about 8.7 h run time on a 3S2P pack;
  tipping 51.9 deg at the lowest; first cost sketch about RM 5,250 (estimate). 9 tests. CP-R3 replaces the Assumption masses,
  motor table and prices.
- Model used: opus-5-5

### CP-R2: Rocker-bogie contact check
- Goal: prove all six wheels keep the ground over the terrain we promise.
- Acceptance criteria:
  - Quasi-static linkage model: a 150 mm step, a 100 mm ditch, cross-axle (one corner up 100 mm), a 20 deg slope.
  - The load on every wheel stays above a margin (Assumption, about 10 % of its share); the differential bar and bogie angles stay inside their stops.
  - Damper rate and travel proposed from the bump case; tests.
- Recommended model: opus-5-5 high
- Token estimate: about 100k (approximate)
- Status: done (2026-11-15). `sim/rover2_contact.py` (`sim/out/rover2_contact.json`): six wheels on flat patches at
  any heights fix the pose, and six equations (force, pitch, roll, both bogies, equal torques through the
  differential) give every wheel's load exactly. **Found a flaw in CP-R1's layout:** its bogie pivot 90 mm above the
  axles unloaded the top wheel on the kerb (-2 % of its share); fed back into CP-R1 as two rules, giving the layout
  above. Now every owner case keeps every wheel at 47 % of its share or more (block, kerb, ditch, cross-axle,
  diagonal, 20 deg up / down / side, side slope plus a raised corner); the kerb climb phases at 69 % or more; a
  corner moves +/-212 mm before a stop. **Limits stated:** a 150 mm kerb from a slope steeper than 13.7 deg lifts
  the front wheels; the bogie dampers cannot meet both rules: 0.72 N.m.s/rad (about 790 N.s/m at a 30 mm arm,
  49 mm stroke) lands a dropping wheel at 0.3 m/s, but a 30 mm bump at top speed then shifts 64 % of a wheel's
  share at CP-R3's 0.66 m/s (45 % at 0.5 m/s; rule 30 %; the wheel keeps its contact). 7 tests.
- Model used: opus-5-5

### CP-R3: Parts research and costed BOM (2A)
- Goal: a priced, sourced parts list; nothing bought.
- Acceptance criteria:
  - Motors with encoders, wheels, bearings, 4 steering servos, dampers, angle sensors, the lift actuator, 3S pack and charger, drive-board parts: each with a source, price and evidence label (MIT/Apache/BSD/CC-BY for design files).
  - Per-robot parts cost.
  - Tests: every line has a label and a source.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 80k (approximate)
- Status: done (2026-11-15). `product/rover/rover2_bom.csv` (22 lines, each with a source, date, link and label;
  62 % of the cost from prices seen on public pages) and `rover2_bom.py` (`rover2_bom.json`). **Motors:** generic
  37 mm gearmotor listings disagree (3-10 kg.cm stall at 1:56) and Cytron sells none; **Pololu 37D 12 V 70:1 with
  encoder** publishes a full table (150 rpm, 27 kg.cm at 12 V): it meets the kerb (x2.12) and 0.5 m/s, at USD 60.95
  each; 2 generic JGB37-520 (RM 84, Fruugo MY) for a bench comparison as the cheaper production option. Its 5.5 A
  stall exceeds the MDD3A's 5 A peak (RM 39.06, Cytron): **the drive board must limit current (CP-R4)**. Wheels
  2.2 inch 130 mm crawler sets, MG996R (Waveshare USD 4.99), RC oil dampers, AS5600 angle sensors (RM 69 / 10),
  3S2P of Cytron cells. **One rover's parts about RM 3,725** (motors 50 %, estimate). Fed back
  into CP-R1 / R2 (motor table, mass 7.88 kg). 4 tests; 369 Python tests pass.
- Model used: opus-5-5

### CP-R4: Drive board architecture and protocol
- Goal: fix how the brain talks to the 12 V drive board.
- Acceptance criteria:
  - Block diagram, pinout (RP2040: 6 encoders on PIO, 6 motor PWM pairs, servo driver, current sense), power tree (3S motors, separate control supply per D-025).
  - UART protocol (frames, rates, a watchdog: the drive board stops the motors if the brain goes quiet) with host tests of both sides' parsers.
- Recommended model: opus-5-5 high
- Token estimate: about 90k (approximate)
- Status: done (2026-11-15). [`DRIVE_BOARD.md`](DRIVE_BOARD.md) and `drive_board.json`: an RP2040 with all 30 GPIO
  used (UART0 to the brain, 6 encoders on PIO, 12 PWM lines on 6 slices at 20 kHz, I2C1 to a PCA9685 for the 4
  servos and the lift, an INA219 at 0x41, a TCA9548A mux for the 3 AS5600 at 0x36, the lift switch, a heartbeat);
  4 MDD3A; power: motor pack 3S2P through a 15 A fuse, a 6 V 5 A servo buck, logic from the brain's control pack
  (D-025). `drive_link.h` (both ends): Drive / Config / Status frames at 100 Hz, 460800 baud, CRC-16, a byte parser
  that re-scans a failed frame so a glitch costs one frame only, a 100 ms watchdog, and a **current limit without
  sensors** from the Pololu table (R 2.18 ohm: each motor capped at 3 A, under the MDD3A's 5 A peak; CP-R3's
  finding). 6 host tests (249 pass), 6 pin-rule tests (375 Python pass); ESP32 build passes.
- Model used: opus-5-5

### CP-R5: Drive board PCB
- Goal: a drive board ready to order.
- Acceptance criteria:
  - KiCad generator like `pcb/carrier.py`; ERC and DRC clean; BOM and positions; fits the 2A body's holes.
  - Tests: nets match the CP-R4 pinout.
- Recommended model: sonnet-5-5 high
- Token estimate: about 120k (approximate)
- Status: done (2026-11-16). `pcb/drive.py` (126 parts, 89 nets, ERC; bare RP2040 with all 30 GPIO, the owner's
  choice over a Pico) and `pcb/drive_layout.py` (placement, motor copper, Freerouting, pour, DRC, fab pack):
  170 x 110 mm, **4 layers** (owner's call after 2 layers failed: 2 oz copper's 0.85 mm vias could not fan out the
  RP2040), 1 oz outer with the motor copper on both outer layers, In1 ground plane. KiCad DRC 0 errors,
  0 unconnected (silkscreen warnings only). Gerbers, JLC BOM / placement, STEP, renders in `pcb/fab_drive/`;
  docs `pcb/DRIVE.md`, `pcb/DRIVE_LAYOUT.md`. `test_drive_pcb.py` (12 tests) checks the nets against the CP-R4 pin
  map, ERC, I2C addresses, encoder levels, copper, holes, DRC and generated files. Fixes found on the way: TCA9548A
  moved to 0x71 (PCA9685 all-call is 0x70), encoders on 5 V with 10k / 15k dividers, fuse 20 A, Pololu counts
  4480 per wheel turn. Open: the router runs about 1.35 m of signal track on the ground layer (check at bring-up).
  Token use went far over the estimate (routing rounds).
- Model used: opus-5-5

### CP-R6: 2A CAD: body, rocker-bogie, steering
- Goal: the rover's main CAD, clash-checked over its full travel.
- Acceptance criteria:
  - `cad/rover/build_rover2.py`: steel body, aluminium rockers and bogies on bearings, differential bar, 4 corner steering modules.
  - Clash checks across the linkage range and full steering lock; masses and centre of mass; flat patterns for the steel and aluminium plates.
- Recommended model: opus-5-5 high
- Token estimate: about 150k (approximate)
- Status: done (2026-11-17).
  - **Owner decisions (grill, D-028):**
    - 1.5 mm body steel.
    - Rocker stub shafts in bolted blocks.
    - Differential bar over the deck.
    - Corners +/-60 deg.
    - **Track widened 340 to 474 mm.** Drawing it showed the 70 mm motors, inboard of their wheels, reached under
      the body and into the rocker plates: a middle motor hit the tray at about 25 deg of bogie swing and the rocker
      hub at 29 deg. Rover now 620 x 534 mm.
  - **`cad/rover/build_rover2.py` (FreeCAD):**
    - 1.5 mm steel tray (lips, side windows) and flanged deck.
    - 4 mm aluminium rockers (horn to the differential) and bogies on F688 pairs in plate + doubler hubs.
    - Differential bar on a deck bolt with ball-jointed links.
    - Six identical corners: bent 5052 head and knuckle, a vertical 8 mm kingpin through the tyre's centre, the
      motor on the knuckle. MG996R turned over on the 4 corners; the middle 2 are locked by 2 M3 bolts.
  - **Clash checks:** 105 poses (rocker +/-20, bogie +/-55, steer +/-60), no clash; closest moving gap 6 mm;
    spin turn needs 46.5 deg.
  - **Flats:** 14 flat patterns (`cad/rover/out/quote2/`) keep the hole and bend rules.
  - **Mass:** **8.98 kg** with CP-R1's allowances, against CP-R1's 7.08 kg (the corners were about 1.4 kg, not
    240 g). CoM 0.8 mm ahead of the rocker pivots, 159 mm up.
  - **Fed back into CP-R1 / R2:** motor needs 13.4 kg.cm stall (x1.87 on the Pololu 70:1); run time 7.1 h;
    tipping 56 deg; every owner case still keeps every wheel loaded.
  - BOM bearings line now 20 F688 (price re-check at CP-R11).
  - 8 tests; 395 Python tests pass.
- Model used: opus-5-5 (over its estimate: about 200k with the grill and the two layout re-runs)

### CP-R7: 2A CAD: dampers, belly lift, angle sensors
- Goal: the rest of the mechanism drawn and checked.
- Acceptance criteria:
  - Dampers on the bogie pivots within the CP-R2 travel; the active belly lift able to raise the body off a 150 mm ridge (Calculated); angle sensors on the differential bar and both bogies.
  - Clash checks; updated mass; quote flats.
- Recommended model: opus-5-5 medium
- Token estimate: about 100k (approximate)
- Status: done (2026-11-17), mechanical only (owner: CAD and mechanics first, electronics after). Grill (D-029): a
  foot under the belly cannot free a rocker-bogie (the wheels fix the body height), so the **belly lift is a knee in
  each rocker**: rear arm (rear corner, horn) and front arm (bogie) on one shaft, an **Actuonix L16 50 mm actuator
  with a pot** between them; drive at mid-stroke = the CP-R6 geometry; **dampers without springs** at CP-R2's
  soft-landing rate, 17.5 mm arm (about 2,700 N.s/m); AS5600 caps on the bar and both bogies. Drawing it moved the
  middle motor over the thicker pivot stack: **track 484 mm** (owner). Results: 315 poses (rocker x knee x bogie x
  steering) with no clash; body +28.8 / -34.3 mm (pitching 7 deg); the 150 mm ridge case cleared from x -151 mm
  forward; actuator 78 N of 200 N (corrected 2026-11-18 to 80.4 N: the sweep missed the +23.6 deg end; D-029); damper 71-100 mm inside its stroke; 16 flats pass; mass 9.02 kg (fed back:
  motor x1.85, tipping 56 deg); pictures in `cad/rover/out/rover2_img/` (7 build steps, knee poses, pivot stack).
  The two L16s cost about RM 574 a rover (estimate, D-029).
  Electronics for the knees (second MDD3A channel, an ADC for the pots) wait for the owner.
- Model used: opus-5-5 (about 230k, over the estimate: the knee concept and three CAD re-runs)

### CP-R8: Drive board firmware
- Goal: the RP2040 runs six wheels and four servos safely.
- Acceptance criteria:
  - Encoder counting, a speed PI per wheel, motor and servo outputs, current limits, the CP-R4 protocol and the watchdog stop.
  - Host tests; builds for the RP2040.
- Recommended model: sonnet-5-5 high
- Token estimate: about 120k (approximate)
- Status: done (2026-11-18). Owner (grill): the link protocol carries **both knee targets and positions now**
  (permille; 0xFFFF = hold), the PCB revision for the second knee channel and the pot ADC comes later; pico-sdk
  (BSD-3; the RP2040 Arduino cores are LGPL), downloaded with the owner's yes (pico-sdk 2.1.1, CMake, Ninja).
  `firmware/lib/rover_core/src/drive_core.h` (host-tested core: six feed-forward + PI speed loops with anti-windup
  and the 3 A clamp, servos limp until the first frame and held on link loss, knees on today's PCB as one channel
  with time-estimated position homed on the J22 switch, no motion until asked, a 1.3 x stroke time-out, AS5600
  angles, pack low, the status); `firmware/drive_board/` (main.cpp: UART ring, own x4 PIO quadrature program
  `quad4.pio` assembled by hand, 20 kHz PWM, PCA9685 / INA219 / TCA9548A / AS5600); `firmware/tools/
  build_drive_board.py` builds it with CMake + Ninja + the PlatformIO ARM GCC and writes a UF2 (18.6 kB, no
  warnings). Host tests: `test_drive_core` (11, against a motor model), `test_drive_quad` (4, a PIO interpreter),
  `test_drive_link` updated; 264 firmware host tests and `test_drive_board_fw.py` (pins and addresses against
  drive_board.json) pass. Not checked on hardware: motor and encoder directions, gains, servo scale, knee time.
- Model used: opus-5-5

### CP-R9: Brain firmware: six wheels and corner steering
- Goal: the brain drives 2A like the current robot.
- Acceptance criteria:
  - A `chassis rover2` setting; a twist to six wheel speeds and four steering angles (turning about a point, spin on the spot); odometry; traction control, the stuck signs and the tip lock on six wheels; linkage angles in `status`, the phone and the log.
  - Host tests; ESP32 build.
- Recommended model: opus-5-5 high
- Token estimate: about 120k (approximate)
- Status: done (2026-11-18). Owner (grill): moving, a turn tighter than the +/-60 deg lock allows is clamped to the
  tightest arc (0.392 m to the middle axle's centre); a turn with no forward speed is a spin on the spot (about
  46 deg). `firmware/lib/rover_core/src/rover2.h`: the brain keeps its whole 4-wheel world (go, turn, line, vel, rc,
  jobs, recovery, tip lock, stuck signs) and drives 2A as a **virtual skid robot**: left / right -> twist -> six wheel
  speeds and four corner angles (one formula for arcs and the spin: each wheel's velocity in the body frame, rolled
  backwards rather than turned past 90 deg), a servo tracker that slows the wheels while a corner swings (5 rad/s
  Assumption), the measured twist from the six wheels by least squares (odometry, the virtual wheels), traction on
  the six real wheels (a wheel faster than the fitted twist by 15 % + 10 rpm gets its target lowered). The chassis
  is called **`sixwheel`** in the console and on the phone (customer text never says rover); the link is UART1 on
  the pack header J18 (GPIO 41 TX, 42 RX; so no forklift lift on 2A); `knee 0-1000|drive|up|down|hold`; a stop with
  a reason holds the knees; no Status for 200 ms stops everything; the self-test refuses (drive board test at
  CP-R12). `status`, the phone (`"r2"` in the telemetry, a chip with the bar / bogie angles and knees) and the log
  (3 angle columns; LogRow 72 bytes) show the linkage. 13 new host tests (`test_rover2` 10, chassis 1, console 1,
  web 1 updated); 276 firmware host tests pass; `pio run -e rover` builds (RAM 15.5 %, flash 16.9 %). Not checked
  on hardware. (Fixed 2026-11-18: the brain now judges the 3S motor pack from the drive board's INA219,
  per cell against the kit's 2S thresholds: cut-off 9.6 V, warning 10.2 V; `rover2.h` `pack_as_2s`, 1 test.)
- Model used: opus-5-5

### CP-R10: Active lift and inchworm gait
- Goal: 2A frees itself where the current robot cannot.
- Acceptance criteria:
  - The belly lift and an inchworm gait added to the stuck recovery (CP-T2): which to try, in what order, and when to ask for help.
  - Host tests on a simulated beached 2A; ESP32 build.
- Recommended model: opus-5-5 high
- Token estimate: about 100k (approximate)
- Status: done (2026-11-18). Owner (grill): the ladder is **quick, lift, inchworm**: try 1 the existing back-off
  10 cm / aim 20 deg / carry on; try 2 raises the knees (belly lift, about +29 mm), then the same; try 3 is an
  **inchworm forward, up to 4 cycles** (about 24 cm, about 12 s a cycle), stopping early when two cycles gained
  under 2 cm; then it stops, beeps and asks for help on the phone, knees back to drive height. `rover_stuck.h`
  (`Recovery::set_knees`: steps kKnees and kInchworm), `rover2.h` (`Inchworm`: knees up, "stretch" (rear wheels
  brake, bogie wheels roll, knees down), "gather" (bogie wheels brake, rear wheels roll, knees up), rolling at the
  CP-R7 wheelbase change over the stroke time, 59.3 mm / 6.25 s; a phase over 1.5 x the stroke or a knee fault
  ends it; `Rover2::step_wheels` with the corners straight). `SalboticsRobot.cpp`: the scan waits for the knees,
  the crawl overrides the twist, stuck detection pauses while either runs, knees back to 500 when the recovery ends.
  Host tests: the six-wheel ladder (2) and a simulated beached 2A (crawls 4 cycles about 24 cm; dug in: stops after
  2 cycles; knees stuck: fault; one end brakes while the other rolls) (4); 282 firmware host tests pass; ESP32 build
  passes. Not checked on hardware (the crawl speed assumes the wheels and the knees agree; the bench sets it).
- Model used: opus-5-5

### CP-R11: 2A shop drawings and parts list
- Goal: files for the steel and aluminium shops and the parts list; nothing bought.
- Acceptance criteria:
  - Flats and the parts list with links.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 60k (approximate)
- Status: done (2026-11-17), files only; nothing sent or bought. 16 part types from the CAD (3 in 1.5 mm steel,
  13 in 4 / 10 mm aluminium, bends counted from the DXFs); the shops must confirm 4 mm 5052 at r 4 mm and the
  16 mm bearing holes. The shop request and the parts order are kept outside this repository. Price checks: the **Actuonix L16 is GBP 73.85 at RobotShop UK, about RM 406**
  (Digi-Key EUR 84.99 ex VAT), not the RM 287 assumed; no Malaysian F688ZZ price found (RM 3 each kept as an
  Assumption). Owner: the cost is reported, not gated, while the concept is made to work. 4 tests.
- Model used: opus-5-5

### CP-R12: 2A bench build and test (owner)
- Goal: a working 2A, measured.
- Acceptance criteria:
  - Build log rows for every check: mass, the 150 mm kerb, contact on every wheel, speed, run time, lift and inchworm.
- Recommended model: owner + sonnet-5-5 medium
- Token estimate: about 60k (approximate)
- Status: todo
- Model used: —

### CP-R13: 2A manual chapter and FYP experiments
- Goal: students can build, use and study 2A.
- Acceptance criteria:
  - A manual chapter (build, set up, test table, fault cards) and FYP experiments (kerb climbing against the sums, wheel loads, steering geometry); every number checked by tests.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 80k (approximate)
- Status: done (2026-11-18) as a draft, before CP-R12 (the parts are not ordered yet). Owner (grill, D-031): the
  customer name is **Salbotics Explorer 6**, in its own manual folder `product/rover/manual_e6/`: README, 01 build
  (why the rocker-bogie and the knees, parts, 7 steps with the CAD pictures and the pivot stack, hand checks, fault
  cards), 02 set up and test (why a drive board, wiring from the drive PCB, first power-up, the test table, the
  stuck ladder, fault cards with the firmware's own messages), FYP experiments (kerb against the sums, wheel loads
  from the contact sums, steering angles at a 1 m arc and the spin). Pictures `e6_*.png` (render_steps.py, titled
  "Explorer 6", no internal paths). `test_e6_manual.py` (21 tests: no internal names or ids, every picture used,
  every number from the CAD / sums / firmware geometry, every command and quoted message in the firmware, the
  wiring table against the drive PCB). **Bug found and fixed:** the drive board firmware's servo channels did not
  follow the PCB's J23-J26 order (`kServoChannel` map; `test_servo_channels_follow_the_pcb_plugs`). 433 Python
  tests pass; the drive board firmware rebuilds.
- Model used: opus-5-5

### CP-R14: Jump leg study
- Goal: decide whether a jumping variant is worth it.
- Acceptance criteria:
  - Sums: spring energy, latch, landing loads on the linkage and electronics, finger safety; concept CAD; a recommendation for the owner.
- Recommended model: opus-5-5 medium
- Token estimate: about 70k (approximate)
- Status: done (2026-11-17), run before CP-R8 (owner: mechanics first). Grill (D-030): a 50 mm unstick hop, optional
  module in the tray centre, snail cam on a worm gearmotor, foot flush with the floor (**ridge-only**: the floor is
  165 mm off flat ground), 60 mm stroke. `sim/rover2_hop.py` (`sim/out/rover2_hop.json`) and the fit study
  `cad/rover/build_rover2_hop.py` (`out/rover2_hop_checks.json`, picture `out/rover2_img/rover2_hop_fit.png`):
  16.42 J stored (over the 10 J finger rule); shortest safe springs 3 mm wire, 36 mm coils; cam
  53.3 kg.cm (x1.31 on a JGY-370 class worm motor, Assumption); the 870 g
  module does not fit the freed bay and stands 23.6 mm above the deck; landing
  17.5 g, about 1407 N on each L16 (250 N static; 1361 N before the D-029 force correction); a straight-up hop lands in the
  same ruts. **Recommendation: not fitted to 2A now**; revisit after CP-R12 field tests. 5 tests; 404 pass.
- Model used: opus-5-5

### CP-W1: Crawler adhesion study
- Goal: know what the crawler needs to stay on a wall.
- Acceptance criteria:
  - Sums for the magnet plate (pull at a gap, on 2-5 mm steel) and the fan skirt (pressure, flow, power, noise): force against weight and peel moment with a safety factor; mass budget; the tether.
  - Every input labelled; a recommended layout for the swappable module.
- Recommended model: opus-5-5 high
- Token estimate: about 80k (approximate)
- Status: done (2026-11-18). Owner (grill): a **light inspection crawler, about 1.2 kg** (brain carrier, 2S pack,
  2-4 N20 motors, the module, 200 g payload); **safety factor 2.5 against sliding, 2 against peeling**, a **5 mm
  magnet gap sized on 2 mm steel**, the fan for smooth walls. `sim/crawler_adhesion.py`
  (`sim/out/crawler_adhesion.json`), write-up [`CRAWLER_ADHESION.md`](CRAWLER_ADHESION.md): the wall must give
  58.9 N (sliding governs; peeling with a 5 N tether tug needs 34.1 N); **magnet plate**: two N52 blocks 30 x 10 x
  15 mm on a 5 mm keeper, 60.6 N at 5 mm (85.9 at 3, 39.4 at 8), 149 g, no saturation on 2 mm steel (first-order
  circuit, 60 % leakage Assumption); **fan**: the whole 220 x 180 mm footprint as skirt, 1.5 kPa, 12 L/s through a
  0.5 mm brush leak, about 59 W electric, 17.6 min on the pack, about 85 dB(A); tether 2 mm Dyneema, margin 23 on a
  0.3 m fall. **Recommendation: magnet first**; module bay 120 x 80 mm, 4 x M3 inserts, JST-XH 4P (battery, ground,
  fan PWM, module present), gap by spacers, 250 g limit. 7 tests.
- Model used: opus-5-5

### CP-W2: Crawler wheels against tracks
- Goal: choose the crawler's drive.
- Acceptance criteria:
  - Grip, mass, magnet gap, seam crossing and turning for 4 wheels and for tracks; a recommendation for the owner.
- Recommended model: opus-5-5 medium
- Token estimate: about 60k (approximate)
- Status: done (2026-11-18). Owner (grill): the crawler must cross a **3 mm weld** bead or plate lap.
  `sim/crawler_drive.py` (`sim/out/crawler_drive.json`, write-up [`CRAWLER_DRIVE.md`](CRAWLER_DRIVE.md)), on the
  CP-W1 magnet model: **4 x 60 mm wheels** climb 3.2 mm (a pressed driven wheel climbs about 10 % of its radius),
  keep the sliding safety factor at 2.05 with one axle on the weld (the magnet rises 1.5 mm, 48.3 N), turn on the
  spot (ratio 0.6), 1.04 kg.cm per N20 (margin 2.31), 0.27 m/s, 180 g; **2 tracks** climb 15 mm but a rigid bottom
  lifts the whole magnet 3 mm (39.4 N, SF 1.68), 1.18 kg.cm (margin 2.04), 0.13 m/s, 180 g. Both pass every check.
  **Recommendation: wheels** (faster, common parts, a better margin on the weld); tracks if the seams are taller than
  3 mm. 4 tests.
- Model used: opus-5-5

### CP-W3: Floor-to-wall transition study
- Goal: know what driving onto a wall by itself would take.
- Acceptance criteria:
  - Sums and concept CAD (a longer body or a front flipper) for the inside corner; a recommendation for the owner.
- Recommended model: opus-5-5 medium
- Token estimate: about 70k (approximate)
- Status: done (2026-11-18). `sim/crawler_transition.py` (`sim/out/crawler_transition.json`, write-up
  [`CRAWLER_TRANSITION.md`](CRAWLER_TRANSITION.md), sketch `crawler_img/transition.png`): with the CP-W1 belly magnet
  and CP-W2 rubber wheels, lifting the nose at the inside corner needs 36.2 N at the front wheels, but the wall gives
  at most grip squared x the rear load, 18.1 N (A, today's layout, and B, a 250 mm body, alike); C, a front flipper,
  needs 2.17 N.m from a 1.08 N.m MG996R; and in all three, with the nose up the magnet sits about 53-88 mm from both
  plates (2.6 N or less), so nothing holds the front wheels. **Recommendation: keep D-027 (placed on the wall by a
  person);** self-transition needs the adhesion at the wheels (D: two segments on a hinge, magnetic wheels, about
  17.7 N per front wheel): a study of its own if the owner wants it. 3 tests.
- Model used: opus-5-5

### CP-W4: Crawler decision gate (owner)
- Goal: the owner picks the crawler's design so its build plan can be written.
- Acceptance criteria:
  - The owner's choices from CP-W1..W3 recorded; a 2B build plan (CPs) drafted.
- Recommended model: opus-5-5 medium
- Token estimate: about 40k (approximate)
- Status: done (2026-11-18). Owner (D-032): **magnet plate first** (the swappable bay kept for a fan later),
  **four 60 mm wheels**, **placed on the wall by a person** (D-027) with an optional later study of a magnetic-wheel,
  two-segment crawler for self-transition. The crawler 2B build plan below (CP-B1..B7); parts about RM 750 per
  crawler (Assumption, reported not gated, as 2A).
- Model used: opus-5-5

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-R1 | Rover 2A sizing sums | opus-5-5 high | 100k |
| CP-R2 | Rocker-bogie contact check | opus-5-5 high | 100k |
| CP-R3 | Parts research and costed BOM (2A) | sonnet-5-5 medium | 80k |
| CP-R4 | Drive board architecture and protocol | opus-5-5 high | 90k |
| CP-R5 | Drive board PCB | sonnet-5-5 high | 120k |
| CP-R6 | 2A CAD: body, rocker-bogie, steering | opus-5-5 high | 150k |
| CP-R7 | 2A CAD: dampers, belly lift, angle sensors | opus-5-5 medium | 100k |
| CP-R8 | Drive board firmware | sonnet-5-5 high | 120k |
| CP-R9 | Brain firmware: six wheels and corner steering | opus-5-5 high | 120k |
| CP-R10 | Active lift and inchworm gait | opus-5-5 high | 100k |
| CP-R11 | 2A quote pack and order list | sonnet-5-5 medium | 60k |
| CP-R12 | 2A bench build and test (owner) | owner + sonnet-5-5 medium | 60k |
| CP-R13 | 2A manual chapter and FYP experiments | sonnet-5-5 medium | 80k |
| CP-R14 | Jump leg study | opus-5-5 medium | 70k |
| CP-W1 | Crawler adhesion study | opus-5-5 high | 80k |
| CP-W2 | Crawler wheels against tracks | opus-5-5 medium | 60k |
| CP-W3 | Floor-to-wall transition study | opus-5-5 medium | 70k |
| CP-W4 | Crawler decision gate (owner) | opus-5-5 medium | 40k |
| | **Total** | | **about 1.60M** |

## Crawler 2B build plan (D-032, drafted at CP-W4, 2026-11-18)

A light inspection crawler for steel walls:
- **Size and payload:** about 1.2 kg, with 200 g for a camera or sensor.
- **Adhesion:** a 149 g N52 magnet plate in a swappable 120 x 80 mm belly bay, with a 5 mm gap (60.6 N).
- **Drive:** four 60 mm wheels on N20 gearmotors with encoders, skid steering.
- **Electronics:** the kit's ESP32-S3 brain carrier and a 2S pack.
- **Use:** placed on the wall by a person, on a 2 mm Dyneema safety tether.
- **Parts:** about RM 750 per crawler (Assumption, reported not gated): 2 N52 blocks RM 60, 4 N20 encoder motors
  RM 100, 4 wheels RM 32, 2 MDD3A RM 78, the brain set RM 280, 2S pack and protection RM 60, laser-cut plate and
  keeper RM 80, tether RM 30, printed parts RM 30.

### CP-B1: Crawler 2B CAD
- Goal: the crawler drawn and checked.
- Acceptance criteria:
  - Chassis plate, four wheel and motor modules, the magnet module on spacers (5 mm to the wall), the bay and its connector, the brain and the pack.
  - Clash checks; the gap and the weld clearance; mass under 1.2 kg and its centre (the CP-W1 peel sums fed back); flats.
- Recommended model: opus-5-5 medium
- Token estimate: about 80k (approximate)
- Status: done (2026-11-18). Owner (grill): a **3 mm aluminium 5052 chassis plate** (non-magnetic; the keeper is the
  only steel near the magnet). `cad/rover/build_crawler.py` (`out/crawler.FCStd`, `.step`, `crawler_checks.json`,
  flats `quote2/crawler_plate_flat.dxf`, `crawler_keeper_flat.dxf`, picture `out/rover2_img/crawler_2b.png`): 220 x
  175 x 110 mm; four 60 mm wheels on N20s at a 150 x 150 mm base, axles 30 mm off the wall, the plate 2 mm over the
  motors; the CP-W1 magnet pair on its keeper exactly 5 mm off the wall in a holder on four spacers in the 120 x 80
  bay; the kit carrier with its MDD3A on top, the 2S pack on a tray over it (under the plate the holder fills the
  bay), the 200 g camera at the front. No clash; a 3 mm weld swept under it touches only the wheels (2 mm over the
  magnet); **1,036 g** (limit 1,200), centre of mass 51.7 mm off the wall; with those, the wall must give 50.8 N
  against the magnet's 60.6 N. 4 tests.
- Model used: opus-5-5

### CP-B2: Crawler 2B parts list and quote files
- Goal: every part sourced and priced; files for the cutting shop.
- Acceptance criteria:
  - A costed BOM with sources and labels (magnets, N20 motors, wheels, drivers, pack, tether); the order list; the plate in the quote request (English and Malay).
- Recommended model: sonnet-5-5 medium
- Token estimate: about 50k (approximate)
- Status: done (2026-11-18). `product/rover/crawler_bom.csv` (10 lines, each with a source, date and label) and
  `crawler_bom.py` writing `crawler_bom.json` (the order list and the shop request are kept outside this
  repository). Prices seen: N20 encoder motor about USD 7.50 (E-S Motor, RobotShop), Pololu
  60 x 8 mm wheel pair USD 6.75, MDD3A and cells (Cytron); N52 30 x 10 x 15 mm not priced online (N33SH EUR 3.90:
  RM 25 each assumed). **One crawler about RM 789** (estimate, reported, not gated). 3 tests.
- Model used: opus-5-5

### CP-B3: Brain firmware: crawler chassis and wall safety
- Goal: the brain drives the crawler safely on a wall.
- Acceptance criteria:
  - A `chassis crawler` setting (60 mm wheels, N20 counts); "up the wall" from the IMU's gravity instead of a heading start; a module-present check (no module: no driving).
  - A slip stop: the wheels turn but the IMU says it slides down, so stop and beep. Speed caps going down.
  - Host tests; ESP32 build.
- Recommended model: opus-5-5 high
- Token estimate: about 100k (approximate)
- Status: done (2026-11-18). `firmware/lib/rover_core/src/rover_wall.h` (host-tested): on a wall gravity lies in
  the robot's plane, so the floor robot's tilt guard and tip lock give way to: the heading against up the wall from
  the accelerometer (0 nose up), half speed whenever a move carries it down, a slide guard (the reading along up
  0.3 g low for 0.1 s) and a fall guard (under 0.5 g for 0.05 s) that stop the wheels (the tether catches it) and
  clear after 1 s. `chassis crawler` (60 mm wheels, N20 150:1 about 100 rpm, 7-pulse encoders: 4,200 counts per
  wheel turn, about 0.32 m/s; its own `cal` key); the module-present wire on GPIO 47 (pack header J18): no module,
  no driving; `status` shows the wall line. 6 new host tests (wall 4, chassis 1, console 1); the ESP32 build passes;
  454 Python tests pass. (One full host-test run showed 1 failure that a re-run did not repeat, as at CP-R10: a
  flaky test to find.)
- Model used: opus-5-5

### CP-B4: Magnet pull rig (owner)
- Goal: the magnet's real pull against the CP-W1 sums.
- Acceptance criteria:
  - Two magnet candidates measured at 3, 5 and 8 mm on 2 mm and 5 mm steel (a spring scale or the kit's load cell); the sums' leakage factor refitted; the gap confirmed.
- Recommended model: owner + sonnet-5-5 medium
- Token estimate: about 30k (approximate)
- Status: todo
- Model used: —

### CP-B5: Crawler 2B bench build and wall test (owner)
- Goal: a working crawler, measured on a steel wall.
- Acceptance criteria:
  - Build log rows for every check: mass, the pull, climbing straight up, crossing a 3 mm weld, turning on the spot, the slip stop, run time, the tether catch.
- Recommended model: owner + sonnet-5-5 medium
- Token estimate: about 60k (approximate)
- Status: todo
- Model used: —

### CP-B6: Crawler 2B manual chapter and FYP experiments
- Goal: students can build, use and study the crawler.
- Acceptance criteria:
  - A manual chapter (customer name, no internal names) and FYP experiments (pull against the gap, the sliding safety factor, turning on a wall); every number checked by tests.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 70k (approximate)
- Status: done (2026-11-18) as a draft, before CP-B4 / B5. Owner (grill): the customer name is **Salbotics Gecko**
  (D-032 note); the console setting stays `chassis crawler`. `product/rover/manual_gecko/`: README, 01 build and test
  (magnet safety, why a magnet that never touches, the numbers table, build steps, set-up, the wall test table, fault
  cards with the firmware's messages), FYP experiments (pull against the gap, the grip safety factor, turning on a
  wall). Picture `img/gecko_underside.png` from the CP-B1 CAD. `test_gecko_manual.py` (9 tests: no internal names,
  pictures, every number from the CAD / sums / firmware, commands and messages).
- Model used: opus-5-5

### CP-B7: Magnetic-wheel two-segment crawler study (optional)
- Goal: know what self-transition from the floor onto the wall would take (CP-W3's concept D).
- Acceptance criteria:
  - Magnetic wheel sizing (pull per wheel at the contact, about 17.7 N per front wheel), the hinge, steering, the inside corner in phases; concept CAD; a recommendation for the owner.
- Recommended model: opus-5-5 high
- Token estimate: about 80k (approximate)
- Status: done (2026-11-18). `sim/crawler_magwheel.py` (`sim/out/crawler_magwheel.json`, write-up
  [`CRAWLER_MAGWHEEL.md`](CRAWLER_MAGWHEEL.md)), sized on two published magnetic wheels (US Navy-funded 100 mm N52
  wheel 0.17 N/g; Magswitch MagWheel 150 0.29 N/g): each wheel must give the larger of all four on the wall (SF 2.5)
  and the front pair alone in the corner (SF 1.5) on steel rims (grip 0.35); solved with the mass: **112-272 g
  wheels, a 1.55-2.19 kg robot**, 4.0-5.6 kg.cm to roll a wheel off the floor at the corner (N20 too weak; 25 mm
  gearmotors), parts about RM 1,118-1,374. **Recommendation:** possible as a second, heavier model; first measure one
  magnetic wheel's pull and corner torque on the CP-B4 rig; keep the Gecko as it is. 3 tests.
- Model used: opus-5-5

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-B1 | Crawler 2B CAD | opus-5-5 medium | 80k |
| CP-B2 | Crawler 2B parts list and quote files | sonnet-5-5 medium | 50k |
| CP-B3 | Brain firmware: crawler chassis and wall safety | opus-5-5 high | 100k |
| CP-B4 | Magnet pull rig (owner) | owner + sonnet-5-5 medium | 30k |
| CP-B5 | Crawler 2B bench build and wall test (owner) | owner + sonnet-5-5 medium | 60k |
| CP-B6 | Crawler 2B manual chapter and FYP experiments | sonnet-5-5 medium | 70k |
| CP-B7 | Magnetic-wheel two-segment crawler study (optional) | opus-5-5 high | 80k |
| | **Total** | | **about 470k** |

## Explorer 6 realism and manufacturability (drafted 2026-11-18, waiting for the owner's go)

Owner (grill, 2026-11-18):
- **Processes:** a **laser powder-bed metal printer on hand, SLM 280 class, AlSi10Mg** (build about 280 x 280 x 365 mm),
  plus the laser-cut and bent sheet shop, FDM printing, CNC machining and off-the-shelf parts.
- **Goals, in the owner's order: build detail first**; then wiring and covers; then printed part consolidation;
  then shop drawings.
- **Added by the owner:**
  - the electronics boards and the batteries need a real placement;
  - the robot is **assembled by hand**, so the critical parts must be located precisely ("fix and fit") while the
    rest use oblong holes (a bigger tolerance).

Rules for every CP:
- One CP per run.
- The 315-pose clash sweep, the masses and the flats are re-run after each CAD change.
- Every number is labelled (Supplier-published for drawings of bought parts).

**First pass: which joints must be located, and which may float** (CP-E3 checks and finishes this list):

| Joint | Why it matters | Class |
|---|---|---|
| Rocker stub shaft in its block, the block on the tray wall | Both rocker axes, and so every wheel's height and the balance bar's geometry | Fix: reamed bores, a located block (dowel pins or a tab in a slot) |
| Rear and front arm bearing seats on the shaft (the knee) | The knee turns on them; wobble here tilts the whole side | Fix: H7 seats, g6 shaft |
| Bogie pivot (M8 bolt in two bearings) | Keeps the middle and front wheels parallel to the rear one | Fix: H7 seats |
| Kingpin seats: corner head bearings and the knuckle bore | A vertical kingpin through the tyre's centre: steering zero and no scrub | Fix: one machined datum for both seats |
| Motor face on the knuckle (the 12 mm boss) | Wheel toe and camber: a skewed wheel scrubs and fights the others | Fix: the boss in a fitted hole, the 6 screws in clearance |
| Corner head to its arm | Puts the kingpin where the steering geometry expects it | Fix one hole (dowel or fitted bolt), slot the other |
| Steering servo spline over the kingpin | Coaxial, or the servo binds | Float plus a jig: slotted servo-plate holes set with a centring pin, then tightened |
| Angle sensor magnet over its AS5600 | The sensor needs the magnet centred (Supplier-published tolerance, checked in CP-E3) | Fix: a printed cap located on the shaft |
| Knee actuator and damper pins | The lift and damper geometry; the parts' own eyes have play | Normal clearance holes |
| Balance bar links | The ball-joint links are threaded and set by length | Float: adjust by the thread |
| Deck on the tray lips | No geometry depends on it | Float: oblong holes |
| Boards, packs and trays on standoffs | Only must not touch anything | Float: oblong holes |
| Covers, fenders, bumpers, cable clips | Cosmetic and protective | Float: oblong holes or clips |

Hand-assembly rules:
- Each part is located by one round datum hole plus one slot, never by two tight holes.
- Dowel pins where a part must come back to the same place after service.
- Asymmetric hole patterns, so a left part cannot go on the right.
- Every screw is reachable by hand with a hex key or spanner, in the assembly order.

### CP-E1: Bought parts as their real shapes
- Goal: replace the placeholder solids with the suppliers' drawn shapes.
- Acceptance criteria:
  - Pololu 37D motor with encoder (can, gearbox, output shaft and face holes, encoder cap and cable exit), the
    Actuonix L16 (body, rod, clevis ends), the MG996R (body, ears, spline, cable), F688ZZ, the 130 mm crawler wheel
    and its 12 mm hex hub, the AS5600 board, M3 rod ends, the oil damper; each from a published drawing
    (Supplier-published) or marked Assumption where none is published.
  - Clash sweep, masses, the CP-R1 / R2 sums re-run; any new clash fixed or reported.
- Result:
  - `cad/rover/bought_parts.py` draws the bought parts; `build_rover2.py` labels each spec.
  - Supplier-published: the Pololu 37D drawing (gearbox 36.8 x 24.0, can 34.0 x 30.7, encoder cap 34.8 x 15.4, 12 mm
    boss 6.0 proud, D-shaft 22.0 from the face, 6 x M3 3.0 deep) and the Actuonix L16 drawing rev E (housing 53 x 20 x 18,
    tube 12, rod 9, eyes 10 x 8 with 4.25 holes); F688ZZ is the catalogue size.
  - Assumption (no maker drawing found, measure before cutting): MG996R detail, the 130 mm wheel and hex hub, the damper,
    the M3 ball links.
  - Findings, fixed in the CAD:
    - the L16 housing is 18 mm thick, not 15: the actuator and damper band widened from 16 to 18 mm, so the bogie moved
      out 2 mm (pivot y 153 -> 155);
    - the common 22-23 mm AS5600 boards do not fit the 16 mm cap: the caps now take the 20 x 13.5 mm board, the bogie
      cap turned so its narrow side faces the damper pin;
    - the real ball studs need about 6 mm between ball and plate: the balance bar bracket dropped from 8 to 5 mm.
  - Re-run: 315 poses, no clash; every check OK. Mass 9.02 -> 8.98 kg (Calculated). Knee actuator 80.1 N of 200 N.
    Motor margin x1.86. The motor boss now sits 3.0 mm from the tyre (was 9.0, the boss was not drawn).
  - Sums, bench sheets, the status page and the E6 experiments page updated; 472 tests pass.
- Recommended model: opus-5-5 medium
- Token estimate: about 120k (approximate)
- Status: done (2026-11-18)
- Model used: opus-5-5 medium

### CP-E2: Electronics and battery layout
- Goal: the boards and the packs placed for real, so they can be wired, cooled, charged and serviced.
- Acceptance criteria:
  - Real outlines and mounting holes:
    - the drive board (from the KiCad PCB) and its four MDD3A modules;
    - the ESP32-S3 carrier;
    - the 6 V BEC, the fuse, the switches and the charge ports;
    - the 3S2P motor pack and the 2S control pack as real 18650 holders.
  - Placed for a low, centred mass, connectors reachable from above, heat from the MDD3A, cable entry, and the packs
    removable or chargeable without taking the robot apart (the owner picks at the start of the CP).
  - Clash sweep, masses and the centre of mass fed back into the sums.
- Result:
  - Owner (2026-11-18): **a removable battery tray** under a deck hatch, charged on the bench.
  - `cad/rover/electronics_layout.py` places the real KiCad boards (drive.step, carrier.step) and draws the rest
    (sizes labelled in `IN["elec"]`). Pictures: `cad/rover/out/rover2_img/e6_bay.png`, `e6_bay_tray_out.png`.
  - Front bay: drive board on 8 mm standoffs on the floor (x 65); the brain carrier on a 2 mm aluminium shelf on
    35 mm standoffs beside the drive board; the 4 MDD3A upright on the side walls over the vents (heat out, motor
    leads straight out); the 6 V BEC on the floor ahead of the drive board.
  - Rear bay: one 1.5 mm aluminium tray (3 two-cell holders = 3S2P motor pack below, the 2S control pack and both
    BMS on top), located by 2 x 3 mm dowels (round + slot), printed handle; a 2 mm aluminium hatch with 2 thumb
    screws (M4 rivnuts) and 2 printed hold-down posts. Both switches on the rear end wall, outside the lift path.
  - Findings fixed: the carrier is 160 x 107, not 100 x 60, and its holes would land on the drive board (hence the
    shelf); the floor holes were 10 mm off the drive board (y +/-50 -> +/-40, the PCB); a 1.5 mm steel hatch
    weighed 209 g (now aluminium); the side vents were shortened (z 24-56 above the floor) so the MDD3A holes keep
    4 mm of wall.
  - New checks: no shared volume between any two body parts; the tray and packs lift straight out with the hatch off.
    Both pass; the 315-pose sweep is still clear.
  - Calculated: mass 8.98 -> 9.43 kg (drivers, shelf, tray, hatch, switches now drawn); knee actuator 84.1 N of
    200 N; motor margin x1.77; run time 7.0 h. Sums, sheets and the E6 pages re-run; 472 tests pass.
  - Open: the hop module study (`build_rover2_hop.py`, already not fitting) now also meets the tray and the shelf: its
    bay must be re-planned if the hop module returns. With the shelf on, the drive board connectors are reached
    only with the shelf off: CP-E3 puts that in the assembly order.
- Recommended model: opus-5-5 high
- Token estimate: about 110k (approximate)
- Status: done (2026-11-18)
- Model used: opus-5-5 medium

### CP-E3: Datum and fit plan for hand assembly
- Goal: decide, joint by joint, what is located precisely and what floats on oblong holes.
- Acceptance criteria:
  - Every joint in the CAD classed as fix or float, with its datum (round hole, slot, dowel, fitted boss) and why.
  - The assembly order with the tool for each step, and access checked.
  - Left / right parts made unmistakable.
  - The slot lengths from the tolerance each float joint must take up.
- Owner decisions (grilling, 2026-11-19): 3 mm dowels with the screws only clamping; dowel holes laser-piloted 2.8
  and match-reamed 3H7 in pairs by hand; on bent parts the second critical seat is reamed after bending through a
  printed jig; the rocker blocks set in line by an 8 mm rod and pinned on assembly; the servo plate on oversize holes
  set with a printed centring pin; left / right by offset dowel patterns plus etched part codes.
- Result:
  - `cad/rover/datums.py` holds 27 joints (classes FIX-DOWEL / SEAT / ROD / JIG, PIN, FLOAT-JIG, THREAD, FLOAT), the
    labelled tolerances, the 14-step build order with its tools and the part codes; it writes
    `out/rover2_datums.json` and the internal page `product/rover/E6_ASSEMBLY_DATUMS.md`.
  - All 99 part kinds in the CAD belong to a joint and a build step (checked).
  - Slots (Calculated): dowel clocking slot 3.10 x 3.6; head turn at most 0.24 deg, kingpin shift 0.15 mm (limit 0.5 deg, Design);
    deck oblong holes 3.4 x 4.8 (two bends + two laser positions); boards and drivers 3.4 x 3.8; servo plate holes 4.3.
  - AS5600 centring (Calculated, worst case): bogie cap 0.23 mm, balance-bar cap 0.25 mm, against 0.25 mm
    (Supplier-published, datasheet): the bar cap is at the limit, so its spigot is printed to fit, then checked.
  - `cad/rover/access_check.py`: a 6 mm x 60 mm key envelope along 87 screw axes against the parts fitted before
    each step: every screw is reachable at fit (at least 29 mm straight).
  - In service: rear-arm doubler screws need the front arm off, front-arm doubler screws the bogie, bogie doubler
    screws the sensor cap, motor face screws the wheel and hub (the 270 deg screw is 8.5 mm from the shaft, under
    the hub collar). The drive board's screws are under the shelf: wire it before step 3.
  - CP-E4 cuts the dowel pilots, slots and oblong holes in the CAD and the flat patterns, and etches the codes.
- Recommended model: opus-5-5 high
- Token estimate: about 90k (approximate)
- Status: done (2026-11-19)
- Model used: opus-5-5 medium

### CP-E4: Every fastener
- Goal: every bolt, nut, washer, standoff and pin drawn and listed, with the CP-E3 slots cut where joints float.
- Acceptance criteria:
  - ISO 4762 / 7380 / 4032 / 7089 / 6799 (e-clip) parts in every hole, with lengths from the stack and thread
    engagement checked.
  - Spanner and hex-key access checked for each joint.
  - A hardware list (sizes, counts, stainless A2 where near the angle-sensor magnets); the BOM updated.
- Result:
  - `cad/rover/fasteners.py` draws ISO 4762 / 7380-1 / 10642 screws, ISO 4032 / 10511 nuts, ISO 7089 washers,
    ISO 8734 dowels and ISO 6799 e-clips. `build_rover2.py` places 183 sets (396 pieces per robot) in their motion
    groups, so they ride in the 315-pose sweep (still no clash), and cuts the CP-E3 holes in the 3D CAD: 3.4 / 4.5
    clearance on the dowelled joints, 3.0 reamed dowel holes and 3.10 x 3.6 clocking slots (left and right patterns
    differ), oblong deck, floor, shelf, wall and bracket holes, 4.3 servo-plate holes.
  - Lengths from the stack (Calculated); engagement rule (Design): 1.0 x d in 4 mm aluminium with threadlocker,
    0.8 x d in board standoffs, 0.6 x d in the motor's steel face. Every length fits; no fastener hits a part it does
    not belong to (static check over every pair).
  - Findings, fixed:
    - the middle-corner lock bolts hit the head bearings: lock holes moved 10 -> 13 mm from the kingpin;
    - head-doubler screws from below would hit the turning knuckle: now countersunk (ISO 10642);
    - the motor face holes are 3 mm deep: M3 x 6 button heads with no washer (2.0 mm in the steel face);
    - the bogie e-clip cut into the angle sensor's cap: size 7 -> 6 (12.3 mm across);
    - the servo plate had 2 ear holes for the servo's 4: now 4, tapped M4, screws from the top (no nut can be
      reached under the plate);
    - the damper top pin +1 mm for its e-clip; the balance-bar sensor cap has a pocket over the pivot's nyloc;
    - the doubler screws are countersunk and tapped into the arms (a nut inside would rub the rocker block).
  - Access (`access_check.py`, Calculated): a straight key from every screw head and a 20 mm nut driver on every nut,
    at its build step: all clear. Three bench sub-assemblies came out of it (listed in E6_ASSEMBLY_DATUMS.md): the
    balance-bar bracket and its pivot bolt on the deck before the deck goes on, and the brain carrier's standoffs on
    the shelf before the shelf goes in. The servo standoffs now go on with the corner heads (steps 6 and 9).
  - `cad/rover/hardware_e6.py` writes `product/rover/E6_HARDWARE.md`: 396 drawn pieces, 18 of them A2 (within 30 mm
    of a magnet), plus the rivnuts, standoffs, hub and sensor screws that are not drawn; about RM 130 with 10 % spares
    (Assumption prices). The parts list has its own fastener line now (one robot RM 4,567.31).
  - Mass 9.49 kg (Calculated: the drawn fasteners replace the 250 g allowance, 60 g kept for what is not drawn);
    knee actuator 84.6 N of 200 N, motor margin x1.76, run time 6.9 h. 484 tests pass.
  - Not done here: the flat-pattern DXFs picked up the lock-hole and servo-plate changes, but not yet the 3.4
    clearance, dowel, slot and oblong holes (those are only in the 3D CAD); CP-E5 regenerates the flats with them.
- Recommended model: sonnet-5-5 high
- Token estimate: about 100k (approximate)
- Status: done (2026-11-19)
- Model used: opus-5-5 medium

### CP-E5: Fits, tolerances and real bends
- Goal: the CAD holds the fits a shop must make.
- Acceptance criteria:
  - Bearing seats H7 (reamed after laser cutting, or CNC bushings), shafts and pins g6, kingpins, clevis pins.
  - Bend radii and bend reliefs in the CAD (not square), and the flat patterns regenerated.
  - A tolerance stack for each running gap (the 0.8 mm flange gap, the 2 mm thrust washers): the worst case keeps
    the gap.
- Owner decisions (grilling, 2026-11-19):
  - The bearings run on ISO 7379 shoulder bolts (kingpins 8 x 12, bogie pivots 8 x 40) and 8 mm ground
    silver-steel stub shafts (h6).
  - Bearing seats 16H7, reamed, with a low-strength retaining compound (Loctite 641).
  - CP-E5 split in two: CP-E5a (fits and stacks, below) now; CP-E5b (real bends and the laser files) next.
- Recommended model: opus-5-5 medium
- Token estimate: about 90k (approximate)
- Status: done (CP-E5a and CP-E5b, 2026-11-19)
- Model used: opus-5-5 medium (both)

### CP-E5a: Fits and running gaps
- Goal: the bearings run on ground pins, and every running gap holds in the worst case.
- Acceptance criteria: the fit table (ISO 286 / ISO 492); shoulder-bolt kingpins and bogie pivots in the CAD; a
  worst-case stack for each running gap; the clash sweep and the access check still clear.
- Result:
  - `cad/rover/fits.py` writes `product/rover/E6_FITS.md`. Fits (Calculated):
    - bearing OD in 16H7: 0 to 26 um clearance;
    - bearing bore on the 8h6 stub shaft: transition;
    - bearing bore on the 8f9 shoulder: 5 to 49 um, with the inner rings clamped by the nut;
    - 6H7 holes locate the M6 threads;
    - 3H7 / m6 dowels.
  - Kingpins: ISO 7379 8 x 12 shoulder bolts, head up on the upper inner ring (over a shim picked on assembly),
    shoulder down onto the knuckle, M6 thread through a 6H7 hole, nut and washer under the knuckle. The steering
    horn drives the bolt's 4 mm hex socket (and the CP-E3 centring pin uses the same socket).
  - Bogie pivots: ISO 7379 8 x 40 (A2), the head out by the magnet. The shoulder runs through the bearings and a
    26.9 mm sleeve onto the front arm; the M6 thread goes through a 6H7 hole, with a nut inside (threadlocker).
    The AS5600 board moved out to 14 mm (cap 17.5 deep), keeping a 1 mm air gap.
  - Inner-ring spacers (8.1 x 10, touching only the inner rings) set every running gap. Worst case (Calculated):
    - block to the rear-arm flange: 0.82 mm;
    - the knee gap: 0.69 mm;
    - knuckle to the head bearing: 0.82 mm;
    - front arm to the bogie flange: 26.8 mm.
    All are above the 0.2 mm rule (Design).
  - Set on assembly:
    - each bearing pair's inner-ring shim (the 4 + 4 mm plate pair can be 0.1 mm short of the rings, worst case);
    - the kingpin top shim (shoulder length +/-0.25, Supplier-published).
  - Findings, fixed:
    - the M6 thread and nut needed room over the tyre: the knuckle top is now 12 mm over the tyre (was 8);
      kingpin nut to tyre 5.2 mm;
    - raising the corner stack put the middle and front head bolts 8.4 mm from the head's bend: moved up
      170 -> 174 (rule 12 mm).
  - Hardware list: shoulder bolts, M6 nuts, spacers, a DIN 988 shim set, Loctite 641 and 243 added; about RM 352
    with spares (Assumption prices). One robot's parts RM 4,788.76.
  - Mass 9.49 kg; knee 84.6 N of 200 N; motor margin x1.76; run time 6.9 h; 315 poses clear; every screw and nut
    reachable. 488 tests pass.

### CP-E5b: Real bends and the laser files
- Goal: the bent parts carry their real bend radii and reliefs, and the laser files carry every hole the 3D CAD has.
- Acceptance criteria:
  - Bend radii (inner r from the shop's tooling, Assumption until quoted) and bend reliefs in the 3D tray, deck,
    heads and knuckles (not square corners).
  - The flat-pattern DXFs regenerated from one hole schedule. They must carry the CP-E3 / E4 / E5a holes: 3.4 / 4.5
    clearance, 2.8 dowel pilots, 3.10 clocking slots, oblong holes, 6H7 / 16H7 pilots 0.5 under, tapped-hole drills,
    and different left and right parts where the dowel patterns differ.
  - Hole-to-bend and hole-to-edge rules re-checked; the flat masses within 3 % of the CAD.
- Result:
  - `cad/rover/flats_e5.py`:
    - rounds every bend in the 3D tray, deck, corner heads and knuckles (inner r, outer r + t; Assumption radii
      1.5 mm steel, 4 mm aluminium, until the shop's tooling is quoted);
    - writes every laser file from the 3D part itself: the outline, plus each hole, slot and window from the
      part's faces (bent parts mapped through their bend allowance). So the files carry every CP-E3 / E4 / E5a hole
      and cannot drift from the CAD. The old hand-written flat functions are gone.
  - Reamed holes are cut as pilots: 16H7 at 15.5, 8H7 at 7.5, 6H7 at 5.5, 3H7 at 2.8, 12H8 at 11.5. The rocker-block
    dowel holes (drilled on assembly) are left out. Steel parts are not reamed (the deck's 6 mm rivnut holes stay).
    Tapped holes are drawn at the 2.5 tap drill.
  - Same blank (also turned over) = one file with its quantity. 24 files for this robot (was 13):
    - left and right files for the arms, bogies, doublers and corner heads (their dowels differ);
    - one knuckle file (x6), one head-doubler file (x6), one servo-plate file (x4).
    `rover2_quote.py` names them ", left" / ", kanan" etc.
  - Bend reliefs:
    - tray: end-wall reliefs 1.5 mm wide (END_HW narrowed 0.5 mm), and the lips stop 2 mm short of the end walls (in
      the square model they overlapped the end walls: a sheet cannot do that);
    - knuckle: the wider drop plate is notched where it meets the bend.
  - Findings, fixed:
    - the rear-wall switch cut-outs were 2 mm from the wall top (rule 3 mm): switches lowered 230 -> 225;
    - the arm dowels were 3.0 mm from the arms' round ends (rule 4 mm): moved to (-12, +7) / (+12, +7) on the left
      and (-12, +7) / (+9, +10) on the right (head clocking 0.41 deg, under the 0.5 deg limit);
    - the doubler-screw holes in the arms are tapped (2.5 drill); the 12 mm motor boss hole is 12H8 (was 13).
  - Rules (Calculated): hole to edge at least 4.18 mm; hole to bend at least 5.9 mm (tray), 6.6 mm (deck), 12 mm
    (heads), 23 mm (knuckle); every flat's mass within 1.1 % of its 3D part.
  - Mass 9.43 kg (the rounded bends and reliefs remove 55 g); knee 84.1 N of 200 N; motor margin x1.77; run time
    7.0 h; 315 poses clear; every screw and nut reachable. 492 tests pass.
- Recommended model: opus-5-5 medium
- Token estimate: about 80k (approximate)
- Status: done (2026-11-19)
- Model used: opus-5-5 medium

### CP-E6: Wiring
- Goal: every cable routed, with its length and plug.
- Acceptance criteria:
  - Each run drawn as a tube in the CAD: motors, servos, encoders, knee actuators, angle sensors, the link and
    the packs.
  - Service loops across every pivot sized for the full sweep (rocker +/-20, knee ends, bogie +/-55, steer
    +/-60); clips and strain relief.
  - Cable lengths and connectors listed; the clash sweep includes the cables.
- Recommended model: opus-5-5 medium
- Token estimate: about 110k (approximate)
- Status: todo
- Model used: —

### CP-E7: Covers, fenders and bumpers (FDM)
- Goal: it looks and survives like a finished robot.
- Acceptance criteria:
  - Electronics lid, deck cover, fenders over the six wheels, front and rear bumpers, cable covers at the pivots:
    all printable (overhangs under 45 deg, minimum wall 1.6 mm, fits the printer's bed).
  - Clash sweep with the covers; mass and price.
- Recommended model: sonnet-5-5 high
- Token estimate: about 90k (approximate)
- Status: todo
- Model used: —

### CP-E8: Printed consolidation study (AlSi10Mg)
- Goal: decide which plate stacks become single printed parts.
- Acceptance criteria:
  - Candidates: the corner head + doubler + servo plate + standoffs, the knuckle, the knee hub with the front arm's
    lever, the bogie hub with its damper lug.
  - For each: part-count and mass saving, the loads (CP-R2 cases), the design-for-printing rules (minimum wall,
    overhangs and supports, powder escape, 0.5 mm machining allowance on bores and faces), print time and cost per
    part (labelled); a recommendation for the owner.
- Recommended model: opus-5-5 high
- Token estimate: about 90k (approximate)
- Status: todo
- Model used: —

### CP-E9: Printed corner module CAD
- Goal: the chosen corner parts drawn for printing.
- Acceptance criteria:
  - Printed head and knuckle (or what CP-E8 picks) with machining allowances, support-free where possible, in the
    assembly.
  - Clash sweep, masses, a stress check of the worst CP-R2 case (first-order hand sum; an FEA run if a free tool
    is available).
- Recommended model: opus-5-5 high
- Token estimate: about 120k (approximate)
- Status: todo
- Model used: —

### CP-E10: Printed knee and bogie nodes CAD
- Goal: the knee hub and the bogie hub as printed nodes.
- Acceptance criteria:
  - As CP-E9, for the knee hub, the front arm's lever and the bogie hub.
  - Clash sweep with the knee ends; the masses fed back into the sums.
- Recommended model: opus-5-5 high
- Token estimate: about 110k (approximate)
- Status: todo
- Model used: —

### CP-E11: Shop drawings and print setups
- Goal: files a shop or the printer operator can work from.
- Acceptance criteria:
  - 2D drawings (FreeCAD TechDraw, PDF) with dimensions, H7 / g6 callouts and finishes for the CNC parts.
  - Print setup sheets (orientation, supports, layer, post-machining) for the AlSi10Mg parts.
  - The quote pack and the order list updated.
- Recommended model: sonnet-5-5 high
- Token estimate: about 110k (approximate)
- Status: todo
- Model used: —

### CP-E12: Sums, manual and pages updated
- Goal: everything downstream agrees with the new CAD.
- Acceptance criteria:
  - CP-R1 / R2 re-run with the final mass; the Explorer 6 manual, its pictures, the 3D page, the bench sheet and
    the status page updated; all tests pass.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 70k (approximate)
- Status: todo
- Model used: —

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-E1 | Bought parts as their real shapes (done) | opus-5-5 medium | 120k |
| CP-E2 | Electronics and battery layout (done) | opus-5-5 high | 110k |
| CP-E3 | Datum and fit plan for hand assembly (done) | opus-5-5 high | 90k |
| CP-E4 | Every fastener (slots where joints float) (done) | sonnet-5-5 high | 100k |
| CP-E5a | Fits and running gaps (done) | opus-5-5 medium | 80k |
| CP-E5b | Real bends and the laser files (done) | opus-5-5 medium | 80k |
| CP-E6 | Wiring | opus-5-5 medium | 110k |
| CP-E7 | Covers, fenders and bumpers (FDM) | sonnet-5-5 high | 90k |
| CP-E8 | Printed consolidation study (AlSi10Mg) | opus-5-5 high | 90k |
| CP-E9 | Printed corner module CAD | opus-5-5 high | 120k |
| CP-E10 | Printed knee and bogie nodes CAD | opus-5-5 high | 110k |
| CP-E11 | Shop drawings and print setups | sonnet-5-5 high | 110k |
| CP-E12 | Sums, manual and pages updated | sonnet-5-5 medium | 70k |
| | **Total** | | **about 1.21M** |


## Explorer 6 weight reduction M (D-033, 2026-11-25): aluminium body and topology-guided lightening (CP-M1..M7)

Owner (grill, 2026-11-25): Explorer 6 is too heavy (9.43 kg Calculated; about 7.1 kg when the steel body was
chosen in D-028).
- **Target:** 7.5 kg.
- **Body:** tray, deck, hatch and wall doublers in **2 mm 5052-H32 aluminium** (was 1.5 mm mild steel).
- **Method:** a **2D density topology study** of each plate in its own plane, turned into laser-cuttable pockets
  (minimum webs, corner radii, the hole rules), then a **CalculiX 3D FEA check** of every part. Tools already on
  the PC (FreeCAD 1.1: CalculiX, gmsh, scipy); no downloads.
- **Load rule:** the worst simulated case with every wheel load scaled to **3 g** (bumps and drops, Assumption);
  stress at most **yield / 2**; each part bends at most **1 mm**.
- **Bought parts unchanged:** if the result misses 7.5 kg, a sourced shortlist of lighter motors and wheels (mass,
  torque, cost) for the owner to decide.
- **Order:** CP-M runs **before CP-E6** (wiring, covers and drawings depend on the body and the pockets).

### CP-M1: Load cases and mass baseline
- Goal: every structural part has labelled 3 g load cases and a mass baseline, ready for the FEA and the topology
  study.
- Acceptance criteria:
  - `sim/rover2_loads.py` -> `sim/out/rover2_loads.json`: the load rule, the material table (yield, E, density,
    allowable stress; Supplier-published), the wheel, corner, arm, differential and body loads per case.
  - Arm loads follow the CP-R2 cases (x 3) with full free bodies (pivot, knee actuator and differential link
    forces); corner parts get vertical, drive (motor stall), side and steering (servo stall) cases.
  - Mass baseline per part with material and thickness, what each later CP may lighten, and the gap to 7.5 kg.
  - Tests: every case balances (forces and moments), the 1 g flat case matches CP-R2, the knee force matches the
    CAD, the masses match the CAD.
- Results (`sim/rover2_loads.py`, `sim/out/rover2_loads.json`, `base_station/tests/test_rover2_loads.py`, 7 tests):
  - **Wheel at 3 g** (Calculated): the worst standing wheel load of any case is 27.9 N, so 83.7 N on every corner.
    Drive 37.7 N (the 70:1 motor's stall, below grip), side 41.9 N (Assumption: half the vertical), servo stall
    1.08 N.m (Supplier-published 11 kg.cm).
  - **Arms:** the 13 CP-R2 cases x 3 are worked at the contact sim's own pose (the rocker and bogie angles), each
    part in its own frame, the right side mirrored onto the left parts. Two mass models: masses where they are, and
    every mass at the body as CP-R2 does. The second closes exactly (rocker torques equal, bogies free, CP-R2's loads
    reproduced); the first leaves up to 19 % rocker-torque mismatch, which is the corners' own masses. Parts are
    designed to the worse of the two. Every free body balances (0.05 N, 0.01 N.m).
  - **Envelope at 3 g:** pivots rear arm 191 N, front arm 275 N, bogie 115 N; differential link 27 N; damper 0.48
    N.m (the corners' own masses).
  - **Knee:** the lumped flat case gives 176.2 N against the CAD's 176.7 N (3 x 58.9 at rest), within 0.3 %. The
    knee pins are designed to 252 N (3 x the CAD's worst knee position).
  - **Finding for the owner:** at 3 g the knee actuator carries up to 207 N, 1.03 x the L16's 200 N dynamic rating
    (Supplier-published). At 7.5 kg it scales to about 165 N. The bench test (CP-R12) should check its holding force.
  - **Mass baseline:** 9,432 g, gap 1,932 g. The 2 mm 5052 body saves about 1,452 g (Calculated estimate, 83 % of
    the steel panels' bending stiffness), giving about 7,981 g. The pockets must then remove about 481 g, 13.1 % of
    the 3,678 g of aluminium in scope.
  - Materials (Supplier-published, allowable = yield / 2): 5052-H32 193 -> 96.5 MPa, 6061-T6 276 -> 138 MPa,
    S235 class steel 235 -> 117.5 MPa.
  - Tests 499 pass.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 150k (approximate)
- Status: done (2026-11-25)
- Model used: opus-5-5 medium

### CP-M2: Aluminium body
- Goal: the tray, deck, hatch and wall doublers in 2 mm 5052, with every check passing.
- Acceptance criteria:
  - Bend radius, K factor and hole rules for 2 mm 5052 (labelled); the rivnuts and nuts that go into the body
    re-checked for the thinner, softer sheet; pivot stack and clearances re-run.
  - Full rebuild chain clean: 315 poses clear, every fastener reachable, flats within the rules, tests pass.
  - Mass and the new body mass in the sums.
- Results:
  - **Inputs:** `body_t_mm` 2.0 (Owner, D-033; replaces `steel_t_mm`); `body_bend_r_mm` 2.0 and `body_k` 0.40
    (Assumptions: 1 x t, as the 4 mm 5052 parts; the shop confirms through `QUOTE2_REQUEST.md`). The tray, deck and
    wall doublers are aluminium in the masses and the flats; the body sheet is not reamed (rivnut and clearance holes
    only); hole rules: 2 t + r from a bend, 2 t from a free edge on the thin body sheet.
  - **CP-R1 sizing** (`sim/rover2_check.py`) uses the aluminium body too; the design search picks the same geometry.
    For comparison it reports D-028's 1.5 mm steel body (1,289 g heavier in its estimate).
  - **Fixes the thicker sheet needed:**
    - the hatch input had the deck at a fixed 1.5 mm (a 1,994 mm3 clash): now the body thickness;
    - the tray lip screw line was 7 mm past a 1.5 mm bend: now derived from the rules (2 t + r from the bend, 2 t from
      the lip's free edge: 6.4 and 4.4 mm in the flat);
    - deck-to-lip screws (J20): no washer under the button head, M3 x 6 into the rivnut (3.2 mm of thread);
    - motor driver standoffs (J26): the F-F standoffs are threaded through; the wall-side M3 x 5 takes 3.0 mm of the
      6 mm, the driver's M3 x 4 takes 2.4;
    - the shelf standoffs moved from y +/-60 to +/-59 so the hex key reaches the motor driver screws again (24.8 ->
      over 25 mm straight, the wall's inner face moved 0.5 mm in).
  - **Rivnuts:** M3 and M4 aluminium flat-head rivnuts for 2 mm sheet (Assumption: grip from the maker's table).
  - **Quote and BOM:** the quote request now asks for a 2 mm 5052 body set and the 4 / 10 mm parts (every part is
    aluminium); the BOM line is "Aluminium body set" at the same RM 250 Assumption until the shops reply.
  - **Results (Calculated):** mass **9.43 -> 7.98 kg** (body 2,665 -> 1,211 g); 315 poses clear; every fastener
    reachable; 24 flats within the rules; motor margin x1.77 -> **x2.09**; run time 7.0 -> **7.5 h**; tipping 55.6 ->
    57.1 deg; knee actuator 84.1 -> 71.2 N of 200 N; at 3 g (CP-M1 re-run) the knee carries 173 N, inside the
    200 N rating now; the pockets must still remove 480 g (13.1 % of the 3,676 g of aluminium in scope).
  - The manual (chapter 1, the FYP experiments), the status page and the CAD README carry the new numbers. The CAD's
    damper note keeps the CP-R2 rate from before this change (2,838 N.s/m; CP-R2 now gives a softer one): it is
    refreshed on the next CAD rebuild (CP-M5) and changes no geometry.
  - Tests 499 pass.
- Recommended model: opus-5-5 medium
- Token estimate: about 300k (approximate)
- Status: done (2026-11-25)
- Model used: opus-5-5 medium

### CP-M3: FEA harness
- Goal: a repeatable CalculiX check of any part under its CP-M1 load cases.
- Acceptance criteria:
  - `cad/rover/fea.py`: gmsh mesh of the part from the CAD, loads and supports on its named holes, CalculiX static
    run, worst von Mises stress and deflection per case against the rule, a coloured picture.
  - A mesh-convergence check on one part; a hand-sum check on one simple plate (within 15 %).
  - Baseline for every structural part: stress and deflection margins, showing where metal can go.
- Results (`cad/rover/fea.py` under FreeCAD's python -> `cad/rover/out/rover2_fea.json`, pictures in
  `cad/rover/out/fea/`, `base_station/tests/test_rover2_fea.py`, 8 tests):
  - **Method** (Calculated, linear elastic): the part and its doubler fused, gmsh 10-node tetrahedra (3 mm, 1 mm at
    holes; body 10 mm, 2 mm smallest), CalculiX 2.22. Supports held rigidly on their holes and the faces the mating
    part touches; each load spread over its holes and touching faces as a rigid joint, own weight as gravity. Every
    case is built from unit solves (6 per joint, 3 for gravity), so 52 cases cost about 15 solves. Stress is judged
    more than one plate thickness from the held and loaded patches and from the edges of bonded doublers (rigid
    patches and bonded corners are modelling artefacts); the peak is listed too.
  - **Hand sum:** a 100 x 20 x 4 mm 5052 cantilever with 50 N: stress at mid length 46.96 vs 46.88 MPa (+0.2 %), tip
    deflection 2.18 vs 2.22 mm (-2 %).
  - **Convergence** (rear-corner bogie, its two worst cases): 4 / 3 / 2 mm elements give 44.5 / 44.9 / 44.7 MPa and
    1.137 / 1.138 / 1.139 mm (changes under 0.5 %).
  - **Baseline at 3 g** (Calculated; allowable 96.5 MPa for 5052, 138 MPa for 6061; deflection 1 mm):

    | Part | Stress, MPa | Deflection, mm | Verdict | Low-stress volume |
    |---|---|---|---|---|
    | Head, rear corner (on the rear arm) | 225.8 | 9.14 | fails both | 65 % |
    | Head, bogie corners | 169.9 | 3.33 | fails both | 74 % |
    | Front arm | 109.6 | 3.23 | fails both | 28 % |
    | Knuckle | 97.0 | 2.94 | fails both (stress just over) | 50 % |
    | Rear arm | 83.7 | 12.03 | fails deflection | 34 % |
    | Bogie | 44.9 | 1.33 | fails deflection | 38 % |
    | Body (tray, deck, doublers, blocks) | 32.9 | 0.67 | passes (estimate, coarse mesh) | 100 % |
    | Differential bar | 15.5 | 0.10 | passes | 100 % |
    | Rocker bearing block (6061) | 6.4 | 0.002 | passes | 100 % |
    | Servo plate | 1.1 | 0.000 | passes | 100 % |

  - **Why they fail** (each checked by a hand sum):
    - The heads have a large window, leaving two rails about 10 mm wide to carry the wheel load about 120 mm
      out from the arm bolts. The side case at 3 g is the worst.
    - The knee actuator sits 28 mm (rear arm) and 17 mm (front arm) outboard of the 4 mm plates. Its push of up to
      about 150 N bends each arm about its weak axis: about 4.2 N.m on the rear arm, giving about 11 mm at its tip
      by hand against 12 mm by FEA.
    - The bogie and knuckle are the same story at a smaller size.
  - **Finding for the owner:** under the D-033 rule (3 g, yield / 2, 1 mm), six of the ten parts must get **stiffer**,
    not lighter. Where metal can go: the body, bar, blocks and servo plates (all far inside the rule), and the low-
    stress share of each part once it is stiffened. Options, for a decision before CP-M4:
    - close the head window, or give the head a flange;
    - put the knee actuator in double shear, in the plane of the plates;
    - add a bent flange to the arms;
    - and/or set a deflection limit per part (for example span / 250) in place of a flat 1 mm.
  - The knuckle solid in the CAD carries an invalid face flag from its bend. The harness heals it (same volume);
    CP-M5's rebuild should fix it at the source.
  - Tests 507 pass.
- Recommended model: opus-5-5 high
- Token estimate: about 350k (approximate)
- Status: done (2026-11-26)
- Model used: opus-5-5 medium

### CP-M3b: Stiffen the heads and knuckle (D-034, D-035)
- Goal: the heads and the knuckle pass the 3 g rule (yield / 2, flat 1 mm: D-034 as amended).
- Acceptance criteria:
  - Heads: U channel, window closed (run 1); knuckle: gusset or thicker bend zone; within the hole, bend and web rules.
  - The run-1 arm edge flanges removed (D-035); the arm pads for the two-row head bolts kept.
  - CAD rebuild clean (315 poses clear, fasteners reachable, head and knuckle flats within the rules).
  - FEA re-run for the heads and the knuckle: pass; the mass reported (Calculated). The arms are CP-M3c.
- Progress (2026-11-26, run 1, not committed: the CAD work sits in the working tree):
  - **Heads: fixed.** A U channel (web, two side walls, tabs bolted to the arm in two rows, 80 wide, window closed):
    30 / 26 MPa and 0.14 / 0.07 mm at 3 g (Calculated), so now far inside the rule; CP-M5 can pocket them hard.
  - **Knuckle:** 72 wide and flanged: 2.94 -> 1.45 mm, but 139 MPa at the corner where the flanges stop short of the
    main bend (reliefs).
  - **Arms (flanges on 4 mm plate):** rear arm 12.0 -> 3.5 mm, bogie 1.7 mm, front arm 2.0 mm; stress 150-250 MPa at
    the flange-end reliefs. The moments peak at the pivots, where the flanges must stop (hubs, doublers, the front arm
    on the same shaft), so open flanged plates do not converge.
  - Mass 7.98 -> 9.31 kg (heads +580 g, knuckles +370 g, arms and pads +300 g); knee actuator at 3 g 202 N (1.01 x
    rating). Build checks pass (315 poses, fasteners) except two flats (relief within 12 mm of a bend).
  - Owner decision needed on the arm and knuckle concept before going on.
  - Owner decision (D-035): box tube arms, 6061-T6, bolted sandwich joints, knee actuator offset kept.
- Done (2026-11-26, run 2):
  - Arm edge flanges off (`ARM_EDGE_FL = False`); the arm pads for the two-row head bolts kept. The arms are back to
    flat 4 mm plates and still fail (CP-M3c replaces them); their rows in `rover2_fea.json` are from run 1.
  - **Knuckle: 6 mm 5052, 60 wide, one bend, no flanges** (no room for a gusset: tyre inside the corner, head and
    thrust washer over it). Top face kept at the same height (underside 2 mm lower); wheel gap 4 mm (motor 1 mm
    inboard); kingpin nut now ISO 4035 M6 thin (3.2), the M6 x 11 thread still clears it; hub collar 2.2 mm further
    out on the shaft, clear of the motor screw heads.
  - FEA at 3 g (Calculated): knuckle 27.5 MPa (peak 41.3) / 0.72 mm; head_rear 29.5 / 0.14 mm; head_bogie
    25.9 / 0.07 mm: all pass.
  - Build checks all pass (315 poses, steering sweep, fasteners, flats incl. the knuckle 20.3 mm hole-to-bend).
  - Mass 9.14 kg (Calculated; gap 1.64 kg to 7.5 kg); knee actuator at 3 g 198 N (0.99 x rating).
- Recommended model: sonnet-5-5 medium
- Token estimate: about 150k for the rest (approximate)
- Status: done
- Model used: opus-5-5 medium (runs 1 and 2)

### CP-M3c: Box tube arms (D-035)
- Goal: the rear arm, front arm and bogie pass the 3 g rule as 6061-T6 box tubes.
- Acceptance criteria:
  - Each arm: a standard rectangular tube (lightest that passes) with bolted sandwich end plates (two 4 mm 5052
    plates, 2-3 bolts, spacers inside); the knee actuator on the outer plate at today's offset.
  - `fea.py` handles the tube (6061-T6, limit 120 MPa) and the plates (96.5 MPa); all three arms pass, mass reported.
  - CAD rebuild clean: 315 poses clear, fasteners reachable.
- Progress (2026-11-26, run 1, not committed: the CAD work sits in the working tree):
  - Owner (same day): narrow tubes, the side-by-side stack unchanged. Rear arm 40 x 15 tube outboard (y 116-131,
    s 64.5-196), front arm 40 x 15 inboard (y 108-123, 9 mm below the arm line, s 40-118), bogie 40 x 20 outboard
    (y 159-179, s 30-86 on both bars); M4 joints (2 bolts each), 7 mm spacers; rear arm root doubler inboard and its
    outboard doubler run out to s 62.5; front doubler run out to s 66. The FEA bonds a tube to its plate only at the
    bolts (`unbond`). Build checks all pass (315 poses, fasteners, flats).
  - FEA at 3 g (Calculated), four iterations:
    | Iteration | Rear arm | Front arm | Bogie | Mass |
    |---|---|---|---|---|
    | flat plates (CP-M3b) | fails, 12 mm (CP-M3) | 110 MPa / 2.8 mm | 1.7 mm | 9.14 kg |
    | 1 tubes | 62 MPa / 1.42 mm | 131 MPa / 2.80 mm | 73 MPa / 1.38 mm | 9.92 kg |
    | 3 + front doubler, tube nearer the pivot, tail doublers under the pads | 52 / 1.24 | 111 / 0.88 | 52 / 1.04 | 10.28 kg |
    | 4 tails off, head fused with the arm | 69 / 1.62 (head tip) | 112 / 0.82 | 64 / 1.80 (head tip) | 9.99 kg |
  - What is left: the arm ends (the pads under the heads) twist out of plane, and the tube cannot run into the pad
    because the head's tabs sit on that face; the front arm's 112 MPa is at one joint bolt (bonded-disc model).
    Knee actuator at 3 g 217 N (1.08 x rating). Owner decision needed before going on.
  - Owner decision (D-036): the arms take a clearance rule instead of the flat 1 mm: every running gap keeps at
    least 3 mm under the 3 g deflection; stress stays at yield / 2.
- Progress (2026-11-26, run 2, commit after d09bc17):
  - `fea.py`: tube nodes judged at 120 MPa (6061-T6), plate nodes at 96.5 MPa; `arm_clearance` = sweep gap minus
    the peak 3 g deflection of every arm moving in that gap (conservative: the arm's largest deflection anywhere).
  - Sweep gaps now measured on the whole arm structures (plate, doublers, tube, sandwich plates) plus five new
    arm-to-arm gaps. Front arm: new 4 mm outboard doubler `front_dbl_b` under the bogie-end joint's nuts.
  - FEA at 3 g (Calculated): stress passes on all three arms: rear arm 69.6 MPa plate / 13.7 tube (0.72 of the
    limit), front arm 86.1 / 15.2 (0.89; the joint-bolt hot spot is gone), bogie 64.1 / 7.4 (0.67). Deflection
    1.62 / 0.71 / 1.81 mm.
  - Clearance rule, conservative method: fails on two gaps: damper to bogie 4.0 - 1.81 - 0.71 = 1.48 mm, and rear
    arm tube to front arm 4.47 - 1.62 - 0.71 = 2.13 mm; all other gaps leave 3.07 mm or more. The peak deflections
    are at the head tips, far from these gaps, so the next step is to use the deflection at each gap's own location.
  - Build checks all pass (315 poses, no clash, fasteners, flats); mass 10.02 kg; knee actuator 217 N (1.09 x).
- Done (2026-11-27, run 3):
  - The sweep keeps each arm gap's closest points for every pose within 5 mm of its minimum, mapped into each
    arm's rest frame (`gap_points`); `fea.py` saves each arm's 3 g deflection envelope per node and takes the arm's
    deflection at the gap itself (nodes within 10 mm of the closest points; Assumption). Steering gaps keep the peak.
  - Clearance rule at 3 g (Calculated): all pass. Least left: damper to bogie 4.0 - 0.37 - 0.05 = 3.58 mm; front arm
    to body 3.68 mm; rear arm tube to front arm 4.47 - 0.16 - 0.31 = 4.0 mm; steering 4.19 / 4.38 mm (peak method).
  - Stress (unchanged from run 2): rear arm 0.72, front arm 0.89, bogie 0.67 of the limit. `rover2_fea.json` all_ok.
  - Build checks all pass; mass 10.02 kg (Calculated; 2.52 kg over 7.5 kg, for the pockets CP-M4..M6 and the
    lighter-parts shortlist); knee actuator at 3 g 217 N (1.09 x rating): carried to CP-M7.
- Recommended model: opus-5-5 medium
- Token estimate: about 350k (approximate; run 1 used about 260k)
- Status: done
- Model used: opus-5-5 medium (runs 1-3)

### CP-M3d: Tube cut list, laser files and full re-run
- Goal: the tube arms are buildable and everything agrees.
- Acceptance criteria:
  - Tube cut list with hole positions; sandwich plate laser files within the hole and edge rules; BOM updated.
  - All build checks, sims (check, contact, loads) and the FEA for all parts re-run and pass.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 200k (approximate)
- Status: done (2026-11-27)
- Model used: opus-5-5 medium
- Result: `tube_cutlist()` in build_rover2.py writes the 4 tubes (cut length, every hole along / across / d; rule: hole
  edge >= 1.5 d from a tube end, clear of the corner radius) to rover2_checks.json "tubes" (check `tubes_ok`); the 10
  sandwich plates / doublers got laser files (12 DXFs with L/R). First run failed 3 tube holes (centre 7-7.5 mm from an
  end) and front_dbl_b (2.25 mm hole-to-edge): bolts moved (rear arm 72 -> 73.5, front arm 47 -> 49 and 111.5 -> 109).
  Quote pack: tube table (EN/MS), shop names for the new plates, bend count from the CAD (the DXF line count gave 4 for
  the 3-bend heads); BOM: tube set RM 60 (Assumption); ISO 4035 M6 priced. All build checks pass, sims re-run, FEA all
  10 parts pass (arm clearance min 3.58 mm). Mass 10.02 kg. 8 tests still fail as before this CP (docs and baselines
  not refreshed since CP-M1: bench sheets, E6 manual, fasteners, FEA baseline, mass baseline, stage-2 status) -> CP-M7.

### CP-M4: 2D topology study
- Goal: a density map per plate telling where to cut.
- Acceptance criteria:
  - `cad/rover/topo2d.py`: SIMP density study per plate in its plane (scipy), keep-out rings around holes, edges
    and bends, the CP-M1 cases together; density pictures for each plate.
  - Volume fraction chosen per part from its CP-M3 margin.
- Recommended model: opus-5-5 high
- Token estimate: about 300k (approximate)
- Status: done
- Model used: opus-5-5 high
- Result (2026-11-27): `cad/rover/topo2d.py` (flat CST + DKT shell on each plate's mid-surface, bolted plates tied
  hole to hole, SIMP p 3 with an OC step and a density filter, all CP-M1 cases at once, kept share = 1.15 x the
  part's worst CP-M3 share, clamped 0.40..0.95); out `cad/rover/out/rover2_topo.json` and `out/topo/<part>.png`;
  8 tests in `base_station/tests/test_topo2d.py` (element vs beam and Timoshenko plate, frame independence, ties,
  OC step, every part studied). Cut per part, Calculated, worst-case stiffness loss of the cut design: knuckle
  12.8 g x6 (x1.23), rear head 56.9 g x2 (x1.33), front/middle head 37.3 g x4 (x1.38), servo plate 3.5 g x6,
  rocker 41.6 g x2 (x1.03), front arm 7.2 g x2, bogie 46.3 g x2 (x1.16), rocker block 0 (no free area),
  diff bar 15.4 g (x2.9, so keep its pocket small), body 59.4 g (x1.003; diff bracket left out, a pad with no
  holes). Total about 626 g per robot: pockets alone take 10.02 kg to about 9.4 kg, not 7.5 kg. The 1.9 kg left
  needs lighter motors and wheels (shortlist for the owner) or a decision to accept a higher target.

### CP-M5: Pockets, part 1: heads, head doublers, knuckles
- Goal: the corner parts lightened from their density maps and proven by FEA.
- Acceptance criteria:
  - Pockets drawn in the CAD (minimum web width, corner radius, hole-to-edge and hole-to-bend rules), laser files
    regenerated, FEA within the rule, all build checks pass.
- Recommended model: opus-5-5 medium
- Token estimate: about 300k (approximate)
- Status: done
- Model used: opus-5-5 high
- Result (2026-11-27): pockets from the CP-M4 maps (`PK`, `rbox` in `build_rover2.py`): head web window (rear 79 x
  39 mm, front/middle 36 x 39 mm, R 4), 2 slots 6 x 20 mm in each head doubler, 2 windows over the motor (9 mm rib
  between) and 2 small slots under it in each knuckle drop plate. Rules (Design) checked on every laser file:
  pocket web >= max(1.5 t, 4 mm) (`flats_e5.min_web`), pocket to bend >= 2 t + r, corners >= 3 mm; all pass
  (heads 8.0 / 6, doubler 6.0 / 6, knuckle 9.0 / 9). FEA (Calculated, 3 g): knuckle 65.3 / 96.5 MPa, 0.975 mm
  (1 mm rule: little left), rear head 32.0 MPa 0.17 mm, front/middle head 27.6 MPa 0.08 mm; all build checks pass.
  Mass 10.02 -> 9.81 kg (Calculated; 2.31 kg over 7.5 kg). Wall pockets (about 2 g each in the map) and a 7 mm
  slot past the bearing left out (too small for the web rule). `test_pockets.py` added; the topo test now checks
  the share the study recorded. The 8 stale-doc tests stay for CP-M7.

### CP-M6: Pockets, part 2: arms, bogies, doublers, servo plates, blocks, bar and body
- Goal: the rest of the structure lightened the same way.
- Acceptance criteria: as CP-M5, for the rockers, front arms, bogies, their doublers, servo plates, rocker blocks,
  the differential bar and the body walls and deck.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 300k (approximate)
- Status: done
- Model used: opus-5-5 high
- Result (2026-11-27): pockets where the CP-M4 maps cut most and the web rule leaves room: rear arm plate window
  s 99..160 x +/-18 (behind the tube, between its root bolts and the knee pin), each bogie leg s 49..67 x +/-14
  (between the tube joints' bolts), differential bar two 8 mm slots. All laser files keep the pocket web rule
  (6.0 / 6). FEA (Calculated, 3 g): rear arm 64.8 / 96.5 MPa, bogie 62.7, bar 45.6 MPa 0.34 mm; every running gap
  still >= 3.58 mm (D-036); all build checks pass. Mass 9.81 -> 9.73 kg (Calculated; 2.23 kg over 7.5 kg). Left
  out (a few grams each in the maps, or no room for the web rule): front arm, servo plates, rocker blocks, the
  arm doublers and tube plates, the head pads; body deck corners and tray end walls (about 20 g, left so the
  electronics layout and sensor grid stay as checked). Pockets alone took 10.02 -> 9.73 kg; reaching 7.5 kg needs
  lighter motors and wheels or a new target (owner decision).

### CP-M7: Close-out
- Goal: everything downstream agrees with the lighter robot.
- Acceptance criteria:
  - All sims, the BOM, the quote and the docs re-run; mass against 7.5 kg; the motor margin and run time.
  - If 7.5 kg is missed: a sourced shortlist of lighter motors and wheels for the owner.
- Recommended model: sonnet-5-5 medium
- Token estimate: about 200k (approximate)
- Status: done
- Model used: opus-5-5 medium
- Result (2026-11-28): BOM, quote, bench sheets, hardware list, loads sum and check re-run; manual, stage-2 status
  page and bench sheet carry 9.73 kg, 0.71 N.m / 14.5 kg.cm kerb need, x1.72 motor margin, 6.8 h run time,
  15.9 N flat wheel load, 87 N knee force. Test rules brought up to later decisions: motor screws M3 x 8 through
  the 6 mm knuckle (D-035), arms judged on the D-036 clearance rule, the mass baseline now records +294.8 g since
  CP-M1 and 293.1 g saved by the pockets. 517 tests pass. Mass 9.73 kg, 2.23 kg over 7.5 kg: shortlist in
  `LIGHTER_PARTS.md` (25D HP 75:1 motors save about 640 g -> about 9.09 kg; no lighter sourced 130 mm wheel,
  listed ones are 160-173 g vs 130 g assumed). Owner decision: a new target near 9.1 kg, or a structure redesign.

**D-037 (2026-11-28):** target 9.1 kg (CAD 8.9 kg, wheels at 170 g), Pololu 25D HP 75:1 motors, 3 mm heads, trimmed 6 mm knuckles, 1.5 mm deck.

### CP-M8: D-037, motor facts and sizing
- Goal: the sizing check uses the 25D motors, 170 g wheels and the continuous-load rule.
- Acceptance criteria:
  - D-037 in docs/DECISIONS.md; CP-M8..M13 in this plan.
  - Pololu 25D HP 75:1 and 99:1 (encoder): mass, no-load rpm, stall, continuous-load limit and shaft read from Pololu's pages, labelled.
  - sim/rover2_check.py: 25D table, motor and wheel mass, rule (c) slope load under the continuous limit; the choice passes (a)-(c) or the 99:1 is taken.
  - Sizing re-run; tests pass or the failures are listed for later CPs.
- Recommended model: sonnet-5-5 medium
- Token estimate: 120k (approximate)
- Status: done
- Model used: opus-5-5 medium
- Result (2026-11-28): Pololu pages read: 25D HP 75:1 / 99:1 (4846 / 4847) 104 g, 130 / 100 rpm, 22 / 29 kg.cm stall,
  continuous limit 4 kg.cm; 37D 70:1 (4754) 205 g, 10 kg.cm continuous. Rule (c) added to `sim/rover2_check.py`
  (`slope_kgcm`, `cont_kgcm`, `cool_enough`; the gap names the failed rule). The 25D failed (c) (4.6 kg.cm at
  9.73 kg, 4.3 at 9.1 kg): owner chose the 37D 70:1 (D-037 amended), which passes all three (margin x1.72, slope
  4.6 / 10 kg.cm, 0.66 m/s). Motor 205 g and wheels 170 g in the sums; the CAD picks them up at the next rebuild.

### CP-M9: 25D motor mount, trimmed knuckle, 4 mm hub (DROPPED, D-037 amended: the 37D stays)
- Goal: the knuckle carries the 25D motor and is trimmed around it.
- Acceptance criteria:
  - Motor can, face pattern and boss from the supplier drawing; hub for the 4 mm shaft to the wheel.
  - Knuckle outline trimmed; laser file passes the hole, edge and pocket rules.
  - All build checks pass (clash sweep, gaps, fasteners); knuckle FEA <= 96.5 MPa and 1 mm, or the old outline kept.
- Recommended model: opus-5-5 medium
- Token estimate: 250k (approximate)
- Status: dropped
- Model used: —

### CP-M10: 3 mm heads
- Goal: the heads are cut from 3 mm sheet.
- Acceptance criteria:
  - Head thickness 3 mm with its bend radius; fits, bolts and bearings re-checked; laser files pass.
  - Head FEA <= 96.5 MPa and 1 mm; build checks pass.
- Recommended model: sonnet-5-5 medium
- Token estimate: 200k (approximate)
- Status: done
- Model used: opus-5-5 medium
- Result (2026-11-28): heads 3 mm 5052, bend radius 3 mm (`HT`, `HR`). The kingpin bearing seat (doubler + head) has
  to hold two 3.9 mm bearing rings, so a 4 + 3 mm seat clashed: the head doubler went to the 6 mm knuckle plate
  (`DT`, seat 9 mm), no new sheet thickness; its CP-M5 slots dropped (the 9 mm pocket web does not fit). The stack
  above the head rises 1 mm (servo plate at 172). Laser files pass (heads 142 / 114 g each, pocket web 8.0 / 4.5;
  doubler 43 g). FEA (Calculated, 3 g): rear head 40.7 / 96.5 MPa, 0.21 mm; front / middle 33.9 MPa, 0.10 mm. All
  build checks pass. Mass 9.81 kg with the 170 g wheels (+240 g; heads and doublers about -160 g, Calculated).
  5 doc tests (bench sheet, manual x3, status page) carry the new numbers in CP-M13.

### CP-M11: 1.5 mm deck
- Goal: the deck is cut from 1.5 mm sheet.
- Acceptance criteria:
  - Deck at 1.5 mm, tray kept 2 mm; fasteners and rivnuts re-sized; laser file passes.
  - Body FEA <= 96.5 MPa and 1 mm (attention at the differential bracket); build checks pass.
- Recommended model: sonnet-5-5 medium
- Token estimate: 120k (approximate)
- Status: done
- Model used: opus-5-5 medium
- Result (Calculated): deck 1.5 mm 5052, 259.8 g (was 346.0 g); laser file passes (hole-to-edge 8.75, hole-to-bend 7.71 mm).
  Deck screws re-picked: J20 M3 x 6 into the lip rivnuts (3.7 mm engaged), J17 M3 x 6 (4.0 mm), J16 M4 x 25; all lengths pass.
  Body FEA 40.3 / 96.5 MPa, 0.815 mm (was 41.3 MPa, 0.839 mm); worst case the flat tray floor, the differential bracket below it.
  Rocker horns kept at their height; the bar sits 0.5 mm lower on the deck. Mass 9.72 kg (-86 g). Build checks pass.
  4 document tests fail on purpose (CP-M13).

### CP-M12: Full re-run
- Goal: every check agrees with the lighter robot.
- Acceptance criteria:
  - Build, check, contact, loads and the FEA for all parts re-run and pass; arm running gaps >= 3 mm.
  - Mass in the CAD reported (about 9.5 kg expected); any failure fixed or reported to the owner.
- Recommended model: opus-5-5 high
- Token estimate: 350k (approximate)
- Status: done
- Model used: opus-5-5 medium
- Result (Calculated, 3 g, 2026-11-28): build, check, contact, loads and all 10 FEA parts re-run; FEA all_ok True.
  rocker 66.0 MPa / 1.71 mm, front arm 83.2 / 0.71, bogie 64.7 / 1.82, knuckle 64.3 / 0.96, rear head 40.5 / 0.20,
  front/middle head 33.5 / 0.10, diff bar 49.7 / 0.37, body 40.3 / 0.82, rocker block 7.9 / 138, servo plate 1.1.
  Arm running gaps after deflection: rocker 4.01, bogie and front arm 3.58 mm (rule >= 3). Mass 9.72 kg (9,723 g).
  37D 70:1 at 9.72 kg: stall x1.72, 0.66 m/s top speed, slope 4.59 of 10 kg.cm continuous; run time 6.9 h; knee
  actuator 1.05 x rated (as before). 4 document tests fail on purpose (CP-M13).

### CP-M13: Close-out (D-037)
- Goal: documents, order and tests agree with the lighter robot (the 9.1 kg target was withdrawn, D-037 amended).
- Acceptance criteria:
  - BOM, order and quote: 12 x 37D 70:1 + 2 generic bench motors (D-037 amended); wheels at 170 g.
  - Manual, bench sheet (incl. the 5-minute slope heat test), status page, hardware list updated; all tests pass.
  - Mass reported; motor margins (incl. the slope rule) and run time reported.
- Recommended model: sonnet-5-5 medium
- Token estimate: 200k (approximate)
- Status: done
- Model used: opus-5-5 medium
- Result (2026-11-28): order already 12 x 37D 70:1 + 2 generic bench motors; the wheel row notes the 170 g used in the
  sums. Bench sheet row 13: the 5-minute 20 deg slope heat test. Manual (tipping 58 deg, wheel loads 8.74 / 8.76 /
  13.23 N), status page (9.72 kg, x1.72, slope 4.59 / 10 kg.cm, 6.9 h, 86.7 N), hardware list (M4 rivnut grip for
  the 1.5 mm deck), quote request regenerated. Loads summary: no mass target (D-037); D-033's 7.5 kg kept as a
  reference only. All 517 tests pass. Mass 9.72 kg (Calculated, CAD).

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-M1 | Load cases and mass baseline (done) | sonnet-5-5 medium | 150k |
| CP-M2 | Aluminium body (done) | opus-5-5 medium | 300k |
| CP-M3 | FEA harness (done) | opus-5-5 high | 350k |
| CP-M3b | Stiffen the heads and knuckle (D-034, D-035) | sonnet-5-5 medium | 400k (run 1) + 150k |
| CP-M3c | Box tube arms (D-035) | opus-5-5 medium | 350k |
| CP-M3d | Tube cut list, laser files, full re-run | sonnet-5-5 medium | 200k |
| CP-M4 | 2D topology study | opus-5-5 high | 300k |
| CP-M5 | Pockets: heads, head doublers, knuckles | opus-5-5 medium | 300k |
| CP-M6 | Pockets: arms, bogies, doublers, plates, blocks, bar, body | sonnet-5-5 medium | 300k |
| CP-M7 | Close-out | sonnet-5-5 medium | 200k |
| CP-M8 | D-037, motor facts and sizing | sonnet-5-5 medium | 120k |
| CP-M9 | (dropped, D-037 amended) | — | 0 |
| CP-M10 | 3 mm heads | sonnet-5-5 medium | 200k |
| CP-M11 | 1.5 mm deck | sonnet-5-5 medium | 120k |
| CP-M12 | Full re-run | opus-5-5 high | 350k |
| CP-M13 | Close-out (D-037) | sonnet-5-5 medium | 200k |
| | **Total** | | **about 4.3M** |

## Explorer 6 harness and bench H (D-038, 2026-11-28): cables, staged bench tests, test kit, results log (CP-H1..H8)

Owner (grill, 2026-11-28): all three parts; plugs at each device and at the body wall; GX12 panel connectors in
the tray side walls (moved to the front end wall, CP-H2 reopen 2026-11-29; then replaced by inline plugs at a hollow pivot shaft, D-039); every cable route drawn and checked in the CAD at every pose; 8 bench stages with hard gates on
a current-limited bench supply; a results file that feeds the measured values back into the sums; a bench kit in
the order (tools bought, rigs made from drawings). Today: `BENCH_2A.md` holds only the 18 + 1 whole-robot checks;
`WIRING.md` / `cables.csv` are the older carrier robot's; the order carries "Wiring, connectors, cable chain"
RM 110 x 2 (Assumption). One CP per run.

### CP-H1: Device pin lists and cable list
- Goal: every Explorer 6 cable is listed from the drive-board connectors (`pcb/drive.py`) to its device.
- Acceptance criteria:
  - Each device (6 motors with encoders, 4 servos, 2 knee actuators with pots and the home switch, 3 angle sensors,
    BEC, packs, switches, link) has its pins, signal, wire size (20 AWG power, 26 AWG signal), colour and tag.
  - Each outside cable has its GX12 pin count (2-8 pins, about 5 A a pin: Supplier-published, to confirm) and pin map;
    inside cables keep the board's JST-XH / screw terminals; every number labelled.
  - Count of wall connectors per side; motor power current (3 A limit, Calculated) under the pin and wire ratings.
  - Output `product/rover/e6_harness.json` from a script; a test checks every drive-board connector pin is used or
    marked spare.
- Recommended model: sonnet-5-5 medium
- Token estimate: 100k (approximate)
- Status: done
- Model used: sonnet-5-5 medium
- Result: `e6_harness.py` -> `e6_harness.json`: 29 cables, 15 through the walls (left 8: 3 motors, 2 servos, knee,
  bogie sensor, home switch; right 7). Every drive-board connector pin used once or marked spare. Motor 3 A peak,
  1.1 A on the 20 deg slope (Calculated); GX12 listings say 3 or 5 A: buy 5 A stated. MOT-RR and KNEE-L cross to the
  other wall's driver. Wire: 20 AWG power, 26 AWG signal; plus 18 AWG driver supply (6 A) and 14 AWG pack leads.
  Colours of the motor, servo and knee leads: check with a meter. Open for H2-H4: 15 holes (not about 12); no knee
  home switch in the CAD; the parts list has 3 MDD3A (needs 4) and no BEC, switches, XT60 or home switch lines.

### CP-H2: GX12 holes in the tray walls
- Goal: the wall connectors fit the 2 mm tray side walls.
- Acceptance criteria:
  - 12 mm holes (GX12 panel cut-out: Supplier-published, to confirm) drawn in the CAD at the CP-H1 count
    (15: 8 left, 7 right).
  - Hole edge >= 1.5 x diameter from edges, bends, windows and the rocker block; the nut and the mated plug body
    clear the arms in every pose and the boards inside.
  - Laser file passes; body FEA <= 96.5 MPa and 1 mm; build checks pass.
- Recommended model: sonnet-5-5 medium
- Token estimate: 120k (approximate)
- Status: done
- Model used: opus-5-5 medium
- Result: falsifier fired, D-038 reopened, owner chose the FRONT END wall (2026-11-29). `cad/rover/gx12_sites.py`
  (105 poses): side walls 0 sites, front end 18 (laser rule) / 6 (1.5 x d), rear end 3. 15 holes of 12.5 mm (Design)
  in three staggered rows (z 191 / 212.5 / 234, 26 mm across, min pitch 25.1 mm), sites in `e6_harness.json`; every
  hole >= 5.0 mm from the boards inside, nothing moving near the front wall. Tray laser file 69 holes, min hole to edge
  4.55 mm (rule 4); build: 0 clash poses, 9.71 kg (tray -10 g); body FEA 39.5 / 96.5 MPa (peak 52.1), 0.814 mm: pass.
  Kerb-on-slope and damper-window flags unchanged from before. Rule used: laser files' 2 t / 2 t + r (1.5 x d left 0
  sites on the side walls and 6 on the front).

### Hollow pivot P (D-039, 2026-11-29): cables through the arm pivot (CP-P1..P3, before CP-H3 resumes)

Owner (grill, 2026-11-29): 25 x 2 mm hollow shaft fixed to the body, 6705ZZ 25 x 32 x 4 bearings, cables through the
bore unbroken to keyed inline plugs on a bracket inside the tray; the front-wall GX12 holes go. One CP per run.
Reopened 2026-11-30 (D-039): two 61805 a hub, clamp block inside the tray, laser-cut plate hubs (CP-P1b). The ids
CP-P1..P3 also name the older carrier-robot CPs above: use the titles.

### CP-P1: Hollow pivot in the CAD
- Goal: both pivots carry the arms on a 25 mm hollow shaft clamped in the body block, and the front-wall holes are gone.
- Acceptance criteria:
  - Shaft 25 x 2 mm (21 mm bore), block bored 25 mm with slit and pinch bolt, 6705ZZ pairs in the rear and front arm
    hubs, inner-ring spacers resized, hub doubler discs about 46 mm, rubber grommets at both bore ends; fasteners and
    the laser files follow; every new number labelled.
  - The 15 GX12 holes removed from the tray; the knee home switch (reed + magnet, run 1) built.
  - Build: 0 clash poses, arm clearances >= 3 mm, a 21 mm bore clear from the tray inside to the outer shaft end;
    sim checks, contact and loads rerun (kerb-on-slope and damper-window flags may stay as before); mass reported.
  - `python -m pytest base_station/tests -q` passes; the uncommitted CP-H3 run-1 work (`e6_routes.py`) committed with
    this CP.
- Recommended model: opus-5-5 medium
- Token estimate: 250k (approximate)
- Status: done
- Model used: opus-5-5 medium
- Result (2026-11-29): `build_rover2.py` "pivot_bearing" / "pivot_shaft" / PIV. 25 x 2 mm 6061-T6 tube (y 93 to
  134.5), 25 mm clamp bore in the block with a 1 mm slit and an M3 x 30 pinch bolt (5 mm thread; corrected at CP-P2) 19 mm below the axis; 6705ZZ
  (no flange) one in each plate and doubler, outer rings flush (Loctite 641), inner rings clamped by 2 / 3 / 1 mm
  spacers (25.1 x 28) and a DIN 471 25 x 1.2 circlip (groove 23.9: 1.45 mm wall left, Calculated). Hub discs grew to
  56 mm, not about 46 (Design: M3 on r 22 keeps 4.4 mm from the 32 mm seat and from the edge; the laser rule needs
  4). Rubber grommets at both bore ends, 18 mm hole: an 18 mm cylinder passes from the tray inside to the outer end
  with nothing in it (21 mm in the tube between them). 15 front-wall holes removed; knee home reed switch and magnet
  built. Build: all 17 checks true, 0 clash poses of 315, min gaps rocker-to-body 8.0, front-arm-to-body 4.0,
  damper-to-bogie 4.0 mm; 9.711 kg (-2.2 g: block -25.6, J02 hardware -10.9, rocker plates -6.0, bearings +24,
  spacers +10.7, tray +4.9, Calculated). Contact, loads, sim checks rerun: unchanged (kerb-on-slope -0.16 and damper
  window flags as before). Block FEA 3.3 / 138 MPa (rest in CP-P2). Datums: the tube arms (CP-M3c) had no joint or
  step since that CP: J28 added, tube joints, the root doubler and the middle corner made bench sub-assemblies;
  access and datums all pass. Fits, datums, manual steps 1, 3, 4, pictures and pivot stack regenerated. 525 tests
  pass. Known: the tube joints' drawn fasteners carry joint id J16 (the ball links' id in the datums list).
- Corrections (CP-P2): the middle lock bolts were wrongly waived as a bench job: the 5.5 mm socket overlaps the head's
  own bearing by 0.15 mm3 on the bench too (probably older than CP-P1, hidden by a stale access file). Waiver removed, so two
  tests fail until lock_x moves about 0.5 mm or an open spanner is modelled. pivot_stack_y in rover2_checks.json was
  written by a script after the build. Still stale: static gap "knee_bearing_flange_gap" 0.8 (now a 3 mm spacer),
  E6_HARDWARE.md and the order lists (old shaft, nut, F688ZZ). fits.py types its 2.0 / 3.0 spacers.

### CP-P1b: Wider pivot bearings, clamp block inside the tray
- Goal: both pivots run on two 61805 a hub with the clamp block inside the tray, and the wheels stay where they are.
- Acceptance criteria:
  - 61805 pairs in 14 mm plate hubs (rear y 102-116: 10 + 4 mm; front y 117-131: 6 + 4 + 4 mm), 37 mm seats, rear
    doubler cut round the pivot, spacers and circlip resized; block, its bolts, dowels and pinch bolt inside the tray
    and reachable; laser files follow; every new number labelled.
  - Middle lock bolts moved about 0.5 mm so the 5.5 mm socket clears the head bearing; every bench entry in
    `datums.py` rechecked against its own sub-assembly: no false waivers, no prefix wider than its own bolts.
  - `fits.py` and the static pivot gap read the CAD's spacers, with tolerances on the 2 mm and 1 mm hub gaps.
  - Build 0 clash poses in all 315, arm clearances >= 3 mm (axial gaps at the shared pivot excepted, D-036), 18 mm
    cable bore clear, wheel and axle positions unchanged; sims rerun; mass reported; the slow build's cause looked at.
  - All tests pass with freshly regenerated access, datums and hardware outputs; test changes listed in the report.
- Recommended model: opus-5-5 medium
- Token estimate: 250k (approximate)
- Status: done (2026-11-30)
- Result: 0 clash in 315 poses; every clearance rule kept (smallest running gap 4.0 mm, front arm to body); wheels,
  axles and bogie pivot unchanged; 18 mm cable bore clear; 9.952 kg (+241 g: rings 149, bearings 120, rear doubler
  -42, the rest 14). Gaps on the solids 2.0 / 1.0 mm, worst case 0.53 / 0.79 (Calculated; Assumptions in `fits.py`).
  - Hubs are 60 mm (not 56: the 37 seat needs 4 mm webs), bolts M3 on r 24.25; clamp-block screws countersunk from
    outside at x +/-19, z 183 / 212 (the arms must come off to reach them); pinch bolt reached inside the tray.
  - Added beyond the plan: the rear root plate runs up to the hub ring (+11 g, the cut doubler's strength); laser files
    leave 36 / 24 mm pilots (the CP-P1 block file had the full 25 bore and the slit: nothing to bore); a DIN 988
    25 x 35 shim under the circlip (up to 0.73 mm of play otherwise); bearings bonded flush on the hub-to-hub side.
  - Lock bolts 13.0 -> 13.5: socket clear. All 9 bench entries now name their screws exactly and are checked against
    their own sub-assembly: all pass. Limit: other joints' fasteners are not obstacles in that check (as before).
  - Build 45 -> 11 min: each part's bounding box was worked out again for every pair (pose check 1.94 -> 0.77 s).
  - Tests changed: fits (knee gap -> the two CAD gaps; new bearing test), laser (rocker_doubler now one file, rings
    added, bored blanks may differ 5 % from the CAD), harness (slope current 1.1 -> 1.12 A, heavier robot).
- Not done here: strength (CP-P2); `rover2_fea.json` and its pictures are still run 1 on the old pivot. The order list's
  bearing line still counts F688ZZ only (61805 price needed). Other countersunk joints (J05, J08) count the head's
  height in the length, so J05's screws stand 2 mm past the bogie plate (not changed).
- Model used: opus-5-5 medium

### CP-P1c: 61905 hubs and the wider robot
- Goal: draw the 18 mm hubs on two 61905 and move the arms, bogies and wheels 8 mm out a side.
- Acceptance criteria:
  - Rear and front hubs 10 + 4 + 4 mm, 42 mm seat, two 61905 each; the rear outboard doubler whole again; hub size
    set so every hole keeps the plate rules.
  - Track 500 mm in `rover2_check.py` and the CAD; differential bar and links follow; overall width 550 mm.
  - 0 clashes, moving gaps at least 3 mm (`rover2_check`, `rover2_contact`, `fits.py`); loads rerun; mass reported.
- Recommended model: opus-5-5 medium
- Token estimate: 170k (approximate)
- Status: done (2026-11-30)
- Model used: opus-5-5 low
- Result (Calculated): 0 clashes of 315 poses, every build check passes, moving gaps at least 4.0 mm (2.0 wall to hub and
  1.0 hub to hub as designed), track 500, width 550 over the tyres (560 over everything drawn), 65 mm hubs, 10.259 kg (+307 g). Pivot bearings pass every full-rule
  case: rear 1.81, front 1.63 worst (rule 1.5). Tube 47.1 / 120 MPa, block screws 713 / 1130 N. Clamp rocking now 37.0 N.m
  (CP-P1d). The rear arm plate did not move, so the rear head is 8 mm longer (old FEA margin 2.38; rerun in CP-P2).
  Firmware half track 0.250 m (host tests not run: no C++ compiler on this PC).
  - Found: the 4 mm knee pins stick out as cantilevers and were never summed: 274.5 N design, rear 19 mm from the tube
    wall (11 before this CP) about 830 MPa, front 15 mm about 655 MPa (hand sums; an 8 mm stepped body cuts it about 8 times).
  - Found: the kingpin's side kick grows with the mass (6.89 N.m now); 608 with a 1 mm spacer is at about 1.55 and falls
    to about 1.46 at an estimated 10.9 kg: CP-P1f needs a wider seat or the 6000.
  - Not yet regenerated (CP-P2 run 3): quote pack, order list, manual, bench sheets, status page, harness drop rating,
    pictures: 10 of 532 tests fail, all of them comparing those with the CAD.

### CP-P1d: Full-height clamp post
- Goal: one 20 mm post a side clamps the tube and ties wall, floor and lip together.
- Acceptance criteria:
  - Post about 76 x 50 x 20 mm, two M4 pinch bolts across the slit, screws into wall, floor (flush below) and lip.
  - Electronics shelf notched for the cables; battery lift path and boards clear; all screws reachable.
  - 0 clashes; mass reported; `rover2_pivot.py` clamp sums use the real post and two M4.
- Recommended model: opus-5-5 medium
- Token estimate: 110k (approximate)
- Added (owner, 2026-12-01): stepped 8 mm knee actuator pins.
- Status: done (2026-12-01)
- Model used: opus-5-5 medium
- Result (Calculated): post 76 x 50 x 20 mm, 161 g; a column on +x, a cap under the lip and a free jaw on -x (no screw in
  the jaw, or the floor and wall would hold it open). Two M4 x 40, 4 M3 to the wall, 2 under the floor, 2 in the lip, all
  countersunk flush; wall doubler 69 mm tall. Shelf corners notched, front legs moved to x 18; lift path and boards clear.
  - 0 clashes of 315, every build check true, every drawn fastener reachable at assembly; 10.580 kg (+321 g: posts 217,
    knee pins, spacers and nut 77, rest 27). Tipping 56.9 deg, servo x4.0, 6.6 h.
  - Clamp holds 63.7 N.m against 38.9 worst: margin 1.64 (rule 1). Post screws 306 N wall, 341 N floor / lip (one rigid
    group; tray give left to FEA). Early post FEA, no side pushes: 31.7 / 138 MPa, peak 86.7 at the held patches (floor and
    lip faces held rigid), 99.5 % of the volume lightly loaded: room to lighten it. Pivot bearings 1.75 rear, 1.58 front.
  - Knee pins (design force 283.2 N): 8 / 6 / 4 mm steps, worst 203 MPa at the 4 mm end (250 allowed: C45 cold-drawn,
    Assumption). Front pin flanged with an M8 nut: a plain pin would rock in the 4 mm lever (about 390 MPa edge pressure
    with the old 4 mm pin, hand sum). Damper top pin 70 MPa.
  - Watch: the front pivot margin falls with mass: 1.5 at about 11.15 kg (scaled). CP-P1e and P1f add mass.
  - Not yet regenerated: manual, bench sheets, status page, harness drop rating, pictures (7 of 534 tests fail). The quote
    pack and order were rerun, but the order still prices F688ZZ pivots: CP-P2 run 3.

### CP-P1e: Bogie pivot on 6201
- Goal: bogie pivot on two 6201 and a 12 mm bolt.
- Acceptance criteria:
  - Hub 4 + 4 + 10 mm growing outward; 12 mm bolt with a flanged seat on the front arm; sensor cap moved out.
  - Damper, tubes and tyres at least 3 mm clear at every pose; bolt bending and seat lift-off summed.
  - 0 clashes; mass reported.
- Recommended model: opus-5-5 medium
- Token estimate: 110k (approximate)
- Status: done (2026-12-01)
- Model used: opus-5-5 medium
- Result (Calculated): two 6201 in two 10 mm rings (55 mm discs, 32H7 bored) against the 4 mm bogie plate, hub 163-187 mm;
  turned stainless bolt with a 28 mm flange on the front arm (its doubler carried on round the bolt, 8 mm), M10 nut inside,
  thin M10 nut outside; sensor cap 14 mm further out.
  - Changed from the plan: 4 + 10 + 10 instead of 4 + 4 + 10. The damper's pin sits 17.5 mm from the pivot, inside the edge
    of a 32 mm seat through all plates (16 mm radius plus the hole), so the bogie plate keeps a 22 mm bore, holds the pin
    (screwed in, flush) and is the bearings' shoulder. The bolt has an 11 mm neck and a chamfered flange: 12 mm left 2.6 mm
    to the damper's rod.
  - Bogie bearings 1.72 worst (was 0.17). Bolt worst 163 / 175 MPa (neck), flange 128, lift-off margin 1.53 (nut 17 N.m,
    8500 N). 175 = half of 350 MPa, cold-drawn 1.4301, Assumption. Damper gaps 3.0 to 3.1 at the bolt, 4.0 to the bogie.
  - 0 clashes of 315, every build check true, every drawn fastener reachable (hub ring screws on the bench). 11.025 kg
    (+444 g: bearings 132, rings less the old doubler 142, bolt and nut less sleeve 128, rest 42). Servo x3.8, 6.4 h.
  - Found: front pivot margin now 1.51, and CP-P1f adds mass: it will fall under 1.5. A 1 mm spacer between the front
    pivot's two 61905 (centres 9 to 10 mm) gives about 1.67; or lighten. Owner choice.
  - Clamp margin 1.57, knee pins 211 / 250 MPa, rear pivot 1.68. CI on CP-P1d: firmware tests pass (half track 0.250).
  - Not yet regenerated, as CP-P1d: 7 tests fail against the manual, sheets, status and harness rating. FEA not rerun.

### CP-P1f: Kingpins on 608
- Goal: every corner's kingpin on two 608 with a 1 mm spacer in a 15 mm seat.
- Acceptance criteria:
  - 6 + 3 + 6 mm seat, longer 8 mm bolt, servo and standoffs up to suit, hex drive unchanged.
  - Lock holes moved out with spanner room checked; seat lift-off of the M6 end summed.
  - 0 clashes, steering to full lock clear; mass reported.
- Recommended model: opus-5-5 medium
- Token estimate: 110k (approximate)
- Added (owner, 2026-12-01, followed the recommendation): a 1 mm spacer between the front pivot's two 61905.
- Status: done (2026-12-01)
- Model used: opus-5-5 medium
- Result (Calculated): two 608 per corner, 3 mm spacer (the plan's 1 mm gave about 1.45), centres 10 mm, seat 6 + 3 + 6 = 15 mm
  (22H7 reamed through), each bearing 1 mm out of it; ISO 7379 8 x 20; spacers 2 / 3 / 1 of 12 mm OD. Upper plate is a new
  52 x 48 x 6 pad. Knuckle to lower bearing 2.0 mm, to doubler 3.0. Servo hex 2.0 mm in the socket (2.1 before).
  - Every bearing of the full rule holds 1.5: rear 1.63, front 1.64 (with the spacer), bogie 1.67, kingpin 1.69.
  - Kingpin bolt 146 / 320 MPa; lift-off margin 1.48 (nut 6 N.m, 5000 N, 12 mm spacer). Lock holes at 17 mm, nut socket and
    keys reach. 0 clashes of 315, steering +/-60 clear (9.0 mm), every build check true, every drawn fastener reachable.
  - 11.331 kg (+307 g: pads 202, bearings 96, bolts and spacers 34, less 25 of web and doubler bore). Bogie bolt neck 167 /
    175 MPa and lift-off 1.48; clamp 1.53; knee pins 217 / 250; tipping 56.9 deg, servo x3.7, 6.3 h.
  - The head's tab bottom moved 160 to 161 mm: the raised web's bend met the tab's bend and the bend failed to draw.
  - Not yet regenerated: the same 7 tests; FEA not rerun.

### CP-P2: FEA at the new hubs and block
- Goal: the body, rear arm and front arm pass the 3 g rule with the hollow pivot.
- Acceptance criteria:
  - `fea.py` on body, rocker and front arm: stress and deflection within each part's D-034 / D-036 limits.
  - Any failing part thickened or its disc enlarged, rebuilt, and rerun until it passes, or the D-039 falsifier is
    reported.
  - Added 2026-11-30: after CP-P1b, rerun these and the block; bearing load in every case with the moment (static
    margin >= 1.5), side load, tube stress with the longer overhang, clamp slip.
- Recommended model: opus-5-5 medium
- Token estimate: 200k (approximate)
  - Added 2026-11-30 (full rule): run 3 after CP-P1c..P1f: FEA of body, body_arms with the side pushes, rocker, front arm,
    bogie, head and post; bearings, bolts, clamp and tube in `rover2_pivot.py` (bogie and kingpin included); bearing play
    in the gap numbers; then parts list, datums, manual, bench sheets and pictures regenerated, all tests pass.
- Run 3 recommended model: opus-5-5 medium; token estimate 220k (approximate)
- Status: done (2026-12-01, run 3)
- Model used: opus-5-5 low (runs 1, 2 and 3)
- Result (2026-11-29): plates pass: rear arm 65.9 / 96.5 MPa, 1.60 mm; front arm 82.7 / 96.5, 0.64 mm; body 38.4 /
  96.5, 0.80 / 1 mm; block 3.3 / 138; arm gaps under load 4.12 / 3.60 mm. Not in that FEA: the bearings (bore fixed),
  the slit clamp's preload and grip, the tube (hand sum 16 MPa at the block, Calculated).
  **Bearings fail the 3 g case:** the arm's side moment (front 6.54, rear 5.17 N.m) on two 6705 only 4 mm apart gives
  1647 N (front) and 1343 N (rear) each (Calculated), against C0 about 838 N (Supplier-published listings, 0.70-0.84
  kN). The old F688ZZ pair (5.2 mm) had 1270 N against 590-712 N: over too, never checked.
- Result run 2 (2026-11-30, new pivot): arms and block pass: rear arm 67.8 / 96.5 MPa, 1.63 mm (gap left 4.14); front
  arm 82.7 / 96.5, 0.59 mm (gap left 3.61, damper to bogie); block 7.8 / 138. Tube 44.2 / 120 MPa worst, push along
  the tube margin 4.7, block screws 671 / 1130 N: all pass (Calculated, `sim/rover2_pivot.py`).
  - **Run 1's 6.54 N.m used only the "masses where they are" model.** The rule (D-033) is the worse of the two models:
    12.2 N.m front. P1b's bearings were sized on the smaller number.
  - **Bearings (rule 1.5):** no side push: rear 2.93 / 1.52, front 2.64 / **1.45** (masses where they are / at the
    body). One wheel pushed sideways (half its 3 g load): rear **1.27 / 0.93**, front **1.18 / 0.95**. All three wheels
    of a side: rear **1.27 / 0.93**, front **0.97 / 0.80**. Every case would pass on two 61905 (25 x 42 x 9) in 18 mm
    hubs (8.0 mm centres needed, 9 available, not redrawn: an estimate; C0 4.3 kN, Supplier-published listings).
  - **Clamp fails by rocking:** one M3 on a 10 mm block holds 7.6 N.m before the bore's edge lifts; the pivot puts in
    11.3 / 21.6 N.m (no push), 34.8 worst. About 21 mm of clamp and two pinch bolts needed (Calculated; preload,
    friction and bore play Assumptions). This is play and fretting, not breakage.
  - **Body wall:** the old body model held both bores rigidly, so the arms' moments never loaded the wall. New
    `body_arms` case (free body, arm moments in the blocks): 56.0 MPa / 0.59 mm (masses where they are, passes) and
    **103.2 / 96.5 MPa, 1.31 / 1 mm** (at the body), at the block's top edge on the wall. Coarse mesh, bonded parts; the
    movement is read against the floor's middle.
  - **Same fault elsewhere, outside this CP:** the bogie pivot's F688ZZ pair (0.49 / 0.31 with no push) and the kingpin
    pair (0.54, side kick; 590 N, Supplier-published, the lowest listing that was taken; 338-710 N seen). Both were there before
    D-039 and were never checked with the moment.
  - Old body case, rerun: 43.5 / 96.5 MPa, 0.647 / 1 mm (passes, bores held). 532 tests pass. `rover2_fea.json` `all_ok` is now false.
  - Bearing play (20 um, Assumption) lets an arm tilt 2.9 mrad, tube bending adds up to 1.4: not in the gap numbers.
- Result run 3 (2026-12-01, Calculated): every part passes its rule; no D-039 falsifier fires; 538 tests pass.
  - Stress (MPa, allowed 96.5 unless said) and movement: body free with the arms' moments and 416 side-push cases 65.1,
    0.848 / 1 mm (was 103.2, 1.31); body with the bores held 59.6, 0.502; post 57.1 / 138 (peak 153.0 at the held patches);
    front arm 75.1; rear arm 83.8, 1.90; bogie 67.9, 1.14; heads 48.8 and 40.1; balance bar 52.7; servo plate 1.1.
  - Knuckle first failed: 1.113 / 1 mm (heavier robot). Its two upper windows now end at x 13 (was 21): 49.5 MPa, 0.956 mm.
    Robot 11.36 kg (+27 g). The other parts' FEA was run at 11.33 kg (0.3 % less load), the knuckle at 11.36.
  - Gaps under 3 g (rule 3): 3.83 worst (damper to bogie); with every bearing's play (20 um, Assumption) and the tube's
    bend added the worst way at once 3.18. Play was not in these numbers before.
  - `rover2_pivot.py` at 11.36 kg: bearings rear 1.63, front 1.63, bogie 1.67, kingpin 1.69 (rule 1.5); clamp 1.52; tube
    52.1 / 120; post screws 329 / 1130 and 366 / 680 N; bogie bolt neck 167.8 / 175; knee pins 217.7 / 250.
  - **New, owner decision: the side pushes also overload the rear arm and the bogie plate.** Rear arm 134.9 / 96.5 MPa
    (1.40; 20 of 416 cases over) and 3.94 mm, bogie 120.6 / 96.5 (1.25; 22 cases) and 2.41 mm. Both stay under the 193 MPa yield
    (70 % and 62 %), so the sums show no permanent bend, but the yield / 2 rule is not kept. The arms were never judged with a side
    push; the owner's full rule named the pivot, clamp and body. Gaps with a side push are not checked. Owner accepted (2026-12-01).
  - Regenerated: fits, datums, hardware, parts list, order, quote pack, harness rating (1.25 A), manual, bench sheets,
    status, pictures. Manual corrected beyond the numbers: 4 head screws (it said 2), 3 mm heads and 6 mm knuckles (it said 4).
    Shop text: bearing seats are drawn small and bored (it still asked for 16 mm holes), posts must be 6061-T6.
  - Parts list: bearings priced per type and turned parts added (no ringgit price for the 61905 and no
    price for the turned parts: Assumptions; 6201 and 608 prices from search listings, pages not opened).
  - Not done: mesh convergence (bogie) not rerun on the new hub; bonded parts, coarse body mesh, as before.

### CP-P3: Inline plugs and bracket in the harness
- Goal: the harness data, CAD, parts list and manual use the inline plugs at the shaft instead of the GX12 wall plugs.
- Acceptance criteria:
  - `e6_harness.py/json`: each outside cable gets a keyed inline plug type (by kind), the bracket site at each inner
    shaft end; GX12 and front-wall entries removed; tests updated.
  - Bracket and plugs drawn in the CAD clear of the boards and the battery lift path.
  - Parts list, manual pages and bench sheets regenerated; no internal ids in customer text; GAPS updated (home
    switch drawn).
- Recommended model: sonnet-5-5 medium
- Token estimate: 150k (approximate)
- Status: done (2026-12-01)
- Model used: opus-5-5 low
- Result (2026-12-01): `e6_harness.py` drops the GX12 wall plugs; 15 inline plugs (left 8, right 7) on one printed bracket
  a side (x -98..-68, y 60..64, between the battery tray and the side wall), two M3 x 12 from below.
  - Plug (Design): Molex Micro-Fit 3.0, the circuits and rows are the key: motor 6 (2 rows), servo 3, knee 5, angle sensor 4,
    home switch 2. D-038 turned Micro-Fit down for its crimp tool; the JST-XH board ends need crimping anyway and the SN-28B
    crimper is on the other robot's list. GX12 inline pairs not taken: a listed solder cup is 0.8 mm, too small for 20 AWG.
  - Molex PS-43650 (Supplier-published, read 2026-12-01): 5 A a contact at 20 AWG (motor 3.0 A peak); insulation to 1.85 mm
    for 20-24 AWG but 1.27 mm for 26-30. So the arm cables' signal wires are 24 AWG, not D-038's 26 AWG silicone (about
    1.5 mm, Assumption).
  - Bundle 15.9 / 15.4 mm in the 18 mm grommet hole (Calculated on assumed wire sizes), plugs crimped after the pull.
  - CAD: 0 clashes, 0 clash poses; plugs to battery lift path 6.0 mm, to the wall 5.8, to the drive board 35, to the post 30 (the
    room for the cable bend). Tray: 4 floor holes; the home switch was already drawn (gap closed). 11.37 kg (+6.6 g, screws);
    brackets and plugs are counted in the 200 g wiring allowance (Assumption, likely low).
  - FEA with the 4 floor holes: body free with side pushes 68.0 / 96.5 MPa, 0.902 / 1 mm (was 65.1, 0.848); bores held 60.6, 0.525 (was 59.6, 0.502).
  - Manual: bracket in step 2, plug table in 2.2 (pin order, crimp after the pull, 30 matings). 540 tests pass.
  - `gx12_sites.py` and its output removed; `e6_routes.py` stops with a message until CP-H3 redraws the body part.
  - Not done: keying not tried on real parts; plug envelopes are Assumptions; the bends and tails are CP-H3; part prices CP-H4.

### CP-H3: Cable routes in the CAD
- Goal: every cable has a drawn route and a length that holds in every pose.
- Acceptance criteria:
  - Routes as polylines: board to wall inside the tray; wall to device along its arm (clip points on arm bolts),
    with a service loop at each pivot, the steering corners and the knee.
  - Length checked at both arm stops, steering +/-60 deg and knees up / down: cut length = longest stretched length
    + 10 % + loops (Design).
  - No route crosses a running gap or touches a tyre; distance to moving parts >= 3 mm (as D-036); clashes reported.
- Recommended model: opus-5-5 high
- Token estimate: 300k (approximate)
- Status: done (run 2, 2026-12-02; run 1 of 2026-11-29 was blocked: no body-to-arm hop kept 3 mm, hence D-039)
- Model used: opus-5-5 low
- Result (run 2, Calculated): `e6_routes.py` redrawn: plug bracket, pivot tube, over the grommet in one layer (each cable at its own
  angle), rear cables behind the front hub and down the rear arm's outer face, front cables under the front arm, across the bogie axis.
  - 126 spans, 216 poses (arm stops, knees, bogie -55..+38, steering): **0 failing, worst 3.18 mm** (to the fixed circlip, a flat face;
    everything else 4.2 mm or more, so the 0.8 mm mesh tolerance does not matter). At the tube's end the cables lie on the grommet.
  - Cut lengths (left): motors 710 rear, 760 middle, 790 front; servos 540, 620; knee 450; home switch 530; sensor 480 mm. Tails
    290-540, board cables 110-440 (straight runs; board connector places from `drive_layout.py`). Loops cover every move.
  - **Design change (owner may overrule): the bogie's front-down stop is 38 deg, not 55** (about 37 with a 4.5 mm spacer inside the
    damper). At 40 deg and over the middle motor sweeps the tube's end. Front up stays 55 (213 mm step, 150 mm kerb 35.2). Cost: a front
    wheel can hang at most about 155 mm below the middle one (was 213) before the rest of the side tips with it; a 150 mm kerb still
    passes both ways.
  - Not checked: bend radii (corners drawn sharp), cables against each other, steering between 0 and 60, tyre squash, a cable that
    slips its tie. The motor lead's exit place is an Assumption.

### CP-H4: Harness outputs, manual chapter and order lines
- Goal: the harness can be built and bought from the files.
- Acceptance criteria:
  - Generated `product/rover/e6_cables.csv` and `product/rover/E6_WIRING.md` (cut lengths, pin maps, tags, order of
    wiring, solder and continuity notes).
  - A wiring chapter in `manual_e6/` in customer wording (Explorer 6, no internal ids), licence rules kept.
  - BOM lines: silicone wire by size and colour, braided sleeve, heat-shrink, Micro-Fit plugs, contacts, clips, JST-XH
    leads; prices labelled; the RM 110 Assumption line replaced.
  - Tests: the cable list matches the CAD lengths and the pin lists; the manual names only real files and commands.
- Recommended model: sonnet-5-5 medium
- Token estimate: 150k (approximate)
- Status: done (2026-12-02)
- Model used: opus-5-5 low
- Result: `e6_wiring.py` writes `e6_cables.csv` (178 wires to cut), `E6_WIRING.md`, 16 harness lines in the parts list (the RM 110 line
  is gone; all prices Assumptions, none opened) and the cable table of the new manual chapter 3. MDD3A 3 -> 4.
  - **Harness 526 g (Calculated on assumed wire masses), not the 200 g allowance: robot 11.69 kg (was 11.37).** Still inside every rule
    (Calculated): bearings 1.58 worst (rule 1.5), kingpin 1.64, bogie bolt neck 172.8 / 175 MPa, clamp 1.47 (rule 1), knee pins 224 / 250,
    motor x1.43, slope 5.52 of 10 kg.cm, 6.2 h, tipping 57 deg. FEA rerun at 11.69 kg: see CP-H8.
  - 549 tests pass.

### CP-H5: Staged bench plan
- Goal: each part is proven on the bench before it goes in the robot.
- Acceptance criteria:
  - Stages, each with steps, expected values (from the sums, labelled), a pass rule and a hard gate:
    1 drive board alone (USB, then 12 V at a 0.3 A limit: rails, link, outputs braked);
    2 one motor and its MDD3A (12 V, 3.5 A limit: direction, 4480 counts a turn, 3 A firmware limit at stall,
    5-minute heat on a load);
    3 servo and BEC (range, 11.1 us per deg, stall current);
    4 knee actuator (6.25 s stroke, pot, home switch);
    5 sensors (3 angle sensors, pack monitor);
    6 harness continuity and pin-to-pin isolation, every cable, every pose;
    7 first robot power-up on the bench supply (2 A limit, wheels in the air);
    8 the 3S pack, then the whole-robot checks of `BENCH_2A.md`.
  - Generated by `bench_sheets.py` (new `BENCH_2A_STAGES.md`); a test keeps it current with the sums.
  - Bench supply: the owner's 36 V current-limited unit (Owner; about 5 A needed at stage 2).
- Recommended model: sonnet-5-5 medium
- Token estimate: 150k (approximate)
- Status: done (2026-12-02)
- Model used: opus-5-5 low
- Result: `bench_2a_stages.py` (one step list for H5-H7) -> `BENCH_2A_STAGES.md`, written by `bench_sheets.py`: 8 stages, each with steps,
  labelled expected values from the sums, a pass rule and a gate; stage 6 has a row for each of the 29 cables. Stall current is read at
  6 V and doubled (the plan's 3.5 A limit cannot pass 5.5 A). Tests keep it current. Expected values marked Assumption (idle currents,
  heat limits, servo and knee stall) are first guesses for the bench to replace.

### CP-H6: Bench kit
- Goal: the tools and rigs the stages need are listed, drawn and priced.
- Acceptance criteria:
  - Buy list: multimeter (continuity), DC clamp meter, IR thermometer, 50 kg luggage scale, kitchen scale, digital
    angle gauge, soldering kit, heat-shrink; prices labelled, one kit for both robots, a bench-kit section in the
    order.
  - Made rigs with drawings (DXF and a dimensioned picture): 150 mm kerb block, 1.2 m ramp at 20 deg, a torque arm
    on a wheel hub, wheel-load blocks; plywood or offcuts.
  - Each stage step in CP-H5 names the tool or rig it uses.
- Recommended model: sonnet-5-5 medium
- Token estimate: 120k (approximate)
- Status: done (2026-12-02)
- Model used: opus-5-5 low
- Result: `bench_kit.py` -> `E6_BENCH_KIT.md`, four rigs as DXF and dimensioned pictures in `bench_rigs/` (150 mm kerb block, 1.2 m ramp at 20 deg,
  200 mm torque arm, wheel-load blocks), a bench-kit cost of about RM 735.9 (estimate). All prices are
  Assumptions (none opened). Every tool a step names is bought, made or already there (test).

### CP-H7: Results file and feedback
- Goal: measured values come back into the sums.
- Acceptance criteria:
  - A results file (one entry per stage step: value, unit, date, by) and a script that marks pass / fail against the
    expected value.
  - The values the sums assume (mass, wheel mass, damper rate, servo scale, stroke time, counts a turn, stall
    current) are replaced by the measurement labelled "Owner (bench, date)", and the chain re-runs.
  - With an empty results file everything stays as today; a test keeps the sheet, the results and the sums agreeing.
- Recommended model: opus-5-5 medium
- Token estimate: 200k (approximate)
- Status: done (2026-12-02)
- Model used: opus-5-5 low
- Result: `bench_2a_results.json` (empty), `bench_results.py` (pass / fail, gates, what feeds back, `--add`, `--rerun`), `sim/bench_owner.py`. Mass,
  wheel mass, damper rate and stall current replace the assumed values in the sums, labelled "Owner (bench, date)"; counts a turn, servo
  scale and stroke time are printed as firmware settings. The newest reading counts; `"use": false` keeps one out. Empty file: nothing
  changes (test). The part loads, pivot and FEA take the CAD's mass, not the weighed one: after a new mass set `wiring_g` to match and
  rebuild (not in `--rerun`).

### CP-H8: Close-out (D-038)
- Goal: the repo agrees with the harness and bench work.
- Acceptance criteria:
  - All tests pass; status page, hardware list, order and quote current; mass with the harness reported.
  - D-038 result noted; memory updated.
- Recommended model: sonnet-5-5 medium
- Token estimate: 80k (approximate)
- Status: done (2026-12-02)
- Model used: opus-5-5 low
- Result: status page, hardware list, order and quote regenerated; 561 tests pass; **robot with the harness 11.69 kg** (Calculated; harness
  526 g on assumed wire masses).
  - FEA of every part at 11.69 kg (MPa of 96.5 unless said; mm): knuckle 51.0, **0.985 / 1**; body with the arms and side pushes 69.9,
    0.927 / 1; body bores held 62.4, 0.540; bogie 70.0, 1.18; rear arm 86.8, 1.96; front arm 77.5; heads 50.4, 41.4; balance bar 53.1;
    post 58.8 / 138. Gaps at 3 g 3.83 worst, 3.17 with play (rule 3). Mesh convergence not rerun.
  - The accepted side-push overload grew with the mass: rear arm 139.7 (1.45 of yield / 2, 72 % of yield, 22 of 416 cases), bogie plate
    124.3 (1.29, 64 %, 26 cases). Owner accepted 1.40 and 1.25 at 11.36 kg: told of the new values at close-out.

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-H1 | Device pin lists and cable list | sonnet-5-5 medium | 100k |
| CP-H2 | GX12 holes in the tray walls | sonnet-5-5 medium | 120k |
| CP-H3 | Cable routes in the CAD | opus-5-5 high | 300k |
| CP-H4 | Harness outputs, manual chapter, order lines | sonnet-5-5 medium | 150k |
| CP-H5 | Staged bench plan | sonnet-5-5 medium | 150k |
| CP-H6 | Bench kit | sonnet-5-5 medium | 120k |
| CP-H7 | Results file and feedback | opus-5-5 medium | 200k |
| CP-H8 | Close-out (D-038) | sonnet-5-5 medium | 80k |
| | **Total** | | **about 1.2M** |

## Explorer 6 simulation and flowcharts V (D-040, 2026-12-02): I/O list, safety, calibration, flowcharts, MuJoCo, ROS 2 + Gazebo (CP-V1..V15)

Owner (grill, 2026-12-02): hardware and PCBs on hold; flowcharts before simulation; the operator picks one of four
surface setups (Flat, Rough, Slope, Kerb), the robot guards; a hardware e-stop plus the software stops; one robot
description for MuJoCo and Gazebo; the real C++ firmware in the MuJoCo loop; ROS 2 Jazzy + Gazebo Harmonic on D:.
Owner's standing request: point out errors early, choose the cheapest test that removes a risk, treat safety as a
design input, and end each CP with a short note on how a robotics developer thinks about that step and the mistakes
to avoid. One CP per run.

### CP-V1: Record D-040 and this plan
- Goal: the decisions and the checkpoint list are in the repo.
- Acceptance criteria:
  - D-040 in `docs/DECISIONS.md` with context, decision, alternatives, trade-off, falsifier and plan.
  - CP-V1..V15 here, each with goal, acceptance criteria, model, tokens, status and model used.
  - All tests pass.
- Recommended model: haiku-5-5
- Token estimate: 25k (approximate)
- Status: done (2026-12-02)
- Model used: opus-5-5 low

### CP-V2: I/O list
- Goal: every Explorer 6 motor, sensor, signal and control variable is listed once, like a PLC I/O list.
- Acceptance criteria:
  - Each item has a tag, type (digital in / out, analog, PWM, encoder, bus), range, units, board and pin, update
    rate where known, and an evidence label; generated by a script from the CAD data, the drive-board pin map and the
    harness list, not typed by hand.
  - The hardware e-stop input and the surface-setup selector are included (new, marked Design).
  - Any mismatch between the CAD, the harness and the firmware is listed (for example the drive board's lift motor
    and knee home switch against the CAD's two knees).
  - A test keeps the list in step with the pin map.
- Recommended model: sonnet-5-5 high
- Token estimate: 80k (approximate)
- Status: done (2026-12-02)
- Model used: opus-5-5 low
- Result: `e6_io_list.py` -> `e6_io_list.json` and `E6_IO_LIST.md`: 52 I/O rows (drive board, brain, switches, D-040
  e-stop), 21 link variables (Drive / Config / Status), 7 fault bits, 3 new variables (surface setup, e-stop pressed,
  reset needed). Test `test_e6_io_list.py`: every drive-board GPIO listed once, the fields add up to the frame lengths.
  Mismatches (high): both knees on one MDD3A channel; knee pots capped (time estimate); IMU and lasers not on the
  Explorer 6 CAD; no hardware e-stop. (Medium): one knee home switch (left); all 30 RP2040 pins used, brain GPIO 47 the
  only spare; speed gains default 0; per-motor currents are estimates. (Low): 'lift' names on the knee channel.
  Checked and fine: the steering order remap (kServoChannel) already in main.cpp. 568 tests pass.

### CP-V2a: Drive board rev 2 schematic, pin map and cable cores (D-041)
- Goal: the drive board's schematic, pin map and cable list fix the knee mismatches on paper (no routing, no order).
- Acceptance criteria:
  - Right knee on MDD3A 4 M2 from PCA9685 LED6 / LED7 with 10k pull-downs; left knee stays on M1 (LED4 / LED5).
  - Knee pots on GPIO 28 / 29 (ADC2 / ADC3): 3.3 V through 100 ohm, wiper through 10k into 100 nF; plugs J29 / J30.
  - Heartbeat LED on PCA9685 LED8; the home switch plug J22 not connected; every 'lift' name on the board is 'knee'.
  - Cable cores follow (knee motors on their own channels, pot wires to J29 / J30, MDD3A 4 signal cable 5 wires);
    the I/O list, wiring, costs and bench sheet regenerated; ERC passes; all tests pass.
  - The rev 1 layout and order files are marked superseded, do not order; the layout and fab tests are skipped with
    that reason until the re-route (after the hardware hold lifts).
- Recommended model: sonnet-5-5 high
- Token estimate: 80k (approximate)
- Status: done (2026-12-02)
- Model used: opus-5-5 low
- Result: `pcb/drive.py` (133 parts, 95 nets, ERC pass), `drive_board.json`, `DRIVE_BOARD.md`, `e6_harness.py`,
  `e6_io_list.py`; new parts R14, R15, R34, R35, C27, J29, J30 (R9, R10, C26 reused for the left pot) placed clear of
  the others but not routed. `fab_drive/SUPERSEDED.md` and a banner on `DRIVE_LAYOUT.md`; `drive.kicad_pcb` left as
  routed rev 1. Inside-tray tail lengths recomputed for the pot wires (`e6_routes.json`, arm routes unchanged).
  Harness 526 -> 536 g and parts list +RM 5.80 (pot wires run to the board instead of being capped). The I/O list
  now flags what is left: firmware (CP-V2c), the switch still in the CAD (CP-V2b), IMU and lasers (CP-V2b), e-stop
  (CP-V3). A strict expected-fail test waits for the firmware's knee pot pins (CP-V2c). 568 pass, 2 skipped, 1 xfail.

### CP-V2b: Cable list and CAD: home switch out, IMU and laser mounts in (D-041)
- Goal: the CAD and harness match the rev 2 board, and the IMU and lasers have a designed place.
- Acceptance criteria:
  - Knee home switch, magnet, its cable SW-HOME, wall plug, route and bench step removed; J22 removed from the board.
  - IMU (GY-521) screwed flat to the tray near the body's middle, axes along the body's; its cable to the carrier.
  - The 3 lasers (VL53L0X) on one printed bracket behind a window in the front wall: middle straight ahead, sides
    angled out, each tilted up so its 25 deg cone meets the floor only past its range (angles from the CAD height).
  - Mass report, parts list and harness regenerated; the I/O list shows IMU 1 / lasers 3 in the CAD; all tests pass.
- Recommended model: opus-5-5 medium
- Token estimate: 100k (approximate)
- Status: done (2026-12-02)
- Model used: opus-5-5 low
- Result: switch, magnet, SW-HOME cable and its plug site, route, bench step S4.6 and J22 gone (drive board 132 parts,
  ERC pass). IMU on 2 nylon standoffs on the floor at x 38, y 66 (beside the drive board, under the shelf's edge; the
  body's middle is at x 5), X arrow forward. Lasers on a printed PETG bracket (about 30 g) screwed through the front
  wall: optical centres 220 mm up, middle straight ahead, sides 30 deg out, all tilted up 3 deg (Calculated from the
  height, view and range + 1 deg for build error); three windows (the AC said one: three keep the wall stronger). New
  CAD check: the 25 deg views clear every part over 81 arm, knee, bogie and steering poses; at rest the floor is met at
  1.33 m (range 1.2 m). Known limit: with the knees raised the body pitches nose down and the lasers meet the floor at
  about 0.54 m (carried to CP-V7). Cables IMU and LAS-F / FL / FR to the brain's J13 / J15-17. CAD 11,105 -> 11,139 g.
  The I/O list now shows IMU 1 / 1 / 1 and lasers 3 / 3 / 3 (CAD / harness / firmware).

### CP-V2c: Knee firmware, stall check and I/O list close-out (D-041)
- Goal: the drive board firmware drives each knee on its own channel to a measured position.
- Acceptance criteria:
  - Two knee channels (PCA9685 4-5, 6-7); knee pots read on GPIO 28 / 29 (`kKneePot`); position loop per knee to the
    Drive frame's target; heartbeat on PCA9685 LED8; the home switch code gone.
  - Stops: a pot reading outside its calibrated ends (broken wire) or a move longer than a full stroke (stall) stops
    that knee and raises kKneeFault; kKneeEstimated stays clear.
  - Wheel stall check: drive applied but under a set speed for 0.5 s stops that wheel and raises a fault.
  - Host tests for each; the strict expected-fail pin test passes and its mark is removed; the I/O list's knee
    mismatches are closed (including "firmware still homes on a switch that is gone"); all tests pass.
  - The knee text follows the firmware: DRIVE_BOARD.md section 6, the manual's chapter 2 knee paragraph and fault
    table, bench step S7.5 (no homing).
- Recommended model: sonnet-5-5 high
- Token estimate: 100k (approximate)
- Status: done (2026-12-03)
- Model used: opus-5-5 low
- Result: `drive_core.h` has one `Knee` per side on its own PCA9685 pair (4-5, 6-7), positioned from its pot (GPIO
  28 / 29, `kKneePot`, four ADC samples) between calibrated ends in Config (`knee_pot_lo` / `hi`; the whole ADC range
  until calibrated); starts at 2 % off target, stops within 0.5 %, brings back a knee pushed off. Stops, latched as
  kKneeFault and holding both knees (one alone twists the body): pot within 1 % of a rail or 2.5 % past an end for
  30 ms; under 1 % travel the right way in 1 s (stall, or swapped motor / pot wires); a move over 1.3 x the stroke.
  "hold" clears it once the pot reads in range. kKneeEstimated never set; kKneeHome retired (bit 2 free). Wheel
  stall: 2 V or more but under 2 rpm (Assumptions) for `wheel_stall_ms` (500, Owner D-041) switches that wheel off
  with kWheelStall until its target is 0. Heartbeat LED on PCA9685 LED8. Brain: `kpot [down|up|reset]` takes the
  ends where the knees stop (manual 2.3), messages for both faults. 13 new host tests (24 in test_drive_core /
  link, all 290 firmware host tests pass; one Zig cache error passed on re-run); both firmwares build (drive board
  UF2 20.4 kB, brain RAM 15.6 %, flash 17.0 %). The strict expected-fail pin test passes and its mark is gone; the
  I/O list shows no knee mismatch. DRIVE_BOARD.md sections 5, 6 and 8, drive_board.json safety, manual chapter 2
  (knee wiring, `kpot` steps, fault cards) and chapter 3 (home-switch leftovers from CP-V2b), bench S7.5. 571 passed,
  2 skipped. Not checked on hardware: pot direction, real ends, ADC noise, the stall thresholds.

### CP-V3: Safety: hazards, safe states, e-stop design
- Goal: the robot's hazards and how each is stopped are written down before any logic changes.
- Acceptance criteria:
  - Hazard list (moving wheels and arms, pinch points at the knees and bogies, runaway, tipping, battery fire and
    short, stored energy in the knees) with a simple severity x likelihood rating and the control for each.
  - Safe state per subsystem when power is cut (wheels, steering, knees), with what the simulation must confirm.
  - Stop layers: hardware e-stop (latching, cuts the motor pack, brain stays powered, deliberate reset), software
    STOP, link loss on each link; stop category and reaction time for each.
  - E-stop added to the wiring design (switch rating against the 20 A fuse, relay if needed, the brain's sense input).
  - Battery handling and bench safety rules (current-limited supply, first power-up) referenced from the bench plan.
  - The brain's reaction to kWheelStall (CP-V2c: today a message only; the board has already stopped that wheel)
    and to kKneeFault, with their stop category.
  - Open wiper wire (CP-V2c, `DRIVE_BOARD.md` section 6): not seen by the pot range check, only by the progress
    check on the next move. Decide whether the routed board gets a 1 M pull-down on each wiper (catches it at
    rest, under 1.1 % reading error).
- Recommended model: opus-5-5 medium
- Token estimate: 70k (approximate)
- Status: done (2026-12-03)
- Model used: opus-5-5 low
- Result: D-042 (owner grill, 6 questions). `E6_SAFETY.md`: 17 hazards rated S x L before and after their control
  (none left high), the safe state of each part with the motor power cut and what CP-V10 must confirm, the stop
  layers with IEC 60204-1 categories and reaction times taken from the firmware, the e-stop, battery and bench rules
  (daily e-stop check). E-stop (`e6_estop.py`, `e6_estop.json`): latching mushroom on the fixed deck (rear), RESET
  on the rear wall, K1 40 A automotive relay in the motor pack + lead, K2 cube relay as the hold-in fed through the
  e-stop (a hold-in on K1's switched side would be held live by the drive board's capacitors and could re-close
  without RESET); 8 rating checks pass (Assumption part values, coils 0.18 A Calculated). Sense: the drive board's
  INA219 (pack under 5 V), no new pin, GPIO 47 free. The wheels coast after an e-stop (category 0, accepted);
  STOP brakes (category 2). Parts list +RM 35 (Assumption prices). Bench S8.8-S8.12. I/O list:
  e-stop in the wiring design; CAD to CP-V3a; the software reset to CP-V8 (high). Brain reaction to kWheelStall /
  kKneeFault: software STOP (CP-V8). Open wiper: a 1 M pull-down on each wiper when the board is routed (Design).
  Found on the way: the drive board has no hardware watchdog (a hung RP2040 keeps the wheels at their last duty) and
  a failed PCA9685 write is not seen: both to CP-V8. 579 passed, 2 skipped.

### CP-V3a: E-stop, RESET and relays in the CAD and the harness (D-042)
- Goal: the e-stop circuit of `e6_estop.py` is drawn, cut and routed like every other part.
- Acceptance criteria:
  - E-stop (22 mm hole; a 30 mm head, CP-V3a: a 40 mm one blocks the hatch) on the fixed deck at the rear, clear of the hatch and
    every moving part over the 81 poses; RESET (12 mm) on the rear wall beside the motor switch; K1 and K2 with
    their sockets inside the tray near the motor switch; F2 inline.
  - Their cables in `e6_harness.py` and routed (`e6_routes.py`), the BAT lead through K1; mass report, parts list,
    datums (a joint and a step for each), wiring sheet regenerated; the I/O list shows the e-stop in the CAD.
  - All tests pass.
- Recommended model: opus-5-5 medium
- Token estimate: 90k (approximate)
- Status: done (2026-12-03)
- Model used: opus-5-5 low
- Result: e-stop (`estop`) at x -118, y -75 on the fixed deck's right strip with a **30 mm head** (a 40 mm head
  overlaps the battery hatch; the 30 mm one clears it by 2 mm), the tray lip notched 36 mm under its ring nut (6 mm
  from the lip bend); RESET at y -83, z 225 in the rear wall (y -84 put its hole 5.9 mm from the side bend line in
  the flat: moved); K1 and K2 on the floor in the rear right corner on one M3 each. New CAD check
  `estop_reach_clear`: a 60 x 80 mm space above the head is clear of every part at rest and over the 81 arm and
  corner poses. Datums J32-J34 and steps 2, 4, 5; access_ok. Cables ESTOP (120 mm), RESET (110), RELAY-GND (330;
  a twin ferrule with BEC-IN's GND on J28: every drive board GND pin is in use), BAT through K1. CAD 11,724 ->
  11,831 g (+106 g); harness 537 g; parts RM 6,518.6. FEA: knuckle 0.999 of 1 mm (was 0.988),
  bogie 70.8 / 96.5 MPa; pivot sums: bogie bolt 11 mm neck 174.9 of 175 MPa, pivot bearings 1.56 (rule 1.5). **No
  room left for more mass** on those three. I/O list: e-stop 1 / 1 / 0 (firmware in CP-V8). 581 passed, 2 skipped.

### CP-V3b: Bogie bolt bar and pivot bearing rating (D-043, spec only)
- Goal: the bogie bolt and the pivot bearings get 10 % headroom without any CAD change.
- Acceptance criteria:
  - D-043 recorded.
  - The bolt's allowable from titanium grade 5 (labelled; 1.4057 dropped: magnetic), its neck stress at most 90 % of it.
  - The pivot bearing C0 4.6 kN, labelled with the maker's-sheet condition; margin at least 1.65 in every case.
  - The parts list, hardware list and bolt item name the bar and the bearing condition.
  - Pivot sums rerun, status page updated, all tests pass.
- Recommended model: sonnet-5-5 medium
- Token estimate: 40k (approximate)
- Status: done (2026-12-03)
- Model used: opus-5-5 low
- Result: bogie bolt in titanium grade 5 (Ti-6Al-4V, yield 830 typical, allowable 415 MPa; anti-seize on its M10
  thread; about RM 120 each, Assumption): neck 174.1 MPa (42 %). The first pick, 1.4057 QT800, was dropped: it is
  magnetic and the bogie angle sensor's magnet is glued on the bolt's end. Its CAD density is titanium's: robot
  11,831 -> 11,773 g. 61905 C0 4.6 kN (bought only from a maker whose sheet says so): arm pivot bearings 1.68 (rear
  and front). Also seen: bogie 6201 1.61 and kingpin 608 1.63 meet the 1.5 rule but sit inside the 10 % band (not in
  D-043's list: owner to decide). Knuckle unchanged at 0.999 mm (CP-V3c). Parts RM 6,633.6.
  581 + 1 tests pass.

### CP-V3c: Knuckle gusset (D-043)
- Goal: the knuckle bends 0.90 mm or less in every FEA case.
- Acceptance criteria:
  - A bolted gusset across each knuckle's bend: drawn, holes, a joint and a step; clear of the tyre, the motor and
    the steering over all poses.
  - FEA 0.90 mm or less and the stress within its allowable.
  - Mass report and every mass-dependent sum rerun; the bearings still 1.65 or more, the bolt within its 10 %.
  - Owner (2026-12-03, after CP-V3b): the bogie 6201 (1.61) and kingpin 608 (1.63) bearings also at 1.65 or more;
    how (bearing rating, spacing or size) settled in a short grill at the start of this CP.
  - All tests pass.
- Recommended model: opus-5-5 medium
- Token estimate: 120k (approximate)
- Status: done (2026-12-03)
- Model used: opus-5-5 low
- Result: the gusset was not buildable (the tyre fills the bend's inner corner); owner chose 7 mm plate. Knuckle 7 mm
  (head doubler and pad kept 6 mm, bend radius 7): upper windows smaller (top 45, x 5.5-14), lower slots closed
  (no room for a 1.5 t web), the kingpin 6H7 and 2 lock holes drilled and reamed after the bend (19.3 mm from it,
  rule 21: off the flat file), motor screws counterbored 1 mm (M3 x 8 kept), M3 x 35 for the middle-corner lock
  bolts. FEA 0.616 mm (stress 37.3 / 96.5). Bearings: kingpin 608 pair spacer 3 -> 4 mm (head shim nominal 0, ISO
  7379 8 x 20 kept): 1.76; bogie 6201 pair 1 mm apart (inner-ring spacer; the outer bearing 1 mm proud of its ring,
  bolt end and cap +1): 1.74; arm pivots 1.66; bolt neck 176.4 / 415 MPa. Robot 11,773 -> 11,933 g. All CAD checks,
  access and datums pass; parts RM 6,840.4. 583 tests pass.

### CP-V4: First-time calibration and tuning flowcharts
- Goal: each sensor and actuator has a commissioning flowchart run before it is trusted in the system.
- Acceptance criteria:
  - One flowchart each: encoder direction and counts a turn; servo centre trim and microseconds a degree; angle
    sensor zero and direction; knee pot ends and stroke; IMU bias at rest; current sensor zero; speed-loop tuning on
    one wheel (step test, then gains).
  - Each says the tools, pass limits (from `BENCH_2A_STAGES.md` where they exist), where the value is saved and how
    the firmware reads it; failures branch to a fault card.
  - Mermaid flowcharts in the repo, so they render on GitHub.
- Recommended model: sonnet-5-5 high
- Token estimate: 80k (approximate)
- Status: done (2026-12-05)
- Model used: opus-5-5 low
- Result: `E6_COMMISSIONING.md`: where every value lives (the brain's `r2cfg` block in flash, sent to the drive board
  as a Config frame), the order, 7 Mermaid flowcharts, 17 commissioning fault cards. Seven firmware gaps found
  (G1 to G7): no six-wheel command for counts a turn; no one-wheel speed step logging the drive board's own rpm and
  volts; servo scale built in; no angle sign setting or written convention; tilt "level" re-taken at every start-up
  (started on a 20 deg slope, the 30 deg tilt stop would act only at 50 deg, past the 45.5 deg tip angle); no current
  offset; `status` shows no raw per-wheel counts. Test `base_station/tests/test_e6_commissioning.py` keeps the charts,
  cards, gaps, console commands and Config fields in step. Not checked: the Mermaid rendering (no renderer here;
  check on GitHub after the next push).

### CP-V5: Operation flowcharts, as the firmware does it today
- Goal: the owner can see exactly what the existing firmware does, step by step.
- Acceptance criteria:
  - Flowcharts for power-up and self-test, the mode state machine, the drive loop (brain and drive board), faults,
    stops and watchdogs, and stuck recovery, each traced to the source file and function.
  - Every choice made for the owner is marked "?" with the value it uses today and its evidence label.
  - Gaps against D-040 listed (no e-stop input, no surface setups).
- Recommended model: opus-5-5 medium
- Token estimate: 100k (approximate)
- Status: done (2026-12-05)
- Model used: opus-5-5 low
- Result: `E6_OPERATION.md`: six Mermaid charts (power-up and self-test, mode state machine, brain scan 50 Hz, drive
  board scan 100 Hz, faults / stops / watchdogs with what clears each, stuck recovery), each traced to its source
  functions; 22 "?" steps (Q1-Q22) with today's value and label; 9 gaps (E1-E9). Found: after the e-stop's hardware
  RESET the next command moves the robot (no software latch); the brain only prints kWheelStall / kKneeFault /
  kCurrentLimit / kAngleSensor; the tilt stop fires once as it crosses 30 deg, so a new command is accepted while
  still tilted up to the 60 deg tip lock; start-up goes to Manual whatever was found; the stuck detector reads four
  virtual (side-average) wheels; steering angles are estimated, not measured. Test
  `base_station/tests/test_e6_operation.py` checks every traced function and constant exists. Mermaid rendering not
  checked here.

### CP-V6: Owner review of the "?" steps
- Goal: every marked step is kept, changed or removed by the owner.
- Acceptance criteria:
  - One question at a time with a recommendation; each answer recorded (D-040 notes or a new decision).
  - The list of firmware changes for CP-V8 written.
  - From CP-V4 (`E6_COMMISSIONING.md` section 9): keep, change or drop gaps G1 to G7, and pick the sign convention
    for the bar and bogie angles (G4).
  - From CP-V5 (`E6_OPERATION.md` sections 7 and 8): the "?" steps Q1 to Q22 and the gaps E1 to E9.
- Recommended model: opus-5-5 medium
- Token estimate: 60k (approximate)
- Status: done (2026-12-05)
- Model used: opus-5-5 low
- Result: D-045 (nine questions plus a confirmation). Kept Q2-Q8, Q10-Q12, Q14, Q16-Q18; Q19 and Q20 not asked (kept
  until reviewed); Q13 to CP-V7. Changed: start-up gate (drive board + IMU), held tilt stop with a 20 % creep, failed
  self-test blocks motion (saved), settings only in Service, stuck detector on six real wheels, `job` refused on the
  six-wheel, G1-G7 all fixed, angles by the right-hand rule. Answers marked in `E6_OPERATION.md` and
  `E6_COMMISSIONING.md`; the CP-V8 list below.

### CP-V7: Motion flowcharts and the four surface setups
- Goal: how the robot is moved on each surface is written down and selectable.
- Acceptance criteria:
  - Settings table per setup (speed limit, steering modes allowed, current limit, knee position, guards) with
    labelled starting values to be settled in the simulation.
  - Flowcharts for selecting a setup, changing setups while moving, each guard (slows, warns, stops) and the kerb
    approach; the known limit (kerb refused when already tilted over 13.7 deg) included.
  - The selector designed as one input so an automatic detector can feed it later.
  - Lasers with the knees raised meet the floor at about 0.54 m (CP-V2b, `rover2_checks.json` sensors): the
    obstacle rule takes the floor distance for the knee position, so the floor is not read as an obstacle.
  - Wheel stall time per setup (CP-V2c, Config `wheel_stall_ms`, 500 ms): the Kerb setup and the inchworm may push
    a wheel against an edge for longer; settle in the simulation that 0.5 s does not stop a good climb.
- Recommended model: opus-5-5 medium
- Token estimate: 80k (approximate)
- Status: done (2026-12-06)
- Model used: opus-5-5 low
- Result: D-046 (owner, four questions). `E6_MOTION.md`: settings table for the four setups with labelled starting
  values; one selector input (`request_setup`, phone / console / a later detector); flowcharts for selecting and
  changing setups (slower only while moving), the guards each scan (slows / warns / stops) and the kerb approach
  with the 13.7 deg gate; the floor-distance rule for the lasers (90 % of 1.33 m at drive height, 0.54 m knees up);
  stall time 500 / 800 / 500 / 1500 ms. Design detail not put to the owner: "front wheels touch" read from a current
  rise or the laser under 80 mm. Values settled in CP-V11.

### CP-V8: Firmware to the agreed logic (split into CP-V8a, V8b, V8c, owner 2026-12-06)
- Goal: the C++ firmware does what CP-V3, CP-V6 (D-045) and CP-V7 (D-046) agreed. Split in three because the list
  outgrew one checkpoint; each part has its own host tests and redraws its part of the flowchart docs.
- Status: split (see below)
- Model used: —

### CP-V8a: Safety and modes
- Goal: the stops, latches and permissives agreed in D-042 and D-045 are in the C++ logic.
- Acceptance criteria:
  - Motor power off (Status pack_mv under 5 V) stops everything and sets "reset needed", also set at power-up; motion
    only after `reset` on the console or Reset on the phone page (D-042, E1).
  - The brain answers kWheelStall and kKneeFault with a software STOP and a message (E3); kCurrentLimit, kAngleSensor
    and board pack low stay messages.
  - RP2040 hardware watchdog on the drive board (H5, E4); a failed PCA9685 write is a fault and the brain stops (H15,
    E6); a wheel whose measured speed is opposite to its command for 0.5 s is stopped (H8, E5).
  - Start-up gate: Start-up until the drive board answers and the IMU is found; no lasers = a warning on every phone
    and the obstacle stop off (D-045 2).
  - Tilt over 30 deg a held stop: a person's moves at up to 20 % only, no self-driven moves, recovery or knee moves,
    full speed again under 27 deg (D-045 3).
  - Self-test fail flag: motion refused (Service bench commands excepted) until a test passes; saved (D-045 4).
  - `ctrim`, `azero`, `bpid`, `kpot`, `kstroke` change settings only in Service (D-045 5); `job` refused on the
    six-wheel (D-045 7).
  - Host tests for each; all tests pass (firmware native, base_station); drive board and brain builds pass;
    `E6_OPERATION.md` charts 1, 2 and 5 redrawn to the new code.
- Recommended model: sonnet-5-5 high
- Token estimate: 130k (approximate)
- Status: done (2026-12-06)
- Model used: opus-5-5
- Result: new `rover_safety.h` (ResetLatch, stop faults, start gate, TiltHold, `motion_refused()`), wired into
  `SalboticsRobot.cpp` for the six-wheel only; console `reset` and a phone Reset button. Drive board: kOutputFault
  (bit 2, was kKneeHome) for a failed PCA9685 write or a watchdog restart, kWheelReversed (bit 5, was
  kKneeEstimated), RP2040 watchdog 100 ms. `E6_OPERATION.md` charts 1, 2, 4 and 5 redrawn; Q1/Q9/Q21/Q22 and
  E1/E3-E8 marked done; manual 2.3 and its fault cards, `E6_IO_LIST`, `E6_COMMISSIONING` note updated. 216 firmware
  host tests and 431 base-station tests pass; brain and drive board build. Choices made for the owner, to confirm:
  reversed = over 2 rpm against the command (Assumption, as the stall); the output fault clears on the brain's STOP
  (all wheels 0, knees hold, good write); Service may be entered from Start-up (bench before the gate) and returns
  there; a student sketch or `go` is stopped while an interlock holds; a cancelled or link-lost self-test leaves the
  flag as it was; the phone page budget raised from 20 000 to 20 500 bytes for the Reset button.

### CP-V8b: Surface setups, guards and the stuck detector
- Goal: the D-046 setups and the D-045 stuck detector change are in the C++ logic.
- Acceptance criteria:
  - The setups table as one data table; `request_setup(source, setup)` with its gates (power-up Flat, slower only
    while moving, Kerb only when stopped, corners straight and tilt 13.7 deg or less); console `setup <name>` and four
    phone buttons; the active setup on every phone.
  - Per-scan guards: speed cap, Flat tilt warn and cap, no spin in Slope (tightest arc instead), corners locked in
    Kerb, obstacle stop off in Kerb with the 300 mm warning, the 13.7 deg forward gate before the front wheels touch.
  - The laser floor-distance rule (90 % of the floor distance, linear in knee position) in the obstacle check.
  - The setup's stall time sent in Config `wheel_stall_ms`; the inchworm uses Kerb's.
  - Stuck detector on the six measured wheels and the drive board's applied volts (D-045 6).
  - Host tests for each; all tests pass; builds pass; `E6_OPERATION.md` charts 3 and 6 and `E6_MOTION.md` checked
    against the code.
- Recommended model: sonnet-5-5 high
- Token estimate: 140k (approximate)
- Status: done (2026-12-06)
- Model used: opus-5-5
- Result: new `rover_setups.h` (the four-row table, `Selector`, `speed_limit()`, `speed_cap_factor()`, `floor_m()` /
  `floor_mask()`, `KerbGate`, `Edge`, `config_for()`); `rover2.h` `Steering` (spin / arcs / straight) in
  `Rover2::step()`; `rover_stuck.h` reads any number of wheels and a given twist; console `setup [name]`, four phone
  buttons, `set` in the telemetry and the status line. Wired into `SalboticsRobot.cpp` for the six-wheel only.
  `E6_OPERATION.md` charts 3 and 6 redrawn (Q13, Q15, E2 marked done); `E6_MOTION.md` checked and made precise;
  manual 2.3a, test table and fault cards. 227 firmware host tests (11 new) and 431 base-station tests pass; brain
  and drive board build. Choices made for the owner, to confirm: corners straight = within 2 deg (Design); front
  wheels touching = middle front laser under 80 mm or a front wheel over 1.5 A (Assumption); the kerb gate arms again
  after backing up, leaving Kerb or 1 s standing still (Design); Kerb with the tilt not yet known is refused; the floor
  line is carried on below drive height; the speed cap scales both sides by the faster one; the Slope arc runs no
  faster than the faster side asked; the setup does not move the knees; the current limit is sent per setup (3 A in
  all). Found, not changed: the drive board's stall trip (500 ms in Flat) and the brain's STOP on it come before the
  stuck detector's 1 s "stalled", so on Explorer 6 that sign will rarely start a recovery (settle in CP-V11).

### CP-V8c: Commissioning commands (G1-G7)
- Goal: every step in `E6_COMMISSIONING.md` can be run with the firmware as drawn.
- Acceptance criteria:
  - G1 six-wheel `cal` sets `counts_per_rev`; G2 `bstep <wheel> <rpm> [ms]` with a 100 Hz CSV of the drive board's
    rpm and applied volts; G3 `cscale` per corner in Config; G4 per-angle sign bits in Config, right-hand rule
    (D-045 9); G5 `level` saved on a flat floor and checked at start-up; G6 `izero` offset in Config; G7 the six raw
    wheel counts in `status`, `zero` takes their offset.
  - The Config frame grows once for G3, G4 and G6 (length and both ends updated together, old saved blocks rejected
    cleanly with a message).
  - Host tests for each; all tests pass; builds pass; `E6_COMMISSIONING.md` GAP boxes removed and its charts redrawn;
    bench sheets updated where a command changed.
- Recommended model: sonnet-5-5 high
- Token estimate: 110k (approximate)
- Status: done (2026-12-06)
- Model used: opus-5-5
- Result: new `rover_commission.h` (`cpr_from_turns`, `WheelZero`, `BoardStep` + 100 Hz CSV with the applied volts
  rebuilt from the board's model current, `scale_x100`, `izero_offset`, `LevelTaker`, `saved_block_fits`). Config
  34 -> 46 bytes: `servo_us_per_deg_x100[4]` (0 = built-in), `angle_reversed` bits, `pack_ma_offset`; the drive
  board applies all three. Console `bstep`, `cscale`, `asign`, `level`, `izero`; `cal` takes the six-wheel codes
  (rl ml fl rr mr fr); `status` prints the six counts since `zero`. `TiltGuard::set_level()`; the saved level
  (`r2level`) is used from power-up and checked against the first 0.5 s at rest. `E6_COMMISSIONING.md` GAP boxes
  removed, charts 2, 3, 4, 5, 7, 8 redrawn, section 0 table and cards C5/C9/C12/C16 updated; bench S2.2, S2.3,
  S3.3, S5.4 updated; manual 2.3 and fault cards; `E6_IO_LIST` regenerated; E9 marked done. 238 firmware host tests
  (10 new) and 431 base-station tests pass; brain and drive board build. Choices made for the owner, to confirm:
  counts window 1000-20000 a turn; `bstep` up to 250 rpm, 0.1-10 s, optional start speed held 1 s, service only
  (allowed with a failed self-test, as `test` and `motor`); `cscale` 8-14 us/deg; `asign` takes normal/reversed
  (not a toggle); `izero` refuses over 0.2 A and needs the wheels still and the knees on hold; `level` is saved in
  the brain only (not Config: the board does not use it); the start-up check warns over 5 deg off the saved level
  and does not block; an old saved block is not migrated (defaults, with a message).

### CP-V9: One robot description to MuJoCo and Gazebo models
- Goal: both simulators get the same robot from the CAD data.
- Acceptance criteria:
  - A script reads the CAD data (masses, centres of mass, inertias, pivots, joint limits, wheel size) and writes a
    MuJoCo model and a Gazebo/URDF model: rocker-bogie with the balance bar, 4 steered corners, 2 knees, 6 wheels.
  - A test checks both models agree with each other and with the CAD (total mass read from the CAD, 11.93 kg since
    CP-V3c; this line said 11.69 kg, the CP-H8 figure; owner grill 2026-12-06), wheel positions.
- Recommended model: opus-5-5 high
- Token estimate: 120k (approximate)
- Status: done (2026-12-06)
- Model used: opus-5-5
- Owner (grill, 2026-12-06): mass from the CAD, not typed in; exact link masses, centres and inertias from a FreeCAD
  step; knees as hinges with a speed-limited position servo; the differential as a coupling (MuJoCo equality, URDF
  mimic); simple shapes for contact and drawing; the 597 g not drawn on the body.
- Result: `cad/rover/e6_links.py` (FreeCAD) writes `cad/rover/out/rover2_links.json`: 17 links whose masses add to the
  CAD's 11,933.3 g exactly (dowels included), inertias from the solids, joints and limits from the CAD (rocker
  +/-20, knee -21.8 to +23.6, bogie -55 to +38, steering +/-60 deg), IMU and laser frames. `sim/e6_model.py` writes
  `sim/explorer6/explorer6.xml` + `scene.xml` (MuJoCo: velocity wheels 1.40 N.m, position servos 1.08 N.m, knee
  integrated-velocity servos 9.4 N.m at the 6.25 s stroke, bogie damping 1.084 N.m.s/rad, IMU and rangefinder
  sensors) and `explorer6.urdf` (mimic right rocker, sensor frames). `test_e6_model.py` (9 tests): both models weigh
  the CAD total, agree body by body (mass, inertia, position), wheels at the CAD axles, limits as the CAD, rockers
  coupled; settled on the floor only the six tyres touch, 117.1 N = the weight, each wheel within 5 % of the
  `rover2_contact.py` flat 19.5 N (19.1-20.0, Simulated). 441 base-station tests pass. Choices made for the owner, to
  confirm: one box per CAD part of 20 g or more for contact (a box round a whole arm would hang 40 mm low between
  the bogie wheels); friction 1.0 (Assumption, CP-V10 varies it); no motor or gearbox inertia yet (CP-V11 motor
  model); the PCB STEP files the CAD reads are regenerated with kicad-cli (not committed).

### CP-V10: MuJoCo engineering checks
- Goal: the moving robot is checked against the paper sums.
- Acceptance criteria:
  - Scenarios: standing on the CP-R2 terrains (against `rover2_contact.py`), kerb climb at speed, drop off the kerb
    (peak wheel loads against the 3 g rule), the 20 deg slope start and stop, whether the 38 deg bogie stop is hit,
    e-stop power cut in each setup (do the wheels and knees hold).
  - From CP-V3 (`E6_SAFETY.md` section 2): coast distance from 0.50 m/s on flat ground and down the Slope setup's
    steepest slope, roll from rest there, the heading change with limp corners; the targets for bench S8.12.
  - Timestep halving check on each result; every result labelled Simulated, with its assumptions listed.
- Recommended model: sonnet-5-5 high
- Token estimate: 100k (approximate)
- Status: done (2026-12-06)
- Model used: opus-5-5
- Owner (grill, 2026-12-06): coast drag from the no-load current plus 2 % rolling, swept x0.5 / x2; simulate today's
  coast and a proposed dynamic brake (0 and 1 ohm), no hardware change; wheels as the firmware's DC motor model + 3 A
  limit + speed loop; kerb at 0.15 and 0.50 m/s, grip 0.8 and one climb at 0.5; e-stop in each setup, straight and
  tightest arc, steering limp 0.05 N.m, knees held.
- Result: `sim/e6_checks.py` -> `sim/out/e6_checks.json`, `product/rover/E6_SIM_CHECKS.md` (all Simulated, every run at
  2 ms and 1 ms, all agree; outcome-sensitive coasts listed). Standing loads within 16 % of a share of
  `rover2_contact.py`; kerb climb at grip 0.8 in 6.2 s (stall 808 ms < 1500), fails at grip 0.5; bogie widest
  -25.6/+26.3 deg (38 deg stop not hit); slope start/stop powered: 67 mm stop, holds. Bench S8.11 (133 N) and S8.12
  (411 mm in 1 s from rest, 206-617 mm; start speed 0.25 m/s, catch rope) filled in; E6_SAFETY section 2 updated.
  Base-station tests 452 pass.
- **Open for the owner (new D-numbers):** (1) H10: the coasting robot runs away down 20 deg after an e-stop (from rest
  411 mm in 1 s, over 2 m/s by 3 m); a dynamic brake only slows it to about 0.1 m/s, so a parking brake, a brake
  relay, or a Slope-setup rule is needed. (2) Driving off a 150 mm kerb peaks at 9.6-22.6 x the static wheel load
  against D-033's 3 g: decide how Kerb descends (slower, knees, backwards, or a structure rule for drops). (3) Knee
  L16 must hold 133 N unpowered (S8.11).
- Choices made for the owner, to confirm: motor rotor 2.5e-6 kg.m2 (Assumption, not published: it doubles the
  coasting mass, 17 kg seen at the wheels); speed loop 2 V per rad/s + 10 V per rad (stand-in until CP-V11); MuJoCo
  elliptic friction cone, impratio 10; load peaks averaged over 10 ms; tyre spring 20 N/mm for the second drop run.

### CP-V11a: Real firmware in MuJoCo, the bridge (software-in-the-loop)
- Goal: the actual brain firmware (SalboticsRobot.cpp) and drive board logic (drive::Board) drive the simulated robot.
- Owner (grill, 2026-12-06): the whole SalboticsRobot.cpp, not only its headers; CP-V11 split in two (V11a bridge,
  V11b tests); one DLL built with zig c++ and called through ctypes; hardware model: brain 20 ms, board 10 ms, physics
  1 ms, MDD3A duty x pack volts into the CP-V10 DC motor (duty 0 = brake), encoders 4480 counts a turn, AS5600 and
  knee pots as raw counts, servo pulse to angle by the firmware's scale, knees 8 mm/s, 3S pack 11.1 V, INA219 from
  the sim, e-stop = pack 0 V, MPU-6050 and VL53L0X from MuJoCo; no sensor noise yet.
- Acceptance criteria:
  - The real SalboticsRobot.cpp and drive::Board build into the DLL with no firmware source edits (an unavoidable
    edit is flagged to the owner first).
  - After start-up nothing moves until `reset`.
  - A console drive command moves the simulated robot straight at the commanded speed, within 10 %.
  - STOP brakes it to rest.
  - E-stop (pack 0 V): wheels coast, the brain reports motor power off, nothing moves until RESET and `reset`.
  - Link loss: frames to the board dropped -> the board brakes within its 100 ms watchdog; frames from the board
    dropped -> the brain stops everything.
- Recommended model: opus-5-5 high
- Token estimate: 130k (approximate)
- Status: done (2026-12-06)
- Model used: opus-5-5
- Result: `sim/sil/` (build.py, sil_hw.cpp, stubs/, sil.py, README.md): the unchanged SalboticsRobot.cpp and
  drive::Board in one zig-built DLL (10 s), run through ctypes against MuJoCo; `test_e6_sil.py` (7 tests, about 3 s):
  start-up finds the simulated IMU, 3 lasers and the board; `vel` refused before `reset`; `vel 0.3 0` gives 0.30 m/s
  straight; STOP 0.15 s / 22 mm; e-stop coasts 88 mm (as CP-V10), needs RESET and `reset`; brain->board cut: board
  brakes in 109 ms; board->brain cut: brain stops, rest in 0.41 s. Base-station tests 459 pass (Simulated).
- **Open for the owner:** (1) after a brain->board link loss the robot drives off again by itself when frames return
  (kLinkLost is not a brain stop fault; no STOP latch, unlike the e-stop, D-042); (2) with the board->brain link
  down, each refreshed `vel` is accepted then cancelled next scan (a 0.037 duty kick, a STOP line every 200 ms);
  (3) every start-up prints a false "drive board lost our frames"; (4) the brain's chassis line shows the kit's
  3080 counts a turn (the board uses 4480). Firmware unchanged here: the fixes need owner decisions.

### CP-V11b: Real firmware in MuJoCo, the tests
- Goal: the firmware's loops, setups and guards checked on the simulated robot.
- Acceptance criteria:
  - Speed-loop gains tuned on the simulated wheel and compared with the CP-V4 bench step test (`bstep`).
  - The four surface setups and the guards exercised (setup gates, speed caps, tilt hold, stuck detector, stall
    trips); the E6_MOTION section 6 values settled.
- Recommended model: opus-5-5 high
- Token estimate: 130k (approximate)
- Status: done (2026-12-06). Owner grill: the commissioning chart through the real `bpid`/`bstep` on a wheel held
  off the ground plus a kp x ki sweep, rechecked on the ground; settled values written into the firmware data
  (drive_core.h gains, rover_setups.h), labelled Simulated; Slope speed from the powered stop (H10 stays open); MPU-6050
  and INA219 noise with a fixed seed; the four V11a link fixes split off to CP-V11c. `sim/sil/e6_sil_checks.py`
  (`sim/out/e6_sil_checks.json`, `product/rover/E6_SIL_CHECKS.md`); sil.py gained the bench stand, noise, the Status
  read, a world tilt, an IMU tilt and the lasers as 25 deg cones. Results: built-in gains 0.05/0.5 -> 0.2/2.0 (the old
  ones sat on the edge of the passing region); every guard works; Flat warn 10 -> 12 deg (a hard stop reads 10 deg);
  floor rule 1.33/0.54 -> 1.07/1.57 m (CP-V2b had knees up and down swapped); kerb touch 1.5 -> 2.5 A (1.5 A fired on
  every start, disarming the 13.7 deg gate); kerb warning 300 -> 450 mm (the laser reads a 150 mm kerb's top at
  0.35-0.45 m); Slope 0.25 m/s, stall 1500/800 ms confirmed; Rough speed not settleable (the bump load is set by the
  contact). Findings F1-F7 in E6_SIL_CHECKS.md section 4. 238 firmware host tests and the Python tests pass.
- Model used: opus-5-5 high

### CP-V11c: Link and guard logic fixes found by the simulator
- Goal: the safety logic faults CP-V11a and CP-V11b found are fixed and rechecked through the SIL.
- Acceptance criteria:
  - V11a 1: brain-to-board link loss latches a STOP (old `vel` dropped); motion needs a fresh command once the link is
    back, no `reset` (owner grill 2026-12-06).
  - V11a 2: `vel` refused while the drive board is not answering (no 0.4 V kick, no STOP line every 200 ms).
  - V11b F1: the obstacle stop's gap counts the 145 mm the tyres sit ahead of the lasers; forward held does not
    inch the robot into a wall.
  - V11b F2: the stuck test's laser sign does not stop a good kerb approach (Kerb setup).
  - V11b F3: parked on a slope the robot holds still (no creep; setup changes allowed at rest).
  - Each fix has a host test and a SIL test.
- Recommended model: opus-5-5 high
- Token estimate: 150k (approximate)
- Status: done (2026-12-07). Owner grill: setback per chassis (six-wheel 145 mm, Calculated; kit 0); laser stuck
  sign off in Kerb only; board position hold at a zero target (P on counts, 0.05 V a count, 2-count deadband, Design),
  after `reset` only (D-042 kept); cosmetic V11a 3 / V11a 4 / F5 split to CP-V11d. Found while testing F2: a held
  forward into a wall too high to climb lifts the front wheels up the face (no stall), and D-045's 20 % creep let it
  climb past 42 deg; owner grill Q5: the creep now goes only the way off the tilt when it is mostly pitch
  (`safety::tilt_creep`, `TiltGuard::nose_up`). Results (Simulated): forward held ends 121 mm from a wall at the tyre
  (was 0); kerb climb 6.1 s with no false stop; parked on 20 deg drifts 0.9 mm in 5 s at 0.97 A; powered stop down
  20 deg from 0.25 m/s 23 mm (was 55); wall in Kerb ends in the tilt hold at 32.6 deg peak; after a link loss the robot
  stays stopped until a fresh command. 241 firmware host tests, 472 Python tests.
- Model used: opus-5-5 high

### CP-V11d: Small firmware text fixes found by the simulator
- Goal: the start-up and bench messages say what is true.
- Acceptance criteria:
  - V11a 3: the drive board raises kLinkLost only after its first Drive frame (no false "lost our frames" at
    start-up); its outputs stay safe until then as now.
  - V11a 4: the six-wheel start-up line shows the board's counts a turn (4480), not the kit's 3080.
  - V11b F5: `bstep`'s time column advances by 10 ms a row.
  - Host tests; the SIL start-up log checked.
- Recommended model: sonnet-5-5 medium
- Token estimate: 40k (approximate)
- Status: done (2026-12-07). The board raises kLinkLost only once a Drive frame has arrived (outputs stay at duty 0
  and no servo pulse until then, as before); the six-wheel setup line prints the board's 4480 counts a turn; `bstep`
  rows are numbered 0, 10, 20 ms from the row count (`BoardStep::next_row_ms`). SIL start-up log checked: no "lost our
  frames", "4480 counts". 242 firmware host tests; 2 new SIL tests.
- Model used: opus-5-5 medium

### CP-V12: Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic on D:
- Goal: the ROS 2 tools run on this PC, stored on D:.
- Acceptance criteria:
  - New WSL Ubuntu 24.04 stored under `D:\WSL\` (nothing on C:); the existing Ubuntu 22.04 untouched.
  - `ros2` and `gz sim` run; the Gazebo window's speed checked (GPU or software drawing) and noted.
  - Download sizes stated before downloading (owner approved downloads on D:, 2026-12-02).
- Recommended model: sonnet-5-5 medium
- Token estimate: 50k (approximate)
- Status: done (2026-12-07). `Ubuntu-24.04-D` at `D:\WSL\Ubuntu-24.04` (8.4 GB); owner grill: desktop + ros_gz
  (1.04 GB download); Ubuntu 22.04 untouched. talker/listener pass; `gz sim` 8.15 real-time factor 1.00 headless and
  with the window. The window draws on the Iris Xe through D3D12 only with `GALLIUM_DRIVER=d3d12` (now set in
  `/etc/environment`; the default was llvmpipe, on the CPU). Frame rate to be judged by eye in CP-V13. ROS2.md
  section 2c. Owner: make the Linux user on the first `wsl -d Ubuntu-24.04-D`.
- Model used: opus-5-5 medium

### CP-V13: Explorer 6 in Gazebo, driven from ROS 2
- Goal: the owner drives the simulated Explorer 6 from ROS 2.
- Acceptance criteria:
  - The CP-V9 model spawned in Gazebo; `/cmd_vel` turned into wheel speeds and corner angles; `/odom`, IMU and the
    laser ranges published with the real robot bridge's topic names and types.
  - Keyboard teleop drives it; a launch file starts everything.
- Recommended model: sonnet-5-5 high
- Token estimate: 120k (approximate)
- Status: done (2026-12-07, two runs; about 400k tokens over two runs, approximate).
- Owner grill 2026-12-07: C++ node with the firmware's rover2.h (kinematics, SteerTracker, measured_twist); /odom
  from the wheels + `/odom/ground_truth`; lasers as 25 deg cones (7 x 7 rays, nearest); knees held at pot 500 + a
  `/knees` topic (0-1000); topics as the robot bridge, no /battery_state; the bar: DART + a spring-bar plugin (after
  Bullet Featherstone could not steer and no engine takes a closed loop).
- Result: `sim/e6_model.py` writes `sim/explorer6/explorer6_gz.urdf`; package `ros2/salbotics_explorer_sim`
  (e6_sim_node.cpp, differential_bar.cpp, worlds/flat.sdf, config/bridge.yaml, launch/sim.launch.py,
  scripts/drive_check.py); tests `base_station/tests/test_e6_gazebo.py`; ROS2.md sections 2c-2d. drive_check.py
  (Simulated, two runs): forward 1 m odom error 25-29 mm, laser within 1 mm of the true gap, spin 0.48-0.49 and arc
  0.45 rad/s for 0.5, knees up in 3.2 s, bar sum 0.04 deg. Fixes found on the way: velocity-mode controllers
  (torque mode chattered on DART's light wheels), bar damping 2 (20 jammed the knees), the brain's soft start in the
  node (wheels slipped 2 cm per start), the box 1.6 m out (the tyres touched it at 1.5), ROS over shared memory
  (`FASTDDS_BUILTIN_TRANSPORTS=SHM`: WSL mirrored networking + firewall blocks DDS's UDP), `pkill -9` for gz.
  Owner: teleop by hand with the Gazebo window (not tried here; drive_check sends the same /cmd_vel); /odom reads
  about 2.5 % long (wheel contact sink, Simulated).
- Model used: opus-5-5

### CP-V14: Gazebo surface worlds
- Goal: the four surface setups can be tried in Gazebo.
- Acceptance criteria:
  - Flat, gravel, slope and kerb worlds; a setup selector topic; the CP-V7 guards react in the simulation.
- Recommended model: sonnet-5-5 high
- Token estimate: 80k (approximate)
- Status: done (2026-12-08). Four worlds (sim/e6_worlds.py), /setup and /robot/note, the node calls the firmware's
  setups and guards in the brain's order, a wheel current plugin; guard_check.py: 9 of 9 cases pass. Findings F1-F2 fixed
  (laser cone, IMU filter); F5 fixed after an owner grill (knees-0 floor line 0.45 m, 0.15 m/s with the knees under
  400, Flat warning off meanwhile; firmware rover_setups.h); F3 kerb climb fails in Gazebo and F4 ramp foot reads
  as a kerb touch: open for the owner (ROS2.md section 2e).
- Model used: opus-5-5 (about 420k tokens, approximate)

### CP-V15: Close-out (D-040)
- Goal: the repo agrees with the simulation work and the owner has something to show.
- Acceptance criteria:
  - Simulation results compared with the paper sums and labelled Simulated; status page current; all tests pass.
  - An R&D Log draft for the owner's approval (nothing published without it); memory updated.
- Recommended model: sonnet-5-5 medium
- Token estimate: 50k (approximate)
- Status: done (2026-12-08). Owner grill: a new summary page and a local draft branch on the website.
  `E6_SIM_SUMMARY.md`: 19 quantities, paper against MuJoCo / SIL / Gazebo, 5 open owner items (H10, kerb drop, F3,
  F4, F5b); STAGE2_STATUS simulation section; 489 Python + 243 firmware tests pass, ESP32 builds. R&D Log draft:
  website branch `draft/rnd-log-explorer6-simulation` (06f81e0), local only, awaiting owner approval.
- Model used: opus-5-5 (about 90k tokens, approximate)

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-V1 | Record D-040 and this plan | haiku-5-5 | 25k |
| CP-V2 | I/O list | sonnet-5-5 high | 80k |
| CP-V2a | Drive board rev 2 schematic and cable cores (D-041) | sonnet-5-5 high | 80k |
| CP-V2b | Home switch out, IMU and laser mounts in the CAD | opus-5-5 medium | 100k |
| CP-V2c | Knee firmware, stall check, I/O list close-out | sonnet-5-5 high | 100k |
| CP-V3 | Safety: hazards, safe states, e-stop | opus-5-5 medium | 70k |
| CP-V3a | E-stop, RESET and relays in the CAD and harness | opus-5-5 medium | 90k |
| CP-V3b | Bogie bolt bar and pivot bearing rating | sonnet-5-5 medium | 40k |
| CP-V3c | Knuckle gusset | opus-5-5 medium | 120k |
| CP-V4 | Calibration and tuning flowcharts | sonnet-5-5 high | 80k |
| CP-V5 | Operation flowcharts as today | opus-5-5 medium | 100k |
| CP-V6 | Owner review of the "?" steps | opus-5-5 medium | 60k |
| CP-V7 | Motion flowcharts and surface setups | opus-5-5 medium | 80k |
| CP-V8a | Safety and modes | sonnet-5-5 high | 130k |
| CP-V8b | Surface setups, guards, stuck detector | sonnet-5-5 high | 140k |
| CP-V8c | Commissioning commands (G1-G7) | sonnet-5-5 high | 110k |
| CP-V9 | One robot description to both models | opus-5-5 high | 120k |
| CP-V10 | MuJoCo engineering checks | sonnet-5-5 high | 100k |
| CP-V11 | Real firmware in MuJoCo | opus-5-5 high | 140k |
| CP-V12 | Ubuntu 24.04, Jazzy, Harmonic on D: | sonnet-5-5 medium | 50k |
| CP-V13 | Explorer 6 in Gazebo from ROS 2 | sonnet-5-5 high | 120k |
| CP-V14 | Gazebo surface worlds | sonnet-5-5 high | 80k |
| CP-V15 | Close-out (D-040) | sonnet-5-5 medium | 50k |
| | **Total** | | **about 1.7M** |

## Explorer 6 v1.1: safer around people (CP-N1..N10)

**Status: approved by the owner, 2026-12-27 (D-048), one CP per run.** Same frame, motors and wheels as v1.0
([E6_TECHNICAL_REPORT.md](E6_TECHNICAL_REPORT.md)). Hardware stays on hold (D-040): nothing is bought.

Agreed with the owner, 2026-12-27 (D-048):

1. **Low things:** Flat stops for them; Rough, Slope and Kerb only warn.
2. **Floor edges:** stop in every setup, only reversing away allowed; the check pauses while the nose is well up on a climb.
3. **Reverse:** same protection as the front, 0.25 m/s at most.
4. **Sensor:** ST VL53L5CX grid sensor (8 x 8 zones, 45 x 45 deg, Supplier-published), two at the front and two at the back
   (the rear count is the owner's choice after CP-N2). The three VL53L0X lasers stay for walls.
5. **Failed, covered or missing grid sensor:** STOP; after `reset`, 0.15 m/s at most in the direction it covers.
6. **Scope:** the sensors, a brake fit study, a rated battery holder and charger, and four text corrections. Not in v1.1:
   the drive board layout, bumpers and the dead-motor check.

Pass limits, set before any run (approved by the owner with this plan, 2026-12-27; all to be Simulated):

| Case | Pass |
|---|---|
| Flat at 0.50 m/s, a 50 and a 100 mm block anywhere across the tyres' width | stops with at least 50 mm left at the tyre |
| Any setup at its top speed, a floor edge ahead | stops with at least 50 mm left at the tyre |
| Reverse at 0.25 m/s: wall, 50 mm block, edge | stops with at least 50 mm left |
| Level floor, 10 minutes of driving in total, with sensor noise | no false stop |
| Ramps up to 20 deg, up, over the top and down, in Slope | no false stop. If the ramp top cannot pass, stop and ask the owner; do not loosen the edge rule |
| 150 mm kerb climb in Kerb | still climbs; then stops before the far edge |
| A sensor dead, frozen or covered | STOP within 0.5 s, then the 0.15 m/s limit |

Not provable in a simulator: dark, shiny and sunlit floors. They need the real sensor.

### CP-N1: Decision, limits and text corrections
- Goal: the agreed rules and pass limits are on record before any code.
- Acceptance criteria:
  - Decision entry with alternatives, trade-off and what would reopen it.
  - The four corrections in section 12 of the technical report are made and marked done; document tests pass.
- Recommended model: sonnet-5-6 medium
- Token estimate: 60k (approximate)
- Status: done (2026-12-27): D-048 recorded; the four corrections made and the knuckle stress rerun with no change; two drift tests added.
- Model used: opus-5-6 low

### CP-N2: Grid sensor in the simulator
- Goal: the simulated robot has the grid sensors, with noise.
- Acceptance criteria:
  - 64 zones a sensor, set angle and place, range and noise labelled; the robot's own wheels and arms can block the view.
  - Checked against hand sums on a level floor, a block and an edge; the best tilt chosen from a sweep and recorded.
- Recommended model: opus-5-6 medium
- Token estimate: 150k (approximate)
- Status: done (2026-12-27): [E6_GRID_SENSOR.md](E6_GRID_SENSOR.md). Tilt 27.5 deg front, 35 deg rear. One rear sensor misses
  a 50 mm block in front of a tyre, two see it: the owner chose two (D-048 update).
  For CP-N5: a floor edge allows about 0.41 m/s in a room, 0.15 m/s in daylight.
- Model used: opus-5-6 low

### CP-N3: Floor logic
- Goal: from 64 distances, decide floor, low thing or edge.
- Acceptance criteria:
  - A header in `rover_core` with no hardware calls, using the knee height and tilt; host tests for level, block, edge, ramp,
    nose up, bad and frozen readings.
- Recommended model: opus-5-6 high
- Token estimate: 200k (approximate)
- Status: done (2026-12-27): [E6_FLOOR_LOGIC.md](E6_FLOOR_LOGIC.md). No ramp is ever called an edge. Far off, a ramp top and a drop look the
  same, so there is a fourth answer, "unsure"; an edge is sure at about 90 mm in a room and too late in daylight on a dark floor.
  Open for the owner before CP-N4: what the robot does while unsure outside Flat.
- Model used: opus-5-6 low

### CP-N4: Stops, setups and reverse in the firmware
- Goal: the robot acts on the floor logic by the agreed rules.
- Acceptance criteria:
  - Rules 1, 2, 3 and 5 for every way of driving (`vel`, `rc`, `go`, `drive`); messages name the sensor; existing tests pass.
  - The new code can only add stops and limits.
- Recommended model: opus-5-6 high
- Token estimate: 200k (approximate)
- Status: done (2026-12-27). `rover_lookout.h` acts at the one place where every way of driving becomes wheel
  speeds; off until `grid on`. **The owner kept the "unsure" and daylight rules on 2026-12-28 (D-048):** outside Flat, in a room 0.05 m/s and stop only at a
  sure edge; in daylight stop at once, and never faster than 0.10 m/s forwards.
- Model used: opus-5-6 low

### CP-N5: Proof runs
- Goal: every pass limit above is run on the simulated robot.
- Acceptance criteria:
  - All cases with sensor noise and several seeds; failures kept and reported; a results page and tests that keep them true.
- Recommended model: opus-5-6 medium
- Token estimate: 200k (approximate)
- Status: done (2026-12-27): [E6_LOOKOUT_CHECKS.md](E6_LOOKOUT_CHECKS.md). Every pass limit holds in a room, none was changed; the
  thinnest margin is about 60 mm where 50 is asked. The sensors had to move: front 20 mm out, 27 deg sideways, 30 deg down; rear 25 deg. Daylight on a dark floor stays a limit.
- Model used: opus-5-6 low

### CP-N6: CAD, cables and parts list
- Goal: the sensors have a real place on the robot.
- Acceptance criteria:
  - Two front and two rear mounts clear of the e-stop, RESET, switches and arms; the view is clear in every pose.
  - Cables, I/O list, brain plug J14 and address plan (0x29 clash) written; mass, cost and stress margins updated.
- Recommended model: opus-5-6 high
- Token estimate: 300k (approximate)
- Status: done (2026-12-27). Printed brackets outside both end walls, a hub (TCA9548A, 0x71) on the floor, 6 cables, joints J35 to J37, 4 I/O
  rows, 4 parts list lines. All 22 CAD checks pass. The view is clear at every knee, bogie and steering end **with the arms level**; with
  an arm near its 20 deg stop the rear arm enters one column of the rear sensor beside it (reported, not hidden; driven over 50 mm
  stones without a false stop). The front-right laser moves to 0x2C. The brain board's fuse F4 must grow to 1.85 A. Stress was not run
  again; the weight changes by 0.4 % ([E6_GRID_SENSOR.md](E6_GRID_SENSOR.md)).
- Model used: opus-5-6 low

### CP-N7: Real sensor driver
- Goal: the ESP32-S3 firmware can start and read four VL53L5CX sensors.
- Acceptance criteria:
  - A driver with an allowed licence, recorded in `references/THIRD_PARTY.md` (download asked for first); bus time and memory
    calculated; the ESP32 build succeeds; a bench check added. Not tried on hardware.
- Recommended model: opus-5-6 medium
- Token estimate: 200k (approximate)
- Status: done (2026-12-27), not tried on a real sensor. ST's driver 1.2.3 (BSD-3-Clause) starts the sensors, with three endless waits
  removed; `rover_grid.h` reads them in short pieces. Bus 48 %, about 100 kB flash, 4 kB RAM. The delay of the bus went into the
  simulator and all of CP-N5's drives were made again: every limit holds. Bench checks S5.10 to S5.13 added. `E6_GRID_SENSOR.md`, "The driver".
- Model used: opus-5-6 low

### CP-N8: Brake fit study (H10)
- Goal: know whether a spring-applied brake fits without changing the arms.
- Acceptance criteria:
  - Torque with a stated margin, room behind the motor, mass, release current and price for real parts; a clear yes or no.
- Recommended model: opus-5-6 high
- Token estimate: 120k (approximate)
- Status: done (2026-12-27): [E6_BRAKE_STUDY.md](E6_BRAKE_STUDY.md). **No for v1.1:** nothing to grip on the motor's 2 mm shaft, and
  10.9 mm of room where 20.5 mm is needed. A v2 item, chosen with the motor. No price was found.
- Model used: opus-5-6 low

### CP-N9: Battery holder and charger (C4)
- Goal: every battery part is rated for the current it can see.
- Acceptance criteria:
  - A holder or ready-made pack rated for 9 A a cell with margin and protection, and a balance charger; parts list updated.
- Recommended model: sonnet-5-6 medium
- Token estimate: 80k (approximate)
- Status: done (2026-12-27): [E6_BATTERY.md](E6_BATTERY.md). The old cells are not suitable (about 2.5 A recommended, 9 A possible). A
  made-up 3S2P pack with a 30 A protection board, and a balance charger, are in the parts list. The owner still has to agree.
- Model used: opus-5-6 low

### CP-N10: Close-out
- Goal: v1.1 is described correctly everywhere.
- Acceptance criteria:
  - Safety file, gap report, teaching rules (students then start in Flat at a lower speed) and technical report updated; the full
    test suite passes.
- Recommended model: sonnet-5-6 medium
- Token estimate: 120k (approximate)
- Status: done (2026-12-27). Safety file (new hazards H18 and H19), gap report, teaching rules, technical report and the
  pages that quote the mass (now 11.98 kg). Firmware page and I/O list after CP-N7.
- Model used: opus-5-6 low

| CP | Task | Recommended model | Token estimate (approximate) |
|---|---|---|---|
| CP-N1 | Decision, limits, corrections | sonnet-5-6 medium | 60k |
| CP-N2 | Grid sensor in the simulator | opus-5-6 medium | 150k |
| CP-N3 | Floor logic | opus-5-6 high | 200k |
| CP-N4 | Stops, setups and reverse | opus-5-6 high | 200k |
| CP-N5 | Proof runs | opus-5-6 medium | 200k |
| CP-N6 | CAD, cables, parts list | opus-5-6 high | 300k |
| CP-N7 | Real sensor driver | opus-5-6 medium | 200k |
| CP-N8 | Brake fit study | opus-5-6 high | 120k |
| CP-N9 | Battery holder and charger | sonnet-5-6 medium | 80k |
| CP-N10 | Close-out | sonnet-5-6 medium | 120k |
| | **Total** | | **about 1.63M** |

## Explorer 6 map pack: an optional lidar module (CP-L1..L10)

**Status: approved by the owner, 2026-12-28 (D-049), one CP per run.** Hardware stays on hold (D-040): nothing is bought.

Agreed with the owner, 2026-12-28:

1. **First the simulator:** a live map while a person drives; save and load a map; the robot finds its place on it. It does not drive itself.
2. **Finding its place:** it searches the whole map. If two places fit almost equally well it says "not sure" and does not guess.
3. **An optional kit module, not a change to the robot.** Without it, everything stays as it is today.
4. **Self-contained:** its own small Wi-Fi board, regulator and fuse. The robot gives it only power. No brain pin, no change to the robot's firmware.
5. **Only maps.** No stop, speed limit or other safety function uses it. A flat lidar misses feet and floor edges.
6. **Design basis:** LDROBOT D500 (0.03-12 m, 5000 readings and typically 10 turns a second, 5 V, 290 mA, 45 g; Supplier-published). It bolts to the
   deck's sensor holes at the front (M3, x 140 and 160, y +-40 and +-60).

Rough trial behind this plan (Simulated, 2026-12-28; two furnished rooms, a 16 m drive, 3 runs, the real firmware driving):

| | Position error at the end | Largest on the way | Largest heading error |
|---|---|---|---|
| Wheels and gyro only | 5-19 cm | 10-20 cm | 3.0-7.5 deg |
| With the lidar | under 1 cm | 8-10 cm | 0.7-1.1 deg |

It found its place on a saved map in 80 of 80 tries. With lidar and robot data 60 +-40 ms apart the end error stayed under 2 cm. With the lidar's
beam 310 mm or more above the body frame nothing on the robot blocks it, also while the knees move (corrected in CP-L1; the trial said 290 mm). The trial used one room layout, no moving
people, and no glass or black surfaces.

Pass limits, set before the proof runs (all to be Simulated, in rooms that the trial did not use):

| Case | Pass |
|---|---|
| 20 m drive through furnished rooms, ending where it started, 5 runs | end error 5 cm and 3 deg at most; never more than 15 cm on the way |
| Load the map, start anywhere in it, 50 tries | right place (within 15 cm and 5 deg) or "not sure"; **never a wrong place shown as sure** |
| Two rooms that look the same | "not sure" until something different is in view |
| A long plain corridor | it says that it is not sure how far along it is, or stays inside the first limit |
| Things moved since the map was made (3 boxes) | still finds its place, or "not sure" |
| Over a ramp | the map is not spoiled by the floor or the ceiling seen while tilted |
| Demo without the map pack | all of today's tests pass unchanged |

Not provable in a simulator: glass, mirrors, black furniture, sunlight, Wi-Fi drop-outs, vibration. They need the real sensor.

### CP-L1: Decision and the simulated lidar
- Goal: the simulated robot can carry the lidar.
- Acceptance criteria:
  - D-049 with alternatives, trade-off and what would reopen it.
  - An optional lidar in the simulator (range, noise, turning while it scans, the robot's own parts in view), every input labelled, checked against
    hand sums; off by default. Two room scenes and a corridor.
- Recommended model: opus-5-6 medium
- Token estimate: 120k (approximate)
- Status: done (2026-12-28): D-049 recorded; `sim/e6_lidar.py` and [E6_MAP_PACK.md](E6_MAP_PACK.md). The beam sits at 320 mm, not 300: lower, the
  front arms come into view while the knees move. The robot drives exactly the same with and without it.
- Model used: opus-5-6 low

### CP-L2: Mapping core
- Goal: from scans and the robot's own position estimate, a map and a corrected position.
- Acceptance criteria:
  - One Python file with no simulator in it, so the real module can use it later; tests with made-up rooms.
  - It says when the lidar does not fit the map. Fast enough for 10 scans a second beside the simulator.
- Recommended model: opus-5-6 high
- Token estimate: 180k (approximate)
- Status: done (2026-12-28): `sim/e6_map.py` and 12 tests. Says `ok`, `weak` or `lost`. Two faults found in trials and corrected; see E6_MAP_PACK.md.
- Model used: opus-5-6 low

### CP-L3: Live map window
- Goal: drive with the arrow keys and watch the map grow.
- Acceptance criteria:
  - A second window with the map, the robot and its path, and the wheels-only path for comparison; a key to turn it on.
  - The simulator stays in real time on this laptop.
- Recommended model: opus-5-6 medium
- Token estimate: 120k (approximate)
- Status: done (2026-12-28): key M in `sim/sil/demo.py`, `sim/sil/mapview.py`. The map runs in its own process: 0.98 of real time with it, 0.99 without.
  The demo no longer slows down on a busy laptop, and its speed is now along the robot. Found on the way: a false "Stuck" beside furniture (E6_GAPS.md A11).
- Model used: opus-5-6 low

### CP-L4: Save, load and find its place
- Goal: a saved map works the next day.
- Acceptance criteria:
  - Save and load by key; after loading it searches, and shows its place or "not sure, drive a little".
- Recommended model: opus-5-6 high
- Token estimate: 120k (approximate)
- Status: done (2026-12-28): keys S, L and P (carry the robot somewhere else). 0 wrong places shown as sure in the trials; a room that looks the same
  when turned round stays "not sure", on purpose. See E6_MAP_PACK.md.
  Added the same day (Owner): the map saves itself every 5 s while sure. Testing it showed a lifted robot that was wrong but "sure" on a map just begun;
  corrected, and the CP-L5 set was run again.
- Model used: opus-5-6 low

### CP-L5: Proof runs, then the owner drives it
- Goal: know whether the idea is worth hardware.
- Acceptance criteria:
  - Every row of the table above has a result, failures included, in `E6_MAP_PACK.md`.
  - **Stop here for the owner:** drive it, then decide whether CP-L6 to L10 go ahead.
- Recommended model: opus-5-6 medium
- Token estimate: 150k (approximate)
- Status: proof runs done (2026-12-28): every row passes, 0 wrong places in 82 tries; the corridor failed at first (the map program stopped at the
  map's edge) and was run again after the fix. See E6_MAP_PACK.md. The owner drove it the same day (all
  three rooms mapped; 0 cm off with the map, 59 cm with the wheels alone; save and load not tried) and decided to go on with CP-L6.
- Model used: opus-5-6 low

### CP-L6: Module electronics on paper
- Goal: what is in the module and where its power comes from.
- Acceptance criteria:
  - Wi-Fi board (one that this laptop's ESP32 tools already build for), regulator, fuse, plug; power budget and running time.
  - Where it takes power from the robot without loading the brain's 5 V rail or going around the e-stop; what it does during an e-stop.
- Recommended model: opus-5-6 high
- Token estimate: 100k (approximate)
- Status: done (2026-12-28), on paper: Seeed XIAO ESP32-S3, 5 V 1 A regulator, 1 A fuse, fed from the main switch before K1. It stays on at an e-stop (Owner).
  2.54 W; the robot runs 4.6 h instead of 6.2 h (Calculated). Open until the bench: the lidar's starting current, and the load on the brain's Wi-Fi.
- Model used: opus-5-6 low

### CP-L7: Module CAD
- Goal: a module that bolts on with 4 screws.
- Acceptance criteria:
  - Post, plate and housing on the deck's front sensor holes; the cable window, hatch and e-stop stay free; no clash at any knee or rocker position.
  - Clear view all round, or the blocked angles listed. Mass and tipping angle with the module.
- Recommended model: opus-5-6 high
- Token estimate: 200k (approximate)
- Status: done (2026-12-28). Not printed. Known limit: with the knees high and the bogies turned far, an arm can stand in the beam (E6_MAP_PACK.md); CP-L9 should leave the robot's own shape out.
- Model used: opus-5-6 low

### CP-L8: Cable and optional parts list
- Goal: the module is a kit option of its own.
- Acceptance criteria:
  - Its own cable and pin table, parts list and fasteners, with links and prices labelled as seen or assumed; the base robot's lists do not change.
- Recommended model: sonnet-5-6 medium
- Token estimate: 100k (approximate)
- Status: done (2026-12-28). On paper; nothing ordered. The nut strips of CP-L7 became 6 mm thick for self-locking nuts.
- Model used: opus-5-6 low

### CP-L9: Module program and laptop receiver
- Goal: real scans would reach the mapping core of CP-L2.
- Acceptance criteria:
  - The module reads the D500's data and sends it over Wi-Fi; the laptop receives it together with the robot's position. Tested with made-up data,
    lost and late packets included. It builds; it stays untested on hardware.
- Recommended model: opus-5-6 medium
- Token estimate: 180k (approximate)
- Status: done (2026-12-28). Built and tested with made-up data only; the lidar's byte format is from the maker's driver for its sister models.
- Model used: opus-5-6 low

### CP-L10: Manual page and close-out
- Goal: somebody else could add the pack.
- Acceptance criteria:
  - One manual page (fit, plug in, first map, what it cannot see), bench checks for the real sensor, the gap list and technical report updated; all tests pass.
- Recommended model: sonnet-5-6 medium
- Token estimate: 100k (approximate)
- Status: done (2026-12-28). Manual chapter 4, bench checks MP1 to MP12 (none done), gap list and report updated.
- Model used: opus-5-6 low

| CP | Task | Recommended model | Tokens (approximate) |
|---|---|---|---|
| CP-L1 | Decision and simulated lidar | opus-5-6 medium | 120k |
| CP-L2 | Mapping core | opus-5-6 high | 180k |
| CP-L3 | Live map window | opus-5-6 medium | 120k |
| CP-L4 | Save, load, find its place | opus-5-6 high | 120k |
| CP-L5 | Proof runs, owner drives | opus-5-6 medium | 150k |
| CP-L6 | Module electronics | opus-5-6 high | 100k |
| CP-L7 | Module CAD | opus-5-6 high | 200k |
| CP-L8 | Cable and parts list | sonnet-5-6 medium | 100k |
| CP-L9 | Module program, receiver | opus-5-6 medium | 180k |
| CP-L10 | Manual page, close-out | sonnet-5-6 medium | 100k |
| | **Total** | | **about 1.37M** |
