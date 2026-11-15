# Rover base CAD (modular steel robot kit, D-021, two-deck redesign D-022)

Standard base body: a 2 mm mild steel bottom plate (front and rear bumper flanges) and a flat top deck on six
40 mm M3 brass standoff columns, 4 identical bent L-brackets for the JGA25-370 motors, 65 mm wheels, ESP32-S3,
2 motor drivers and the power parts. Every M3 hex bolt, nut, flat and spring washer and standoff is modelled.
Spec: `rover.json`. Shared holes and slots: `features.py`. Plan: `product/rover/PLAN.md`.
3D viewer (private): [removed link]

```
"D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_rover.py
python sim/rover_sizing.py
```

![rover base](out/rover_base.png)
![parts as they come out of the box](out/rover_base_parts.png)

## Steel parts (CP-R1, concept CAD, not built)

| Part | What it is | Qty per set | Mass each (Calculated) |
|---|---|---:|---:|
| Bottom plate | 224 x 164 mm, front and rear bumper flanges bent up 40 mm; M3 grid (20 mm), column, bracket and pack holes; rear switch cut-out | 1 | 749 g |
| Top deck | 224 x 164 mm flat; M3 pack grid (20 mm) and 24 mm cable hole | 1 | 560 g |
| Motor bracket | 40 mm wide L, foot 26 mm, upright 36 mm; one 90° bend; 9 mm boss hole, 2 x 6 mm M3 slots, 2 foot holes | 4 | 35 g |

- All holes M3 clearance (3.2 mm); one 5.5 mm spanner fits every nut (D-022).
- Bends: inner radius 2 mm, flanges 26-40 mm. Holes at least 6.4 mm from bends and free edges.
- Deck underside 56 mm above the ground (40 mm columns); bottom plate 14 mm above the ground; lowest hardware 10 mm.

## Joints

| Joint | Hardware (per joint) | Count |
|---|---|---:|
| Deck column | 40 mm M-F standoff, nut + spring + flat washer under the plate, M3 x 8 bolt + washers on the deck | 6 |
| Bracket foot | M3 x 10 bolt from under the plate, washers + nut on the foot | 8 |
| Motor face | M3 x 8 bolt + washers through the upright slot into the motor face | 8 |
| Board standoff | 6 mm M-F standoff, nut under the plate (or deck), M3 x 8 bolt on the board | 10 |

Totals: 6 x 40 mm and 10 x 6 mm standoffs, 24 x M3 x 8 and 8 x M3 x 10 bolts, 24 nuts, 56 flat and 56 spring
washers, about 107 g (`out/rover_checks.json` hardware_counts).

## Checks (`out/rover_checks.json`, all pass)

- No overlaps (the motor face screws enter the motor body on purpose).
- Bolt engagement: every nut fully on its thread; bolts 4.7 mm into the 6 mm standoff threads.
- Spanner room: at least 5 mm free around every nut when it is tightened, in assembly order (brackets, motors,
  wheels, boards, columns and deck, controller).
- Wheels on the ground; wheelbase 150 mm and track 200 mm match the spec; 20 mm pack grid.
- Mass: steel 1,450 g, hardware 107 g, robot 2,288 g; fed back into the sizing (motor needs 5.1 kg·cm stall).
- Centre of mass: x -0.2 mm, y -1.3 mm, z 33.7 mm.

Assumptions to confirm (CP-R3): bolt lengths in the set, M3 hardware sizes, board hole patterns (the ESP32-S3
DevKitC-1 has no mounting holes), the motor's face screw depth (M3 x 8 goes 4.7 mm in).

## Steel quote pack (CP-R2)

    python cad/rover/quote_pack.py

Writes `out/quote/`: `plate_flat.dxf`, `deck_flat.dxf`, `bracket_flat.dxf` (layer CUT = laser, layer BEND = bend
lines), `rover_steel_drawing.pdf` (p1 plate, p2 deck, p3 L-bracket, p4 bent outside dimensions) and
`flat_checks.json`. Run `build_rover.py` first: the flat masses are checked against its CAD masses (within 2 %).
Per set: 1 plate (296.7 x 164 flat, 2 bends), 1 deck (224 x 164), 4 identical L-brackets (40 x 58.3 flat, 1 bend).
K = 0.38, bend allowance 4.34 mm. The shop's email is in `product/rover/QUOTE_REQUEST.md`.

## Hardware list (CP-R3)

    python cad/rover/hardware_bom.py

Reads `out/hardware_joints.json` (written by `build_rover.py`, one entry per joint with its stage and hardware),
adds the joints not modelled yet (battery holder, 5 V regulator) and spares, and writes
`product/rover/HARDWARE.md` (fastener table per joint, standoffs with prices, assembly order) and
`out/hardware_bom.json`. CP-R3 also fixed a CP-R1 naming clash that dropped the 8 washer pairs under the bracket
foot bolt heads; `Kit.add` now refuses duplicate names.

## Manual pictures (CP-8)

`render_steps.py` draws the build-step pictures for `product/rover/manual/` from the CAD: one picture per assembly
stage (new parts in colour, earlier parts faded) and two exploded joints. `build_rover.py` writes
`out/parts_map.json` (stage, kind and joint of every part) for it. Two steps, because FreeCAD's Python has no
matplotlib:

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/render_steps.py dump   # -> out/steps_mesh.json (not committed)
    python cad/rover/render_steps.py draw                                          # -> product/rover/manual/img/*.png

## Line follower pack (CP-10)

`build_line_pack.py` (FreeCAD) builds the sensor bracket on the front flange's pack grid with 4 IR modules and the
ADS1115, checks it against the base (`out/line_pack_checks.json`: grid holes, no overlap, 45 mm from the wheels,
sensor heads 6.4 mm above the floor and 72 mm ahead of the front axle, hole rules, flat mass within 0.5 %), and
writes `out/quote/line_bracket_flat.dxf` and `line_bracket.step` for the steel shop. Picture:
`render_steps.py dump line` then `draw line`.

## Forklift pack concept (CP-11)

`build_forklift.py` (FreeCAD) builds the mast, guide rods, carriage, bearing blocks, lead screw, nut bracket,
coupler and lift motor on the front flange's pack grid, checks them against the base and each other at the lowest
and highest fork position, and writes masses and centres of mass to `out/forklift_checks.json` plus flat patterns
(`out/quote/mast_flat.dxf`, `carriage_flat.dxf`, `nut_bracket_flat.dxf`). `sim/forklift_check.py` turns them into
tipping and lift numbers; summary in `product/rover/FORKLIFT.md`.

## Carrier PCB, IMU and laser sensors (CP-P5, D-023)

`build_rover.py` now reads the carrier PCB's outline, holes and part positions from
`product/rover/pcb/layout.py` (CP-P4). The carrier sits on the deck's rear half on 4 x 6 mm standoffs; the two
MDD3As sit on 8 x 10 mm standoffs above it; the ESP32 board, sockets and LM2596 module are envelopes (Assumption).
The GY-521 IMU sits on 2 x 5 mm standoffs on the bottom plate near the centre: one grid hole and one 7 mm slot
(`features.py`, so the plate DXF has 103 cut-outs). Assembly stages are now 1-8 for the base and 9 for packs.

`build_laser_bracket.py` (FreeCAD, FYP Pro) builds one 2 mm steel bracket on 3 deck grid holes at the front, with
3 tabs bent up to hold the VL53L0X sensors facing front and +/-45 deg. It checks the bolts are on the grid, no
overlap, every beam clear of the base for 300 mm, hole rules and flat mass (`out/laser_checks.json`), and writes
`out/quote/laser_bracket_flat.dxf` and `laser_bracket.step`. With the forklift fitted its mast blocks the front
beam and stands 0.4 mm from the front sensor (recorded in the checks), so that sensor moves onto the fork carriage
(`build_forklift.py`: `fork_laser`, beam checked clear at both fork heights). Picture: `render_steps.py dump laser` then `draw laser`.

`build_steering.py` (FreeCAD, CP-S2, D-024) builds the forklift's steered rear bogie on `out/forklift.FCStd`: a bent
2 mm steel arm on 4 rear flange grid holes (clear of the power switch) carries a 4 in lazy-susan bearing; under it
the bogie plate holds the 2 rear motor brackets turned over (axle height unchanged) on 10 mm standoffs, with the
rear motors and wheels. An MG996R-class servo on the arm turns the bogie through its horn. It checks overlaps
straight and every 5 deg across +/-90 deg, the gap to the body and arm, the cable path through the bearing, ground
clearance and the flat patterns (`out/steering_checks.json`, `out/quote/steer_arm_flat.dxf`,
`bogie_plate_flat.dxf`). Bought-part sizes (servo, horn, bearing, boards) are Assumptions. Picture:
`render_steps.py dump steering` then `draw steering`.

`build_shell.py` (FreeCAD, CP-T3, concept only) draws the self-righting options for the off-road robot from the
shapes `sim/righting_check.py` found: a 1.5 mm polycarbonate "turtle shell" and two 12 x 2 mm steel roll hoops, each
on flat-bar struts. It checks the masses and that nothing overlaps `out/offroad.step` (`out/shell_checks.json`,
`out/shell.step`). Not on the quote pack; the owner decides (`product/rover/study/SELF_RIGHTING.md`). Run
`python sim/righting_check.py` first.
