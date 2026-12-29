# Rover base CAD (modular steel robot kit, D-021, two-deck redesign D-022)

Standard base body: a 2 mm mild steel bottom plate (front and rear bumper flanges) and a flat top deck on six
40 mm M3 brass standoff columns, 4 identical bent L-brackets for the JGA25-370 motors, 65 mm wheels, ESP32-S3,
2 motor drivers and the power parts. Every M3 hex bolt, nut, flat and spring washer and standoff is modelled.
Spec: `rover.json`. Shared holes and slots: `features.py`. Plan: `product/rover/PLAN.md`.

```
"C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/build_rover.py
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

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/render_steps.py dump   # -> out/steps_mesh.json (not committed)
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
(`features.py`, so the plate DXF has 102 cut-outs since D-025's second switch). Assembly stages are now 1-8 for the base and 9 for packs.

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

## Rover 2A main CAD (CP-R6, D-027 / D-028, concept, not built)

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/build_rover2.py

The six-wheel rocker-bogie rover, drawn from the CP-R1 layout (`sim/out/rover2_check.json`). Writes
`out/rover2.FCStd`, `out/rover2.step`, `out/rover2_checks.json` and the flat patterns in `out/quote2/` (layer CUT,
layer BEND). Re-run `python sim/rover2_check.py` and `python sim/rover2_contact.py` afterwards: they take the CAD's
mass. Then `python sim/rover2_loads.py` (CP-M1): the 3 g load cases of every structural part and the mass baseline
for the weight reduction (`sim/out/rover2_loads.json`).

Simulator links (CP-V9, D-040): `"C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/e6_links.py` (about 30 s)
builds the rest pose and writes `out/rover2_links.json`: the 17 moving links (body, rockers, front arms, bogies,
steered corners, wheels) with each one's exact mass, centre of mass and inertia from the solids, the joints and
limits, and the IMU and laser frames. Then `python sim/e6_model.py` writes the MuJoCo and URDF models from it. It needs
the board STEP files, which are not committed: in `product/rover/pcb`, `kicad-cli pcb export step --force --no-dnp
-o drive.step drive.kicad_pcb` (and the same for `carrier`).

FEA (CP-M3): `"C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/fea.py` meshes each structural part (gmsh,
10-node tetrahedra), solves it in CalculiX under every 3 g case of `rover2_loads.json` and writes
`out/rover2_fea.json` with one picture per part in `out/fea/` (about 1 h for every part; `--parts bogie,rocker` for
some, `--hand` for the hand-sum plate, `--converge` for the mesh-convergence check). Scratch files go to
`rover2_fea` in the system temp folder. Re-run it after `rover2_loads.py` whenever a part or a load changes.

![rover 2A](out/rover2.png)

- **Size:** 620 x 560 x 282 mm (horn top); track 500 mm (474 at CP-R6, 484 in D-029, 500 in D-039), axles at x -240 / -10 / +250 mm from the rocker pivots.
- **Body:** 2 mm 5052 aluminium tray (D-033, CP-M2; was 1.5 mm steel) 368 x 200 x 80 mm with 18 mm lips inward for the deck bolts and two windows per side,
  and a 1.5 mm deck with 12 mm side flanges and two windows. The drive board, brain and both packs sit inside.
- **Rockers:** 4 mm aluminium plates in 18 mm hubs (10 mm ring + plate + doubler) on two 61905 bearings each, turning
  on a 25 x 2 mm hollow shaft (D-039). Each shaft is clamped in a 20 mm full-height post inside the tray.
  A horn on each rocker rises above the deck to the differential link.
- **Bogies:** 4 mm plates with two 10 mm hub rings on two 6201 bearings, on a turned 12 mm bolt flanged to the front arm.
- **Differential:** a 4 mm bar on the deck turns about a vertical bolt 60 mm ahead of the rocker pivots. Ball-jointed
  links run to the horns, and the bar turns 12.5 deg at the 20 deg rocker stop.
- **Corners:**
  - Every wheel has the same bent 5052 head on its arm, with two 608 bearings in a 15 mm seat (6 mm doubler, 3 mm head,
    6 mm pad).
  - Under the head is a bent knuckle on a vertical 8 mm kingpin through the tyre's centre.
  - The motor bolts to the knuckle's drop plate, inboard of the wheel.
  - The 4 corners have an MG996R turned over on a plate on 20 mm standoffs, a bought 25-tooth disc and a clamp joining its spline to the kingpin's head (D-051).
  - The 2 middle wheels use the same head and knuckle, locked by 2 M3 bolts.

Checks (`out/rover2_checks.json`, all pass):

- **Clash sweep:** 105 poses, with the rocker +/-20 deg, the bogie +/-55 deg and the steering +/-60 deg. No part
  enters another.
- **Closest moving parts:** the middle motor clears the rocker by 17 mm or more.
- **Steering:** the turning knuckle, wheel and motor clear their own head by 6 mm.
- **Spin turn:** needs 46.5 deg at the front corners and 45.4 deg at the rear.
- **Flat patterns:**
  - 14 flat patterns keep the hole rules: 2t + r from a bend, and 1 t from a free edge (2 t on the bent 2 mm body).
  - The tray and deck flats weigh within 1.1 % of the CAD.
- **Mass:** 8.24 kg drawn, plus CP-R1's allowances (dampers, belly lift, angle sensors, wiring, fasteners) makes
  8.98 kg. The CoM is 0.8 mm ahead of the rocker pivots and 159 mm up. CP-R1 estimated 7.08 kg; the corners
  (heads, knuckles, servo plates, about 1.4 kg) were the gap.

Assumptions to measure before cutting metal:
- The motor's length and face holes.
- The wheel's width.
- The MG996R's size.
- The 608, 6201 and 61905 sizes.
- The rod ends.
- 4 mm 5052 bending at r = 4 mm.

Bolts and nuts are not drawn (their holes are).

### CP-R7 (D-029): rocker knees (belly lift), bogie dampers, angle sensors

Same script and outputs. Pictures from the CAD (`render_steps.py dump rover2`, `dump rover2_knee`, then
`python cad/rover/render_steps.py draw rover2` and `python cad/rover/render_steps.py knee`), in
`out/rover2_img/` (internal concept pictures, kept out of the customer manual):

- `e6_step1_body.png` to `e6_step7_wheels.png`: the build order, one picture per stage.
- `rover2_knee.png`: the left side on flat ground with the knees opened, at rest and closed.
- `rover2_pivot_stack.png`: what sits along the pivot, from the body wall out to the wheel.

What was added:
- **Knee:** each rocker is now two plates on the same 8 mm shaft. The **rear arm** carries the rear corner, the
  differential horn and the actuator's rear pin. The **front arm** carries the bogie bolt, a lever up and back for the
  actuator's front pin, and a lug for the damper. A 3 mm spacer separates the two bearing pairs.
- **Knee actuator:** an Actuonix L16-50-150-12-P (or the same size) between the two pins, outboard of the front arm.
  The rover drives near mid-stroke, which is exactly the CP-R6 geometry.
- **Damper:** a 1/10 crawler oil damper with its spring removed, from the front-arm lug to a pin 17.5 mm from the
  bogie pivot.
- **Angle sensors:** a printed cap with an AS5600 on the differential bar, and one on each bogie's outer hub. Each
  magnet is glued on the end of the fixed bolt, so the board turns around it.
- **Track 484 mm:** the two-arm pivot sticks out 11 mm further, and the middle motor passes over it above about
  42 deg of bogie swing.

Checks (all pass): see `knee_lift`, `damper` and `sweep` in `out/rover2_checks.json`.
- **Clash sweep:** 315 poses: rocker +/-20 deg x knee (both ends and rest) x bogie +/-55 deg x steering +/-60 deg.
- **Knee:** -21.8 to +23.6 deg inside the stroke (1 mm short of each end), and never at dead centre.
- **Body height:** +28.8 mm (pitching 7.1 deg) / -34.3 mm at the pivots.
- **The 150 mm ridge:** with the floor resting on it (wheels sunk 15 mm), raising the knees lifts the floor at least
  10 mm off it at every sampled position from x -151 mm to the front of the belly (41 samples, 9.2 mm apart; the
  10 mm line crosses at about x -153 mm). A screen of the floor's rise, not a drive-off or contact model.
- **Actuator force:** 80.4 N at most, at the +23.6 deg end of the knee range, against 200 N rated (supplier). The
  maximum comes from a 0.1 deg sweep with both ends; the earlier 2 deg table stopped at +22.2 deg and gave 78 N.
- **The wheels roll** while the knees move: the wheelbase changes -35 / +25 mm. The firmware drives them along
  (CP-R10).
- **Damper:** 71 to 100 mm over the bogie's +/-55 deg (stroke 70-100). CP-R2's rate at this arm is about
  2,700 N.s/m: thick oil, set on the bench.

## Rover 2A hop module fit study (CP-R14, D-030, concept, not fitted)

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/build_rover2_hop.py
    python sim/rover2_hop.py

Envelopes of the owner's hop module (snail cam, worm gearmotor, 2:1 lever, two springs on 8 mm rods, foot through a
floor window) in the hop variant's bay (boards 38 mm forward, control pack on the motor pack), cocked. Writes
`out/rover2_hop.FCStd`, `out/rover2_hop_checks.json` and `out/rover2_hop_parts_map.json`; the picture
`out/rover2_img/rover2_hop_fit.png` (`render_steps.py dump rover2_hop`, then `draw rover2_hop`). Result: it does not
fit (the cam and motor run into the packs, the top plate stands above the deck); the sums and the recommendation are
in `sim/out/rover2_hop.json` and D-030.

