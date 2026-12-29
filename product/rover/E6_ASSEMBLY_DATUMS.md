# Explorer 6: datums, fits and build order for hand assembly

Internal design page, written by `cad/rover/datums.py` from the CAD (CP-E3). Do not edit by hand.

## Owner decisions

1. Critical joints are located by 3 mm dowel pins; the screws only clamp, in 3.4 mm clearance holes (Design).
2. Dowel holes are laser-cut 2.8 mm, then each mating pair is clamped and reamed 3H7 together by hand. Parts become matched pairs, etched with their code.
3. On bent parts the second critical feature is reamed after bending, through a printed jig referenced from the first: the bend error drops out.
4. The rocker blocks are set in line by an 8 mm ground rod through both, then pinned on assembly.
5. The steering servo plate sits on oversize holes and is set with a printed centring pin.
6. Left and right parts carry offset dowel patterns and an etched code.

## Tolerances used

| Item | Value | Label |
|---|---|---|
| laser_pos | 0.1 | Assumption: fibre-laser hole position, +/-0.10 mm (typical shop figure; ask the quote shop) |
| laser_slot_w | 0.05 | Assumption: laser-cut slot width, +/-0.05 mm |
| bend_pos | 0.25 | Assumption: press-brake bend line position, +/-0.25 mm |
| bend_ang | 1.0 | Assumption: press-brake bend angle, +/-1 deg |
| ream_wander | 0.03 | Assumption: hand reamer through a 2.8 mm pilot, +/-0.03 mm position |
| pcb_hole | 0.1 | Assumption: PCB and module hole position, +/-0.10 mm |
| servo_case | 0.3 | Assumption: MG996R spline-to-case position, +/-0.30 mm (no maker drawing; measure) |
| standoff_tilt | 0.1 | Assumption: 20 mm standoff top position from its thread, +/-0.10 mm |
| as5600_offset | 0.25 | Supplier-published: AS5600 datasheet, magnet axis at most 0.25 mm from the chip centre (6 mm magnet) |
| kingpin_tilt_max | 0.5 | Design: kingpin tilt from vertical at most 0.5 deg (steering zero, scrub) |

## Joints

| Id | Class | Parts | Datum | Why |
|---|---|---|---|---|
| J01 | FIX-ROD | rocker_block, wall_doubler, tray | 25 mm ground bar through both block bores across the body (D-039); then 2 dowels per block drilled 2.8 and reamed 3H7 through block, wall and doubler (pinned on assembly) | Both rocker axes: every wheel height and the balance-bar geometry. The side walls are bent and can lean 1 deg. |
| J02 | FIX-SEAT | rocker_shaft, rocker_block, spacer_shaft, pivot_grommet | 25H7 bore (laser 24) bored in the post, inside the tray (D-039) (with the bar in place of the tube), the 25 x 2 tube clamped by the slit and its two M4 pinch bolts, the stack held by a DIN 471 circlip (D-039) | The rocker axis is the tube axis; the cables run through the tube. |
| J03 | FIX-SEAT | bearing_rocker_a, bearing_rocker_b, rocker, rocker_doubler ... | Arm, its doubler and the 10 mm hub ring doweled (2 round, reamed as a pair) and bolted, then the 42 mm seat for the two 61905 bored through all three (42H7, laser 41, D-039 reopened): the seat is the datum | The two bearings must be coaxial, or the rear arm wobbles and tilts the whole side. |
| J04 | FIX-SEAT | front_arm, front_doubler, front_ring, bearing_front_a ... | As J03: the 10 mm hub ring, the front arm and its doubler doweled, bolted and bored together | The knee turns on these bearings. |
| J05 | FIX-SEAT | bogie, bogie_ring_in, bogie_ring_out, bearing_bogie_a ... | Bogie plate and the two 10 mm rings doweled (2 round) and bolted, then the 32 mm seat bored in the rings down to the plate (the bearings' shoulder); the turned bogie bolt's 10 mm spigot in a 10H7 hole through the front arm and its doubler, its flange outside, M10 nut inside (17 N.m, threadlocker), thin M10 nut outside on the inner rings | Keeps the middle and front wheels parallel to the rear one. |
| J06 | FIX-DOWEL | head_R, rocker | Round dowel + clocking slot in the head's upright leg and the rear arm, match-reamed as a pair | Puts the rear kingpin where the steering geometry expects it. |
| J07 | FIX-DOWEL | head_M, head_F, bogie | As J06, on the bogie | Middle and front kingpin positions. |
| J08 | FIX-JIG | head_doubler_R, head_doubler_M, head_doubler_F, head_pad_R ... | After bending, the head is dowelled to its arm and the kingpin seat (laser-cut 0.5 under) is reamed 22H7 through doubler, head and pad together, through a printed square jig that sits on the arm | A vertical kingpin through the tyre centre. The bend can be 1 deg out; reaming after it removes that. |
| J09 | FIX-JIG | knuckle_R, knuckle_M, knuckle_F, kingpin_R ... | After bending, the knuckle's kingpin hole (laser 0.5 under) is reamed 6H7 square to the motor face, through a printed jig that plugs the 12 mm boss hole; the ISO 7379 8 x 20 shoulder bolt's M6 thread locates in it (CP-E5) | Same bend error as the head, here between the kingpin and the wheel axle: camber. |
| J10 | FIX-SEAT | motor_R, motor_M, motor_F, motor_shaft_R ... | The motor's 12 mm boss in a 12H8 hole in the knuckle drop plate; 6 M3 in 3.4; cable exit up and inboard (etched arrow) | Wheel toe and camber: a skewed wheel scrubs and fights the others. |
| J11 | PIN | hub_R, hub_M, hub_F, motor_shaft_R ... | D-shaft and set screw | The hub is located by the shaft. |
| J12 | PIN | wheel_R, wheel_M, wheel_F, hub_R ... | 12 mm hex in the wheel's socket, one retaining screw | Self-locating. |
| J13 | FLOAT-JIG | servo_plate_R, servo_plate_F, standoffs_R, standoffs_F ... | Standoffs in round holes in the head (co-drilled in J08); servo-plate holes oversize; the plate goes on loose, the steering clamp (J38) closes on the kingpin's head and pulls the spline into line, then the plate screws are tightened (D-051: no centring pin) | Spline and kingpin coaxial, or the servo is side-loaded and binds. |
| J14 | PIN | actuator, actuator_rod, pin_knee_rear, pin_knee_front ... | Stepped steel pins: 8 mm in 8H7 holes in the arms, 4 mm ends through the actuator eyes (4.25, Supplier-published); the front one has a flange and an M8 nut on the lever | The eyes have their own play; the geometry needs only the hole positions (laser). |
| J15 | PIN | damper, damper_rod, pin_damper_top, pin_damper_bottom | M4 pins through the damper eyes | As J14. |
| J16 | THREAD | horn_ball, bar_ball, link, diff_bar | The ball links are set by their thread length: both rockers level, then lock the nuts | The links take up every error in the balance bar. |
| J17 | FLOAT | diff_bracket, deck | Oblong holes; the links take up its position | No geometry depends on it. |
| J18 | FIX-SEAT | sensor_cap_bogie, bogie_ring_out | The printed cap's skirt fits the 55 mm outer ring (laser edge), so the AS5600 is centred on the bogie axis; the magnet sits in a printed cup on the bolt end | The AS5600 needs the magnet within 0.25 mm of its centre (Supplier-published). |
| J19 | FIX-SEAT | sensor_cap_diff, diff_bar | The cap's spigot fits the bar's pivot hole, so the board is centred on the fixed bolt and its magnet | As J18. |
| J20 | FLOAT | deck, tray | Deck screws on the tray lips in oblong holes, long across the robot | No geometry depends on it; the lips and walls are bent. |
| J21 | FIX-DOWEL | deck_hatch, hatch_posts, deck | Round hole (+y) and slot (-y) for the two thumb screws; posts float | Goes back the same way. |
| J22 | FIX-DOWEL | battery_tray, pin_tray, tray | Two 3 mm floor dowels, round hole at x -150 and slot at x -53 in the tray (CP-E2) | The tray lifts out and must drop back clear of the walls. |
| J23 | FLOAT | motor_pack, control_pack, tray_handle, battery_tray | Holders strapped in the tray; the handle on 4 screws in oblong holes | Must only not touch. |
| J24 | FLOAT | drive_board, standoffs_drive, tray | Standoffs in oblong floor holes (long in x); the board on round holes | Must only not touch. |
| J25 | FLOAT | elec_shelf, standoffs_shelf, standoffs_brain, brain | Shelf legs in oblong floor holes; the carrier's standoffs in oblong shelf holes | Must only not touch. |
| J26 | FLOAT | mdd3a_1, mdd3a_2, mdd3a_3, mdd3a_4 ... | Standoffs in oblong wall holes (long in x) | Must only not touch. |
| J28 | FIX-ROD | rocker_tube, rocker_tsp, rocker_sw_a, rocker_sw_b ... | Box tube between two sandwich plates (D-035): the plates' laser holes set the tube; the M4 bolts clamp through crush spacers inside the tube | The tube arms' length and angle set the corner positions. |
| J29 | FLOAT | plug_bracket, inline_plugs, tray | Printed bracket on two screws through round floor holes | Must only not touch; clear of the battery lift. |
| J27 | FLOAT | bec, switch_motor, switch_control | BEC on 2 screws in oblong holes; switches snap into cut-outs 0.3 over | Must only not touch. |
| J30 | FLOAT | imu, standoffs_imu, tray | GY-521 on 2 nylon standoffs, screwed from under the floor; its X arrow forward, board flat | Level is learnt at start-up and the axes are mapped in the firmware: it must only sit flat and square (a few degrees off is taken out on the bench). |
| J31 | FLOAT | nose_bracket, tof_F, tof_FL, tof_FR ... | Printed bracket on 2 M3 screws through the front wall into heat-set inserts; each laser board on 2 M2 screws on its seat, the chip in the seat's pocket, centred on its window | The seats set each view's direction (3 deg up, sides 30 deg out); the windows leave a 2 deg margin round each view. |
| J32 | FLOAT | estop, deck | 22 mm e-stop through a round hole in the fixed deck, clamped by its ring nut from under the deck (the tray lip is cut back there); its anti-turn tab, if it has one, in a 3 mm notch filed at the hole's edge | Must only be reached and seen: the head clears the hatch by 2 mm; the contact block clears the relays and the plug bracket. |
| J33 | FLOAT | reset_button, tray | 12 mm button through a round hole in the rear wall, its nut inside | Must only not touch. |
| J34 | FLOAT | relay_k1, relay_k2, tray | Each relay's socket on one M3 screw through a round floor hole (and a pad of double-sided foam tape against turning) | Must only not touch; the relays plug into their sockets after wiring. |
| J35 | FLOAT | grid_bracket_front, grid_FL, grid_FR, tray | Printed bracket on 2 M3 screws outside the front wall; each floor sensor's board on its seat, pushed against the seat's lower and inner edge, held by 2 M2 screws or a drop of glue | The seats set each view (30 deg down, 27 deg outwards). 1 deg off is allowed (Simulated, E6_LOOKOUT_CHECKS.md). |
| J36 | FLOAT | grid_bracket_rear, grid_RL, grid_RR, tray | As J35, outside the rear wall | As J35: 35 deg down, 25 deg outwards. |
| J37 | FLOAT | grid_hub, standoffs_grid_hub, tray | Hub board on 2 nylon standoffs, screwed from under the floor | Must only not touch. |
| J38 | PIN | horn_R, horn_F, steer_clamp_R, steer_clamp_F | A bought 25-tooth disc on the servo's spline, held by its centre screw; the clamp screwed to it by 4 flush M3; the clamp closed on the kingpin's 13 mm head by one M3 (1 N.m), wheel straight | Turns the wheel without play, and can be set again. The kingpin turns the knuckle by friction only: its M6 nut at 6 N.m with threadlocker carries the same torque (E6_FITS.md). |

## Dowel and slot sizes (Calculated)

Dowel 3.0 mm m6 (ISO 8734), pilot 2.8 mm, clocking slot width 3.10 mm (laser).

| Joint | Dowel spacing mm | Slot mm | Clock play mm | Turn deg | Kingpin shift mm |
|---|---|---|---|---|---|
| J06 | 21.2 | 3.10 x 3.6 | 0.15 | 0.405 | 0.265 |
| J07 | 21.2 | 3.10 x 3.6 | 0.15 | 0.405 | 0.212 |

## Oblong holes for float joints (Calculated: clearance + 2 x worst-case mismatch)

| Joint | Width mm | Length mm | Takes up mm | From |
|---|---|---|---|---|
| J13 | 3.2 | 4.3 | 0.53 | servo_case + standoff_tilt + ream_wander + laser_pos |
| J17 | 3.4 | 3.8 | 0.2 | laser_pos + laser_pos |
| J20 | 3.4 | 4.8 | 0.7 | bend_pos + bend_pos + laser_pos + laser_pos |
| J23 | 3.4 | 3.8 | 0.2 | laser_pos + laser_pos |
| J24 | 3.4 | 3.8 | 0.2 | pcb_hole + laser_pos |
| J25 | 3.4 | 3.8 | 0.2 | pcb_hole + laser_pos |
| J26 | 3.4 | 3.8 | 0.2 | pcb_hole + laser_pos |
| J27 | 3.4 | 3.8 | 0.2 | pcb_hole + laser_pos |

## Angle-sensor centring (Calculated, worst case)

| Joint | Offset mm | Allowed mm (Supplier-published) | Result |
|---|---|---|---|
| J18 | 0.23 | 0.25 | OK |
| J19 | 0.25 | 0.25 | OK |

## Build order

| Step | What | Tools |
|---|---|---|
| 1 | Body: rocker blocks set by the bar, pinned, pivot tubes clamped, grommets in | 25 mm ground bar, 2.8 drill, 3H7 reamer, 2 and 3 mm keys |
| 2 | Floor: tray dowels, drive board, servo supply, plug brackets, IMU, sensor hub, relay sockets; wire the drive board, the relay sockets and the plug tails now | Small hammer, 5.5 mm nut driver, PH2 |
| 3 | Shelf and brain carrier (after the drive board is wired: the shelf covers its connectors) | 5.5 mm nut driver, PH2 |
| 4 | Motor drivers on the walls, switches and RESET in the rear wall, laser bracket on the front wall, floor sensors outside both end walls | 5.5 mm nut driver, PH1, 16 mm spanner |
| 5 | Deck, differential bracket, hatch posts; the e-stop through the deck, then wired to its relays | 2.5 mm key, 5.5 mm spanner, 32 mm spanner |
| 6 | Rear arms: seats co-reamed, bearings, head dowelled, kingpin seat reamed in the jig | 42H7 pivot seat (bored), 22H7 reamer, 3H7 reamer, printed square jig, 2.5 mm key, 13 mm spanner |
| 7 | Balance bar and links, set level | 5.5 mm spanner, gauge block, 1.5 mm key |
| 8 | Front arms, knee actuators, bogie pivot bolt | 42H7 pivot seat (bored), circlip pliers, 10H7 and 8H7 reamers, 3 mm key, 7, 13 and 16 mm spanners |
| 9 | Bogies, their heads (jig-reamed), dampers, bogie angle sensor | 32H7 pivot seat (bored), 22H7 and 3H7 reamers, printed jig, 2 and 3 mm keys, 7 and 16 mm spanners |
| 10 | Knuckles: motor on the knuckle first (its screws face the wheel side), then the kingpin | 6H7 and 12H8 reamers, printed jig, 2.5 mm key, 4 mm key, 10 mm spanner |
| 11 | Hubs | 1.5 mm key |
| 12 | Steering: servo, disc and clamp made up on the servo plate on the bench, set on the standoffs, clamp closed with the wheel straight, plate screws last (standoffs went on with the heads) | 2, 2.5 and 3 mm keys, torque screwdriver |
| 13 | Wheels | 2.5 mm key |
| 14 | Batteries: tray in on its dowels, hatch on | Thumb screws |

## Screw access (Calculated by access_check.py from the CAD)

A straight 6 mm key envelope along each screw's axis from its head, 60 mm long, against every part already fitted at that step (at fit) and against the finished robot (in service).

| Joint | Screw | Step | Clear at fit mm | Blocked by | Clear in service mm | Blocked by |
|---|---|---|---|---|---|---|
| J01 | block screw x+19 z-12 | 1 | 60.0 | - | 1.6 | rocker_ring_L |
| J01 | block screw x+19 z+17 | 1 | 60.0 | - | 1.6 | rocker_ring_L |
| J01 | block screw x-14 z+33 | 1 | 60.0 | - | 30.6 | front_arm_L |
| J01 | block screw x+19 z+33 | 1 | 60.0 | - | 60.0 | - |
| J01 | post floor screw x+8 | 1 | 60.0 | - | 60.0 | - |
| J01 | post floor screw x+19 | 1 | 60.0 | - | 60.0 | - |
| J01 | post lip screw x-12 | 1 | 60.0 | - | 0.0 | deck |
| J01 | post lip screw x+18 | 1 | 60.0 | - | 0.0 | deck |
| J02 | pinch bolt L-1 | 1 | 60.0 | - | 43.0 | fast_body_J29 |
| J02 | pinch bolt L+1 | 1 | 60.0 | - | 60.0 | - |
| J02 | pinch bolt R-1 | 1 | 60.0 | - | 43.0 | fast_body_J29 |
| J02 | pinch bolt R+1 | 1 | 60.0 | - | 60.0 | - |
| J03 | hub ring screw 200 deg | 6 | 60.0 | - | 0.6 | front_ring_L |
| J03 | hub ring screw 270 deg | 6 | 60.0 | - | 0.6 | front_ring_L |
| J03 | hub ring screw 340 deg | 6 | 60.0 | - | 0.6 | front_ring_L |
| J04 | hub ring screw 60 deg | 8 | 60.0 | - | 60.0 | - |
| J04 | hub ring screw 180 deg | 8 | 60.0 | - | 23.2 | fast_bogie_J07_L |
| J04 | hub ring screw 300 deg | 8 | 60.0 | - | 23.7 | bogie_L |
| J06 | head R screw x-16 z178 | 6 | 60.0 | - | 60.0 | - |
| J06 | head R screw x-16 z202 | 6 | 60.0 | - | 60.0 | - |
| J06 | head R screw x+16 z178 | 6 | 60.0 | - | 60.0 | - |
| J06 | head R screw x+16 z202 | 6 | 60.0 | - | 60.0 | - |
| J07 | head M screw x-16 z174 | 9 | 60.0 | - | 60.0 | - |
| J07 | head M screw x-16 z198 | 9 | 60.0 | - | 60.0 | - |
| J07 | head M screw x+16 z174 | 9 | 60.0 | - | 60.0 | - |
| J07 | head M screw x+16 z198 | 9 | 60.0 | - | 60.0 | - |
| J07 | head F screw x-16 z174 | 9 | 60.0 | - | 59.9 | standoffs_F_L |
| J07 | head F screw x-16 z198 | 9 | 60.0 | - | 60.0 | - |
| J07 | head F screw x+16 z174 | 9 | 60.0 | - | 59.9 | standoffs_F_L |
| J07 | head F screw x+16 z198 | 9 | 60.0 | - | 60.0 | - |
| J10 | motor R face screw 30 deg | 10 | 60.0 | - | 6.7 | wheel_R_L |
| J10 | motor R face screw 90 deg | 10 | 60.0 | - | 6.7 | wheel_R_L |
| J10 | motor R face screw 150 deg | 10 | 60.0 | - | 6.7 | wheel_R_L |
| J10 | motor R face screw 210 deg | 10 | 60.0 | - | 6.7 | wheel_R_L |
| J10 | motor R face screw 270 deg | 10 | 60.0 | - | 4.8 | hub_R_L |
| J10 | motor R face screw 330 deg | 10 | 60.0 | - | 6.7 | wheel_R_L |
| J10 | motor M face screw 30 deg | 10 | 60.0 | - | 6.7 | wheel_M_L |
| J10 | motor M face screw 90 deg | 10 | 60.0 | - | 6.7 | wheel_M_L |
| J10 | motor M face screw 150 deg | 10 | 60.0 | - | 6.7 | wheel_M_L |
| J10 | motor M face screw 210 deg | 10 | 60.0 | - | 6.7 | wheel_M_L |
| J10 | motor M face screw 270 deg | 10 | 60.0 | - | 4.8 | hub_M_L |
| J10 | motor M face screw 330 deg | 10 | 60.0 | - | 6.7 | wheel_M_L |
| J10 | motor F face screw 30 deg | 10 | 60.0 | - | 6.7 | wheel_F_L |
| J10 | motor F face screw 90 deg | 10 | 60.0 | - | 6.7 | wheel_F_L |
| J10 | motor F face screw 150 deg | 10 | 60.0 | - | 6.7 | wheel_F_L |
| J10 | motor F face screw 210 deg | 10 | 60.0 | - | 6.7 | wheel_F_L |
| J10 | motor F face screw 270 deg | 10 | 60.0 | - | 4.8 | hub_F_L |
| J10 | motor F face screw 330 deg | 10 | 60.0 | - | 6.7 | wheel_F_L |
| J13 | servo plate R screw x-18 y-16 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo plate R screw x-18 y+16 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo plate R screw x+18 y-16 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo plate R screw x+18 y+16 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo R ear screw x-24.8 y-5 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo R ear screw x-24.8 y+5 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo R ear screw x+24.8 y-5 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo R ear screw x+24.8 y+5 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo plate F screw x-18 y-16 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo plate F screw x-18 y+16 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo plate F screw x+18 y-16 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo plate F screw x+18 y+16 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo F ear screw x-24.8 y-5 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo F ear screw x-24.8 y+5 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo F ear screw x+24.8 y-5 | 12 | 60.0 | - | 60.0 | - |
| J13 | servo F ear screw x+24.8 y+5 | 12 | 60.0 | - | 60.0 | - |
| J14 | rear knee pin | 8 | 60.0 | - | 60.0 | - |
| J14 | front knee pin | 8 | 60.0 | - | 60.0 | - |
| J15 | damper top pin | 9 | 60.0 | - | 60.0 | - |
| J20 | deck screw x-149 | 5 | 60.0 | - | 60.0 | - |
| J20 | deck screw x-87 | 5 | 60.0 | - | 60.0 | - |
| J20 | deck screw x-26 | 5 | 60.0 | - | 60.0 | - |
| J20 | deck screw x36 | 5 | 60.0 | - | 60.0 | - |
| J20 | deck screw x97 | 5 | 60.0 | - | 60.0 | - |
| J20 | deck screw x159 | 5 | 60.0 | - | 60.0 | - |
| J24 | drive board screw x-15 y-40 | 2 | 60.0 | - | 25.1 | elec_shelf |
| J24 | drive board screw x-15 y+40 | 2 | 60.0 | - | 25.1 | elec_shelf |
| J24 | drive board screw x145 y-40 | 2 | 60.0 | - | 25.1 | elec_shelf |
| J24 | drive board screw x145 y+40 | 2 | 60.0 | - | 25.1 | elec_shelf |
| J25 | shelf screw x18 y-60 | 3 | 60.0 | - | 40.7 | deck |
| J25 | shelf screw x18 y+60 | 3 | 60.0 | - | 40.7 | deck |
| J25 | shelf screw x138 y-60 | 3 | 60.0 | - | 40.7 | deck |
| J25 | shelf screw x138 y+60 | 3 | 60.0 | - | 40.7 | deck |
| J25 | carrier screw x-5 y-40 | 3 | 60.0 | - | 29.1 | deck |
| J25 | carrier screw x-5 y+40 | 3 | 60.0 | - | 29.1 | deck |
| J25 | carrier screw x135 y-40 | 3 | 60.0 | - | 29.1 | deck |
| J25 | carrier screw x135 y+40 | 3 | 60.0 | - | 29.1 | deck |
| J26 | driver x75 screw -1-1 | 4 | 40.7 | drive_board | 40.7 | drive_board |
| J26 | driver x75 screw -1+1 | 4 | 55.5 | brain | 55.5 | brain |
| J26 | driver x75 screw +1-1 | 4 | 40.7 | drive_board | 40.7 | drive_board |
| J26 | driver x75 screw +1+1 | 4 | 39.5 | brain | 39.5 | brain |
| J26 | driver x125 screw -1-1 | 4 | 40.7 | drive_board | 40.7 | drive_board |
| J26 | driver x125 screw -1+1 | 4 | 39.5 | brain | 39.5 | brain |
| J26 | driver x125 screw +1-1 | 4 | 29.9 | standoffs_shelf | 29.9 | standoffs_shelf |
| J26 | driver x125 screw +1+1 | 4 | 60.0 | - | 60.0 | - |
| J21 | hatch thumb screw y+54 | 14 | 60.0 | - | 60.0 | - |
| J21 | hatch thumb screw y-54 | 14 | 60.0 | - | 60.0 | - |

## Service: what comes off first (Calculated from the access check)

| Joint | Remove first |
|---|---|
| J01 | deck |
| J01 | rocker_ring |
| J03 | front_ring |
| J04 | bogie |
| J04 | fast_bogie_J07 |
| J10 | hub_F |
| J10 | hub_M |
| J10 | hub_R |
| J10 | wheel_F |
| J10 | wheel_M |
| J10 | wheel_R |

## Bench sub-assemblies (from the CP-E4 access check)

| Joint | What | Why on the bench |
|---|---|---|
| J17 | differential bracket to deck | bracket screwed to the deck before the deck goes on: the brain carrier is under these screws afterwards |
| J16 | balance-bar pivot bolt | pivot bolt threadlocked into the tapped bracket on the bench; its nyloc on top of the bar is tightened at step 7 |
| J16 | rear arm root doubler | root doubler bolted to the rear arm on the bench: its heads face the tray wall once the arm is on the pivot |
| J16 | rocker tube joint | each arm's box tube is bolted between its sandwich plates on the bench, before the arm goes on the pivot: the inner heads face the tray wall afterwards |
| J16 | front_arm tube joint (countersunk) | as the rear arm: the front arm's tube joints are made up on the bench |
| J16 | bogie_m tube joint | as the rear arm: the bogie's tube joints are made up on the bench |
| J16 | bogie_f tube joint | as the rear arm: the bogie's tube joints are made up on the bench |
| J05 | bogie arm and inner ring to outer ring (countersunk) | the hub rings are doweled, bolted and bored on the bench, before the bogie goes on its bolt |
| J07 | corner head M to arm | the middle corner head is bolted to the bogie on the bench, before the bogie goes on: its nuts sit by the hollow pivot shaft's outer end afterwards |
| J38 | servo disc R to clamp | disc and clamp screwed together on the bench (D-051) |
| J38 | servo disc F to clamp | as the rear corner |
| J38 | servo disc R centre screw (comes with the servo) | through the clamp's 7 mm hole on the bench, before the servo goes over the kingpin |
| J38 | servo disc F centre screw (comes with the servo) | as the rear corner |
| J25 | brain carrier standoff, from below | standoffs screwed to the shelf on the bench: the drive board is under these screws once the shelf is in |

Every drawn screw (186 on the left side and the body) has a straight key path from its head, and every nut a nut-driver path, at its step (Calculated: `access_check.py`, table in `out/rover2_access.json`).

## Left / right part codes

| Code | Part | How it cannot go on wrong |
|---|---|---|
| E6-BLK-L / -R | Rocker bearing block | dowels pinned on assembly, so each block is side-matched |
| E6-RA-L / -R | Rear arm | head slot dowel at (+9, +10) on the right part, (+12, +7) on the left |
| E6-FA-L / -R | Front arm | hub dowels at 0 and 120 deg (left) / 0 and 240 deg (right) |
| E6-BG-L / -R | Bogie | head dowels as the rear arm; doubler clock dowel at 90 deg (left) / 210 deg (right) |
| E6-HD-R / -M / -F-L / -R | Corner heads | dowels follow their arm; the bend direction differs left and right |
| E6-KN-L / -R | Knuckles | cable arrow etched on the outer face; same part left and right, turned over |
| E6-DB-L / -R | Doublers | clock slot or dowels follow their arm |
| E6-SP-L / -R | Servo plate | mirror part: the servo body points to the robot's centre |

## Checks

| Check | Result |
|---|---|
| every_part_in_a_joint | OK |
| every_part_in_a_step | OK |
| head_clock_ok | OK |
| as5600_centring_ok | OK |
| servo_slot_takes_case_tol | OK |
| access_ok | OK |
| every_drawn_fastener_reachable | OK |
