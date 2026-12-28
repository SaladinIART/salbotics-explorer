# Explorer 6 map pack: the optional lidar (D-049)

**Simulated only. No lidar has been bought and no module exists.** The pack is an option: without it the robot, its parts lists and its tests
stay as they are. It only makes maps. **No safety function uses it:** a flat lidar misses feet and floor edges.

Plan and pass limits: [PLAN.md](PLAN.md), "Explorer 6 map pack". Done so far: CP-L1, the simulated lidar. There is no map yet (CP-L2).

## The simulated lidar (CP-L1)

`sim/e6_lidar.py`. Off by default; `SilRobot(room("rooms"), lidar=True)` turns it on. Design basis: the LDROBOT D500.

| Input | Value | Label |
|---|---|---|
| Range | 0.03-12 m | Supplier-published |
| Readings | 5000 a second, 10 turns a second: 500 a turn, 0.72 deg apart | Supplier-published; Calculated |
| Error | +/-10 mm to 0.5 m, +/-20 mm to 2 m, +/-30 mm to 12 m | Supplier-published; that it means 2.7 sigma, half of it fixed, is an Assumption |
| Dark and grazing walls | lost earlier: a black wall square on at about 3 m, a painted one at about 9.5 m | Assumption (reflectances 0.05 and 0.5) |
| Direction | clockwise from above | Assumption: check on the real unit |
| Place | on the deck's front sensor holes, x 150 mm, beam 320 mm above the body frame | Design |

- Each reading is taken from where the robot is in that millisecond, so turning while it scans bends the picture, as in reality.
- The beam can also hit the robot's own arms, and the floor when the robot tilts.
- **Not in the model:** the module's mass, glass, mirrors, sunlight, vibration and Wi-Fi.

## Why the beam is at 320 mm

The largest part of the turn covered by the robot itself (Simulated, 2026-12-28):

| Beam height | Knees moved to both ends | Stones | Flat, ramp, kerb |
|---|---|---|---|
| 290 mm | 37 deg | 8 deg | 0 |
| 300 mm | 11.5 deg | 0 | 0 |
| 310 mm and more | 0 | 0 | 0 |

320 mm leaves 10 mm to spare. CP-L7 checks it again with the CAD.

## Rooms to map

- **`rooms`:** three furnished rooms on a hall, about 8 x 7 m.
- **`twins`:** two rooms that look the same from inside. The robot must say "not sure" there.
- **`corridor`:** 20 m long and plain. A lidar cannot tell how far along it is in the middle.

## Checked

`base_station/tests/test_e6_lidar.py`: distances to a wall and to the floor when tilted, against hand sums; turning while it scans; the error's size;
black and far walls lost; nothing of the robot in view while the knees move; and **the robot drives exactly the same with and without the lidar.**
