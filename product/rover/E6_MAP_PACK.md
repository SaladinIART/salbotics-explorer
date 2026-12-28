# Explorer 6 map pack: the optional lidar (D-049)

**Simulated only. No lidar has been bought and no module exists.** The pack is an option: without it the robot, its parts lists and its tests
stay as they are. It only makes maps. **No safety function uses it:** a flat lidar misses feet and floor edges.

Plan and pass limits: [PLAN.md](PLAN.md), "Explorer 6 map pack". Done so far: CP-L1, the simulated lidar; CP-L2, the mapping core; CP-L3, the live map window;
CP-L4, save, load and finding its place; CP-L5, the proof runs. Next: the owner drives it and decides about the real module (CP-L6 to L10).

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

- The readings are taken from where the robot is, every 5 ms, so turning while it scans bends the picture, as in reality.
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

## The mapping core (CP-L2)

`sim/e6_map.py`: only numpy, no simulator in it, so the real module can use it later.

1. The wheels and gyro say how far the robot moved since the last turn of the lidar: the first guess.
2. The guess is pushed until the readings lie on the walls already mapped. A wall pushes only the way it faces.
3. Every 15 cm or 9 deg the turn is drawn: walls where readings end, open floor on the way there. Squares of 5 cm.

**What it says about itself:**

| State | Meaning |
|---|---|
| `ok` | the readings lie on the map and fix the position |
| `weak` | the walls do not fix one direction, as along a plain corridor: that part comes from the wheels only |
| `lost` | the readings contradict the map: the position comes from the wheels only and **nothing is drawn**. It takes 2 s that fit to end it |

Recorded drives with the real firmware driving, 18 to 28 m (Simulated, 2026-12-28):

| Drive | Wheels only, at the end | With the map, at the end | Largest on the way |
|---|---|---|---|
| Three rooms, 3 drives | 11-18 cm | 0-1 cm | 2 cm |
| Twin rooms | 4 cm | 0 cm | 1 cm |
| Corridor, 20 m | 6 cm | 0 cm | 2 cm |
| Corridor at 27 deg to the squares, wheels made 5 % and 3 deg/m wrong | 9.5 m | 3 cm | 23 cm, and it said `weak` |
| Three rooms, robot data 100 +-50 ms late, 2 drives | 11-22 cm | 3-5 cm | 6 cm; one said `lost` for 2.5 s without need |

These are trials, not the proof runs: the pass limits in PLAN.md are judged in CP-L5, on rooms and drives that were not used here.

**Two faults found and corrected here:**

- In a corridor at an angle to the squares, the squares' own steps held the robot back along the corridor: up to 17 cm wrong, shown as sure.
  Now a wall can only push the way it faces.
- Carried 4.5 m along a corridor, it drew a second end wall instead of saying `lost`. Now a few readings that end on open floor are enough there.

**Known limit:** carried along a plain corridor with no end in view, it cannot notice at once. It says `weak`, then `lost` when an end contradicts the map.

Speed on this laptop: about 6 ms to match a turn and 40 ms when it also draws; a turn takes 100 ms (Simulated).

## Drive and watch the map grow (CP-L3)

```powershell
.venv/Scripts/python sim/sil/demo.py rooms
```

| Key | What it does |
|---|---|
| M | the live map on or off, in a second window. From another scene it goes to `rooms` first |
| N | the next place to map: `rooms`, `twins`, `corridor` |
| S / L | save the map of this place / load it and look for the robot on it (CP-L4) |
| P | carry the robot to a random free spot; its wheels notice nothing |
| Arrows and the rest | as in the demo without the map; they also work while the map window is in front |

- **Blue:** the robot and its path with the map. **Orange:** where the wheels and gyro alone say it is. **Red dots:** the lidar's last turn.
- **Black** is a wall, **white** open floor, **grey** not seen yet.
- The text says how sure it is: `sure`, `unsure along the arrow`, `LOST` or `NOT SURE: drive a little`. The two errors are known only because this is a simulator.
- M off and on, Backspace or a new scene starts a new map; save it first if you want to keep it.

The map runs as a program of its own beside the simulator, so a slow picture cannot slow the robot down. On this laptop, busy with other programs, the
simulator ran at 0.98 of real time with the map and 0.99 without (12 s each, 2026-12-28). In one program with the map it was 0.49.

## Save, load, find its place (CP-L4)

**Try it:** M, drive through the rooms, S, stop, P, L. If it says `NOT SURE`, drive a little.

The map goes into one file a scene, `sim/sil/maps/<scene>.npz`, only on this computer. A map is not saved while the robot is lost or searching.

How it finds its place (`Finder` in `sim/e6_map.py`):

1. It compares one turn of the lidar with every spot (15 cm apart) and heading (5 deg apart) on the open floor, about 1 s of computing.
2. It keeps every place that fits. The window shows each as a red outline.
3. As the robot drives, each place moves with it and is compared again. A place is out only when a look **clearly** contradicts it.
4. When one place is left and at least 85 % of the readings agree, it searches once more and only then says `sure`.

If the robot is lost for 3 s, it searches in the same way.

**Results so far (Simulated, 2026-12-28; trials, not the proof runs):**

| Case | Right | Not sure | Wrong but shown as sure |
|---|---|---|---|
| Three rooms, put at random spots, real firmware driving | 32 (19 at the first look, the rest within 13 s of driving) | 0 | **0** |
| Three rooms, up to 40 looks on a made-up walk | 34 | 0 | **0** |
| The same with three pieces of furniture moved up to 60 cm | 46 | 2 | **0** |
| Twin rooms with three pieces moved | 2 | 10 | **0** |
| Plain corridor | 0 | 5 | **0** |

**A fault found and corrected:** the first rule added up small differences between places. With furniture moved it was wrong 2 times in 8 on one map, and
sure of it: the wrong end of a room fitted up to 94 %, the right place 77 to 90 %. Small differences now never count.

**Known limits, on purpose:**

- A room that looks almost the same when turned round stays `NOT SURE`, even when the right place fits 100 % and the wrong one 88 %. Moved furniture can
  cost the right place that much, so the robot does not decide. A door to a different room or hall settles it.
- If things are moved while the robot is away and the rooms look alike, it may stay `NOT SURE` for good.

## Proof runs (CP-L5)

All Simulated, 2026-12-28, the real firmware driving, in places that the development did not use: another flat, other twin rooms, another corridor, a ramp
under a ceiling. The limits stood in `PLAN.md` before the first run and were not changed. Every try is in `sim/out/e6_map_proof.json`.

| Case | Limit | Result | |
|---|---|---|---|
| 23 m drive through a furnished flat, 5 runs, the flat at 5 angles | end 5 cm and 3 deg; 15 cm on the way | end 2.1 cm and 0.13 deg at most; 2.9 cm on the way (wheels only: 10 to 19 cm at the end) | pass |
| Load the map, start anywhere, 50 tries | right or "not sure", never wrong | 50 right, 0 not sure, **0 wrong** | pass |
| Two rooms that look the same, 12 tries | "not sure" until something different is in view | "not sure" in the room every time; 11 right in the hall, 1 still not sure at the end, 0 wrong | pass |
| Plain corridor of 30 m, 6 runs | not sure how far along, or within 15 cm | 5.7 cm at most while sure. **Failed at first, see below** | pass, second round |
| Three pieces of furniture moved 0.3 to 0.8 m, 20 tries | right or "not sure" | 18 right, 2 not sure, 0 wrong | pass |
| Over a ramp of 12 and of 20 deg and back, 2 runs | the map is not spoiled | no false wall square; 2.5 cm off at the end | pass |
| Demo without the map pack | today's tests pass unchanged | they do | pass |

**What failed first:** the map covers 20 m each way from where it starts. In the long corridor the robot drove past that edge and the map program
stopped with an error (3 of 3 runs that went so far). Now it ignores what lies beyond the edge. After this change the whole set was run again; the numbers
above are from that second round.

**What the runs taught:**

- **On a ramp it says `LOST`, then `NOT SURE`, until it is level again.** The flat beam then sees the floor and the ramp instead of the walls. It
  draws nothing meanwhile and finds its place again at the bottom.
- The ramp runs do **not** prove that the rule "do not draw while tilted" is needed: a control without that rule drew no false wall either, because the robot was already lost.
- **Past 20 m from the start there is no map.** In the plain corridor the robot then stays `NOT SURE`, also after it comes back.

Two mistakes of the test program itself were corrected before these numbers: the robot had started inside a wall, and the first ramp route turned right beside the platform.

## Rooms to map

- **`rooms`:** three furnished rooms on a hall, about 8 x 7 m.
- **`twins`:** two rooms that look the same from inside. The robot must say "not sure" there.
- **`corridor`:** 20 m long and plain. A lidar cannot tell how far along it is in the middle.

## Checked

`base_station/tests/test_e6_map_proof.py`: judges the saved proof runs against the limits again, and fails on one wrong place or one crash.

`base_station/tests/test_e6_lidar.py`: distances to a wall and to the floor when tilted, against hand sums; turning while it scans; the error's size;
black and far walls lost; nothing of the robot in view while the knees move; and **the robot drives exactly the same with and without the lidar.**

`base_station/tests/test_e6_map.py`: made-up rooms from sums only: bad wheels corrected, the map against the true walls, the distance field against a
plain count, weak only along a corridor, lost when carried away and found again when put back, nothing drawn while tilted, and speed. Also saving
and loading, finding its place, twin rooms, another building, moved furniture, and damaged files.

`base_station/tests/test_e6_map_window.py`: the map grows while the demo drives, the picture shows what it should, a new scene starts a new map, off is off, and
the robot drives the same with the map on. The second window itself was checked by hand (keys, closing), not in the automatic tests.
