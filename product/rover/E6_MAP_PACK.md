# Explorer 6 map pack: the optional lidar (D-049)

**No lidar has been bought and no module exists: everything here is Simulated or on paper.** The pack is an option: without it the robot, its parts lists and its tests
stay as they are. It only makes maps. **No safety function uses it:** a flat lidar misses feet and floor edges.

Plan and pass limits: [PLAN.md](PLAN.md), "Explorer 6 map pack". Done so far: CP-L1, the simulated lidar; CP-L2, the mapping core; CP-L3, the live map window;
CP-L4, save, load and finding its place; CP-L5, the proof runs, and the owner's own drive;
CP-L6, the module's electronics on paper; CP-L7, its CAD; CP-L8, its cable and parts list; CP-L9, its program and
the laptop's side; CP-L10, the manual chapter and the bench checks.
**For the person who fits and uses it:** [manual chapter 4](manual_e6/04_map_pack.md).
**The pack's own lists:** [parts](e6_map_module_bom.csv), [cables and pins](e6_map_module_cables.csv).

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

320 mm leaves 10 mm to spare. CP-L7 checked it again with the CAD: [below](#the-modules-cad-cp-l7).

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

**A third fault, found on 2026-12-28 while testing the autosave:** a robot lifted **while the map had only just begun** could draw the new place onto the old map
and call it `sure`, 4 m off. Most of what it saw there was not mapped yet, so little contradicted the map. The proof runs had only put it down on finished maps.
Now a sudden fall counts as "someone lifted it": from one turn to the next (0.1 s) the share of readings that fit falls by more than 0.15, or the share on known ground
by more than 0.25. In the healthy drives measured these fell by 0.01 and 0.06 at most.

| Lifted at random while mapping (Simulated) | Lifts | Wrong but shown as sure |
|---|---|---|
| Before | 180, 60 of them on a map just begun | 1, and one more in a test |
| After | 180, 150 of them on a map just begun | **0** |

The simulator puts the robot down in an instant. A slow, level carry by hand is not simulated: try it on the real one.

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
| S / L | save the map of this place / load the newest one and look for the robot on it (CP-L4). It also saves itself, see below |
| P | carry the robot to a random free spot; its wheels notice nothing |
| Arrows and the rest | as in the demo without the map; they also work while the map window is in front |

- **Blue:** the robot and its path with the map. **Orange:** where the wheels and gyro alone say it is. **Red dots:** the lidar's last turn.
- **Black** is a wall, **white** open floor, **grey** not seen yet.
- The text says how sure it is: `sure`, `unsure along the arrow`, `LOST` or `NOT SURE: drive a little`. The two errors are known only because this is a simulator.
- M off and on, Backspace or a new scene starts a new map. The old one was saved by itself, up to its last 5 to 10 s.

The map runs as a program of its own beside the simulator, so a slow picture cannot slow the robot down. On this laptop, busy with other programs, the
simulator ran at 0.98 of real time with the map and 0.99 without (12 s each, 2026-12-28). In one program with the map it was 0.49.

## Save, load, find its place (CP-L4)

**Try it:** M, drive through the rooms, S, stop, P, L. If it says `NOT SURE`, drive a little.

The map goes into one file a scene, `sim/sil/maps/<scene>.npz`, only on this computer. A map is not saved while the robot is lost or searching.

**It also saves itself** (Owner, 2026-12-28), every 5 s while it is `sure`, as `<scene>.auto.npz` beside your own file:

- **Next start:** the window says `there is one from last time: L loads it`. It loads nothing by itself. L takes the newest of the two files, and the other one if that cannot be read.
- **A copy counts only when the robot was sure for 5 s after it.** A map can be spoiled before the robot notices. So a crash costs the last 5 to 10 s of mapping.
- **It never touches the map you saved with S**, and a map just begun does not replace a bigger one from last time.
- In a plain corridor (`unsure along the arrow`) it waits; S still works there.
- **Checked by hand:** the map program was killed in the middle of a drive. After a new start and L, the robot was sure of its place within 0.5 s of turning, 0.3 cm off (Simulated).

**After an e-stop there is nothing to load.** Only the motors lose power; the map goes on while the robot coasts. Pressed at 0.45 m/s, twice: it coasted 19 cm, stayed
`sure`, and was 1.0 cm off at most (Simulated). It then drives on after RESET and `reset`, which a person must still do. An SD card was considered and left out: the
laptop does the mapping, one map takes about 20 kB, and a card is one more part that can fail.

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
| 23 m drive through a furnished flat, 5 runs, the flat at 5 angles | end 5 cm and 3 deg; 15 cm on the way | end 2.1 cm and 0.12 deg at most; 3.0 cm on the way (wheels only: 9 to 16 cm at the end) | pass |
| Load the map, start anywhere, 50 tries | right or "not sure", never wrong | 50 right, 0 not sure, **0 wrong** | pass |
| Two rooms that look the same, 12 tries | "not sure" until something different is in view | "not sure" in the room every time; 11 right in the hall, 1 still not sure at the end, 0 wrong | pass |
| Plain corridor of 30 m, 6 runs | not sure how far along, or within 15 cm | 5.3 cm at most while sure. **Failed at first, see below** | pass since the second round |
| Three pieces of furniture moved 0.3 to 0.8 m, 20 tries | right or "not sure" | 17 right, 3 not sure, 0 wrong | pass |
| Over a ramp of 12 and of 20 deg and back, 2 runs | the map is not spoiled | no false wall square; 2.5 cm off at the end | pass |
| Demo without the map pack | today's tests pass unchanged | they do | pass |

**What failed first:** the map covers 20 m each way from where it starts. In the long corridor the robot drove past that edge and the map program
stopped with an error (3 of 3 runs that went so far). Now it ignores what lies beyond the edge. After this change the whole set was run again.

**The numbers above are from a third round** the same evening, after two more changes: the false "Stuck" stops were gone, and the map notices a lift
(see the third fault above). The limits stayed the same. The second round differed little: 2.9 cm on the way, 5.7 cm in the corridor, 18 right and 2 not sure with
moved furniture.

**What the runs taught:**

- **On a ramp it says `LOST`, then `NOT SURE`, until it is level again.** The flat beam then sees the floor and the ramp instead of the walls. It
  draws nothing meanwhile and finds its place again at the bottom.
- The ramp runs do **not** prove that the rule "do not draw while tilted" is needed: a control without that rule drew no false wall either, because the robot was already lost.
- **Past 20 m from the start there is no map.** In the plain corridor the robot then stays `NOT SURE`, also after it comes back.

Two mistakes of the test program itself were corrected before these numbers: the robot had started inside a wall, and the first ramp route turned right beside the platform.

## The module's electronics (CP-L6)

**On paper only. Nothing is bought or measured.** Source and checks: `product/rover/e6_map_module.py`, which writes `e6_map_module.json`.

```
motor pack + -- main switch (20 A DC) --+-- K1 contact 30-87 -- drive board        (as before)
                                        +-- F2 1 A -- e-stop circuit               (as before)
                                        +-- FM 1 A -- plug -- D1 -- regulator 5 V --+-- lidar (5 V, GND)
                                                                                    +-- D2 -- Wi-Fi board (5V pin)
```

| Part | Choice | Why |
|---|---|---|
| Lidar | LDROBOT D500 kit (STL-19P), Class 1 laser | the one the simulator copies. **Its speed pin (PWM) must be tied to GND:** it then turns by itself, 10 turns a second (Supplier-published, the maker's datasheet; the seller's wiki says it may stay open, and so did this page at first) |
| Wi-Fi board | Seeed XIAO ESP32-S3, 21 x 17.8 mm, plug-in antenna | a test program with Wi-Fi and the lidar's serial speed was built for it on this laptop, with nothing downloaded. The cheaper ESP32-C3 boards need another compiler |
| Regulator | Pololu D24V10F5, 5 V 1 A | protects itself against overload and heat, but not against a reversed supply: hence D1 |
| Fuse FM | 1 A inline blade fuse | the same as F2, so one spare fits both |
| D1, D2, capacitor | two 1N5819, 47 uF 50 V | D2: the board's maker asks for a diode before its 5V pin. Capacitor: the regulator's maker asks for one with long leads |

**Where the power comes from:** the main switch's output, before the e-stop relay K1.

- **Not the control pack:** its fuse F4 is already close to its limit with the floor sensors, and a fault in an option must not restart the brain.
- **Not after K1:** the module would lose its place at every e-stop, and would share the motors' noisy supply.
- **Not a power bank** (Owner): more weight up high and one more thing to charge. It is still the quickest way to try a lidar on the bench.

**At an e-stop the module stays on** (Owner, 2026-12-28), like the brain: the map goes on while the robot coasts. **The main switch turns it off.**
It does not go round the e-stop: K1 still opens the only way from the pack to the motors, and no wire of the module touches the coil circuit's nodes A and B.

| If this fails | Then | Label |
|---|---|---|
| Short in the module or its cable | FM blows. If the supply dips first, K1 drops: motors off, RESET needed | Design |
| Plug put in the wrong way round | the plug is keyed; if it is wired wrongly, D1 blocks | Design |
| USB cable in the Wi-Fi board while the robot is on | D2 keeps USB and the regulator apart | Supplier-published |
| The coils' ground wire breaks (the module shares it) | the coils and the module both lose their return: motors off | Design |
| The regulator fails and passes the pack's voltage | the lidar and the board may die; nothing of the robot is on that side | Design |
| Lidar or Wi-Fi stops | the map stops. The robot drives and stops as without the pack | Design |

| Sum | Value | Label |
|---|---|---|
| Taken from the pack, on average | 2.54 W, 0.23 A | Calculated |
| The most it can take (regulator at its limit, pack empty) | 0.73 A | Calculated |
| Running time of the robot | 4.6 h instead of 6.2 h | Calculated; the pack's 5 Ah and the driving are Assumptions |
| Parked with only the module on | 17 h: switch it off after use | Calculated |

| Rating check | Has | Needs |
|---|---|---|
| Regulator output against the worst moment | 1.0 A | 0.95 A |
| Regulator input with an empty pack | 8.55 V | 5.8 V |
| Regulator input against a full pack | 36.0 V | 12.6 V |
| Fuse FM against the most the module can take | 1.0 A | 0.91 A |
| 24 AWG wire against fuse FM | 2.0 A | 1.0 A |
| Diode D1 against the most the module can take | 1.0 A | 0.73 A |
| Main switch and pack fuse limit against motors, coils and module | 20.0 A | 18.91 A |

**The thinnest margin is the regulator:** 0.95 of 1.0 A, because the lidar's maker does not say what it takes while it starts. The 0.6 A used here is an
Assumption. The module's program (CP-L9) switches Wi-Fi on only once the lidar turns, so that the two peaks do not meet.

**Wi-Fi:** the module and the laptop both join the robot's own hotspot, so nothing in the robot's firmware changes. About 18 kB and 20 packets a second
(Calculated). **This is the open risk:** these packets pass through the brain's radio, which also carries the phone's drive commands. If that link suffers,
the robot stops by itself within 0.3 s, so the risk is needless stops, not danger. The hotspot takes 4 guests; module and laptop use 2.
If the bench shows stops, the module gets a hotspot of its own.

**To measure first on the real parts:** the lidar's starting current; the 5 V while it starts; drive by phone for 10 minutes with the module sending, and count the stops.

## The module's CAD (CP-L7)

![The module on the robot, and taken apart](map_img/map_module.png)

`cad/rover/build_map_module.py` draws it on the robot's own CAD and checks it; `cad/rover/render_map_module.py` makes the picture. Nothing has been
printed or fitted. All numbers are Calculated unless marked.

**What it is.** A printed base with two ears, a printed housing with the lidar on its roof, and two printed nut strips under the deck. Four M3 screws
go into holes the deck already has (x 140 and 160 mm, y +-60 mm), so the robot isn't changed. It stands 57 x 134 x 81 mm on the deck.
Plastic, because a metal box would shut in the Wi-Fi board's antenna. The housing is screwed to the base from below, so the electronics can only be reached
with the module off the robot. The cable leaves at the back, straight into the deck's cable window. The nut strips stay under the deck once fitted; the
first time, they go in with the deck off.

| Question | Result |
|---|---|
| Touches anything, standing still? | No. Nearest part in the body: 7.9 mm |
| Touches anything that moves? | No, in 315 poses over the whole travel. Nearest: 46.8 mm |
| Cable window, battery hatch, hand on the e-stop | All free |
| Lidar's view, level ground, body low to high | All round |
| Lidar's view, bogies turned as on the 150 mm kerb | All round |
| Weight | 177 g (lidar 45 g Supplier-published; electronics, cable and screws 64 g Assumption) |
| Centre of mass | 157.4 to 159.2 mm high |
| Tips over at | 56.9 deg |
| Ears in a 3 g drop | 2.2 MPa, printed PETG bears about 40 (Assumption) |

**Tipping:** the smallest angle goes from 57.0 deg to 56.9 deg, so the module hardly changes how the robot stands.

**Where the arms do get in the way.** With the knees high *and* the bogies turned far, or the two sides twisted against each other, an arm and its servo
rise into the beam: at worst 57 deg of the turn for one side. They are then 16 to 27 cm from the lidar. The map ignores everything nearer than
20 cm, so part of such an arm could be drawn as a wall. That doesn't happen on a floor, a ramp or the kerb at drive height. The laptop's side (CP-L9)
leaves the robot's own shape out.

**To check on real parts:** the lidar's hole pattern against the drawing (its maker gives +-0.2 mm), how warm the housing gets (about 1 W inside), and whether
the printed roof is stiff enough. Screws into the lidar are M2 with nuts.

## The module's cable and parts list (CP-L8)

Its own files; the base robot's lists don't change: `e6_map_module_bom.csv` (parts, prices, links), `e6_map_module_cables.csv` (pins, lengths), written and
checked by `e6_map_module_kit.py`. The route is checked on the CAD by `cad/rover/map_module_route.py`. **Nothing is bought, crimped or laid.**

| Piece | Pin | Signal | Colour | Cut, mm | From | To |
|---|---|---|---|---|---|---|
| robot lead | 1 | PACK+ to FM | red | 50 | main switch's output tab (piggy-back spade) | fuse FM 1 A, holder |
| robot lead | 1 | PACK+ fused | red | 360 | fuse FM 1 A, holder | 2-way receptacle pin 1 |
| robot lead | 2 | GND | black | 440 | relay K1 socket, 85 (piggy-back spade) | 2-way receptacle pin 2 |
| module lead | 1 | PACK+ fused | red | 140 | 2-way plug pin 1 | D1, then the regulator's VIN |
| module lead | 2 | GND | black | 140 | 2-way plug pin 2 | regulator's GND |
| kit cable | 1 | Tx | check with a meter | - | lidar socket pin 1 | Wi-Fi board D7 (RX) |
| kit cable | 2 | PWM | check with a meter | - | lidar socket pin 2 | GND |
| kit cable | 3 | GND | check with a meter | - | lidar socket pin 3 | regulator's GND |
| kit cable | 4 | P5V | check with a meter | - | lidar socket pin 4 | regulator's 5 V |

Lengths are Calculated; wire is 24 AWG. The kit's cable has no published colours: find each wire with a meter first. **Pin 2 (PWM) goes to GND.**

- **The plug can't go into a wrong socket.** It has 2 ways; the robot's other inline plugs have 3 to 6 (Design). The robot's half has the sockets, so no
  live pin is bare.
- **Taking the module off:** main switch off, unplug it in the cable window, undo 4 screws. The robot's lead stays, with a cap on it.
- **Fitting the robot's lead once:** two piggy-back spades, on the main switch's output and on relay K1's terminal 85. Nothing is cut or soldered.
- **The fuse sits under the battery hatch,** within 50 mm of the switch. The batteries still lift out past the cable.
- **Nearest part along the route:** 2.9 mm, the fuse holder beside the battery tray's handle (Calculated; the holder's size is an Assumption).
- The edge of the cable window gets a trim, so the sheet metal can't cut the wires.

**Screws:** 4 x M3 x 12 with washers into self-locking nuts in the strips; 4 x M3 x 8 from below into inserts in the housing; 3 x M2 x 8 for the lidar; 4 x M2.5 x 6
for the board. For the self-locking nuts the strips became 6 mm thick instead of 4, and the CAD check was run again.

**Parts cost: about RM 533** (estimated, reported, not a limit). The lidar is RM 394 of it. 91 % of the sum has a price seen in a listing on 2026-12-28; the rest is
an Assumption, marked line by line. Foreign shipping and import tax are not in it.

**Check before ordering:** the two plug part numbers, the thickness of the lidar's ears (the M2 screws assume 3 mm), and today's prices.

## The module's program and the laptop's side (CP-L9)

**Built and tested with made-up data. Never tried on a real lidar, board or Wi-Fi.**

```mermaid
flowchart LR
  L[Lidar] -- "serial, 5000 readings a second" --> M[Module's Wi-Fi board]
  M -- "20 packets a second" --> H((Robot's hotspot))
  R[Robot's brain] -- "position and tilt, 10 a second" --> H
  H --> P[Laptop: map window]
```

| Part | File |
|---|---|
| The module's logic, no hardware in it | `firmware/lib/rover_core/src/map_module.h` |
| The module's program | `firmware/map_module/main.cpp` |
| The laptop's side | `sim/e6_map_link.py` |
| The check of the whole way | `sim/sil/e6_map_link_checks.py`, results in `sim/out/e6_map_link.json` |

**Nothing in the robot's firmware changed.** The laptop joins as one more guest and reads the data that every phone's dashboard gets. It sends the robot
only the request to listen and answers to its "are you there" signals. The robot gives control to a phone that sends a command; this program has no way to send one.

**Putting it to use, once the parts exist**

1. Build and load the program with the board on USB: `pio run -d firmware -e map_module -t upload`.
2. In its USB console (115200) type `wifi <the robot's hotspot> <its password>`. The board keeps it and never shows it again. Every 5 s the console
   says what works: lidar, Wi-Fi, laptop.
3. Join the laptop to the robot's Wi-Fi and start the map. It finds the module by itself:

```powershell
.venv/Scripts/python sim/e6_map_link.py --name home
```

S saves the map, L loads it, closing the window ends. It also saves itself. Maps stay on the laptop and out of git, because a map of a home is private.

**What it does when something goes wrong**

| Trouble | What happens |
|---|---|
| Broken serial bytes | every 47-byte frame has a check sum; a wrong one is dropped, the next one is found again |
| A packet comes late, twice or in the wrong order | put in order by its number; a missing one is waited for 120 ms |
| A packet is lost | that turn of the lidar is not used if less than 70 % of it arrived |
| Three clocks that know nothing of each other | a packet can only be late, never early: the quickest one of the last 30 s sets each clock |
| The robot's data stop | no turn is placed on the map by guessing; the window says SILENT |
| The robot or the module is switched off and on, or `pose zero` | the position goes on from where it was |
| The robot does not know its tilt yet | it follows its place but draws nothing, as the beam may see the floor |
| One of the robot's arms is in the beam | left out: what lies 2 to 36 cm ahead of the robot's middle and at most 33 cm to its side is not a wall (measured on the CAD) |
| The lidar never starts | Wi-Fi goes on after 10 s anyway, and the window says that the lidar sends nothing |

**The check of the whole way.** One simulated drive through a flat (three rooms) was recorded, turned into the lidar's serial bytes, and sent through the module's real program logic,
a made-up Wi-Fi and the real laptop program. The robot's messages were written by its real code. Limits as for the map itself, set before the runs:
at most 5 cm and 3 deg at the end, 15 cm on the way.

| Case (Simulated) | End | Worst on the way |
|---|---|---|
| good Wi-Fi | 0.1 cm | 0.9 cm |
| busy Wi-Fi: 5 % lost, 25 ms late (worst of 3) | 0.5 cm | 1.2 cm |
| broken serial bytes: 2 % of frames | 0.2 cm | 0.8 cm |
| module starts again | 0.1 cm | 0.9 cm |
| arms in the way half of the time | 0.2 cm | 0.9 cm |
| no Wi-Fi for 4 s | 0.2 cm | 0.8 cm |
| robot starts again | 0.1 cm | 0.9 cm |
| bad Wi-Fi: 30 % lost, 60 ms late (worst of 3) | 0.5 cm | 1.8 cm |

At 30 % loss only half of the turns are used, and the map still holds. The Wi-Fi figures are Assumptions; nobody has measured this hotspot.

**Found on the way:** the first version used turns of which only 40 % had arrived. In 2 of 5 runs with a poor Wi-Fi the map then began with half a turn, got lost early
and hardly found itself again. It never claimed a wrong place. Hence the 70 %, and a wait for the first 10 packets so that the clocks are steady.

**Assumptions to check on the first real unit**

- **The lidar's data format.** From the maker's open driver ([lipkg.h](https://github.com/ldrobotSensorTeam/ldlidar_stl_sdk/blob/master/ldlidar_driver/include/dataprocess/lipkg.h),
  [lipkg.cpp](https://github.com/ldrobotSensorTeam/ldlidar_stl_sdk/blob/master/ldlidar_driver/src/dataprocess/lipkg.cpp)), which names the sister models
  LD06 and LD19, not the STL-19P. That the low byte comes first and distances are in mm is not stated there. First test: a wall at a measured 1 m.
- **Guests of the hotspot can reach each other.** If not, the module needs a hotspot of its own.
- **The robot still drives well** with the module sending: the 10-minute test above.
- Readings with a weak echo are used like all others; the maker gives no limit.

## Bench checks for the real module (CP-L10)

**None of these has been done.** In this order; stop at the first one that fails. The robot is not needed before MP7.

| # | Check | How | Pass | From | Measured |
|---|---|---|---|---|---|
| MP1 | Wiring | meter, no power: each pin of the lidar's cable; PWM to GND; plug polarity | as `e6_map_module_cables.csv`; no short from supply to ground | Design | |
| MP2 | Regulator alone | bench supply 12 V, limit 0.2 A, nothing connected behind it | 4.8 to 5.2 V | Design | |
| MP3 | Lidar's starting current | 5 V bench supply, limit 1 A, 5 starts, peak on an oscilloscope or a peak-hold meter | 0.6 A at most; more: do the sums of CP-L6 again before going on | Assumption | |
| MP4 | 5 V while everything starts | whole module at 12 V, 5 starts, lowest value at the lidar's plug | 4.5 V or more | Supplier-published | |
| MP5 | Data format | module's USB console for 1 min | 417 frames/s within 2 %, 0 bad | Calculated; format from the sister models | |
| MP6 | Distance and direction | a wall at 1.00 m ahead by tape, then a box on the robot's **left** | 0.98 to 1.02 m; the box is on the left | Supplier-published | |
| MP7 | Red button | module fitted, wheels in the air, drive, press it | motors off, the module goes on; nothing moves before RESET and `reset` | Design | |
| MP8 | Drive while it sends | phone drives, laptop maps, 10 min on a clear floor | no stop for a lost phone; every stop is written down with its message | Design | |
| MP9 | Arms | knees up and down, corners turned fully, on a flat floor | no wall drawn beside the robot | Calculated on the CAD | |
| MP10 | Back to the mark | tape mark, once round a furnished room, back to the mark | the blue robot is within 10 cm of its start (the bar shows 1 m) | Simulated: 2 cm | |
| MP11 | Carried by hand | lift it with a finished map, carry it 2 m slowly and level, set it down | `LOST` or `NOT SURE`, then the right place; **never `sure` at a wrong place** | not simulated | |
| MP12 | Warmth | 30 min on, in the housing, room at 25 C | under 45 C at the lidar | Supplier-published | |

**MP6 is a real check of a guess:** the byte order, the millimetres and the turning direction all come from the maker's driver for sister models. The module's
USB console prints the distance straight ahead every 5 s; measure from the lidar's middle. For the direction, look at the red dots in the map window.
If MP8 fails, the module gets a hotspot of its own, as noted in CP-L6.

## Rooms to map

- **`rooms`:** three furnished rooms on a hall, about 8 x 7 m.
- **`twins`:** two rooms that look the same from inside. The robot must say "not sure" there.
- **`corridor`:** 20 m long and plain. A lidar cannot tell how far along it is in the middle.

## Checked

`firmware/test/test_map_module`: the check sum against the maker's table, every single broken byte noticed, packets, one laptop at a time, when Wi-Fi may start.

`base_station/tests/test_e6_map_link.py`: lost, late, doubled and swapped packets, clocks, restarts, the robot's arms against the CAD, the whole way in short, and
real sockets on one computer, where the robot's side was told nothing. It also judges the saved check again.

`base_station/tests/test_e6_map_module.py`: the module's ratings pass and this page says what the script says; the tap is before K1 and off the coil circuit; the base robot's lists have none of it.

`base_station/tests/test_e6_map_proof.py`: judges the saved proof runs against the limits again, and fails on one wrong place or one crash.

`base_station/tests/test_e6_lidar.py`: distances to a wall and to the floor when tilted, against hand sums; turning while it scans; the error's size;
black and far walls lost; nothing of the robot in view while the knees move; and **the robot drives exactly the same with and without the lidar.**

`base_station/tests/test_e6_map.py`: made-up rooms from sums only: bad wheels corrected, the map against the true walls, the distance field against a
plain count, weak only along a corridor, lost when carried away and found again when put back, nothing drawn while tilted, and speed. Also saving
and loading, finding its place, twin rooms, another building, moved furniture, and damaged files.

`base_station/tests/test_e6_map_window.py`: the map grows while the demo drives, the picture shows what it should, a new scene starts a new map, off is off, and
the robot drives the same with the map on. The autosave: a new start after a crash, a robot lifted while mapping, a small map beside a big one, your own file untouched,
a broken file, a full disk. The second window itself was checked by hand (keys, closing), not in the automatic tests.
