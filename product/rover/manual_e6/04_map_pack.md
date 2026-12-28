# Chapter 4: add the map pack to the Explorer 6 (option)

**Draft: nobody has built this pack, and no real lidar has been tried.** What the map does was tested in the simulator only. The
robot works the same without it.

The map pack is a small module with a **lidar**: a turning laser that measures the distance to the walls, 10 times a second all
round. A laptop draws a map from it while **you** drive, and shows where the robot is. The robot does not drive itself.

> **The map is not a safety device.** The robot does not stop for anything that the lidar sees. The lidar looks out flat, about
> 32 cm above the floor: it misses feet, low boxes, stairs and glass. All [teaching rules](teaching_rules.md) stay as they are.

![The module on the robot, and taken apart](../map_img/map_module.png)

**Try it first without any parts.** In the simulator, `sim/sil/demo.py rooms` and the M key open the same map.

## 4.1 What you need

- The parts and cables: the pack's two lists, linked from [its technical page](../E6_MAP_PACK.md).
- A multimeter, a bench supply with a current limit, a pin crimper, a soldering iron, 1.5, 2 and 2.5 mm hex keys.
- A Windows laptop with this project set up as for the simulator demo.

**The lidar's laser is Class 1.** Leave its cover closed.

## 4.2 On the bench, before it goes on the robot

Do these in order. Stop at the first one that fails. The full table with pass limits is under "Bench checks" on the technical page.

1. **Find each wire of the lidar's cable with the meter.** Do not trust the colours. Pin 1 is Tx, 2 is PWM, 3 is GND, 4 is 5 V.
2. **Connect PWM to GND.** Then the lidar keeps its own speed.
3. **Test the regulator alone** at 12 V: it must give 4.8 to 5.2 V before the lidar is connected.
4. **Load the program,** with the small Wi-Fi board on USB:

   `pio run -d firmware -e map_module -t upload`

5. **Tell it the robot's Wi-Fi.** In its USB console (115200) type `wifi`, the robot's Wi-Fi name and its password. The board
   keeps them, so treat the module like a key to the robot.
6. **Power the whole module** from the bench supply at 12 V, limited to 1 A. The lidar starts to turn. The console must say about
   417 frames a second and `0 bad`. With a wall 1.00 m ahead of the lidar's middle it must say 980 to 1020 mm.

## 4.3 Fit it on the robot

**Main switch off, batteries out.**

**Once only,** the robot's own lead and the two nut strips:

1. Take the deck off. Put the two printed strips with their nuts under the front sensor holes.
2. Put the red lead's spade on the main switch's output, and the black lead's spade on terminal 85 of the relay socket. Both are
   piggy-back spades: the wires that were there stay.
3. Put the 1 A fuse in its holder under the battery hatch. Put the trim on the edge of the cable window.
4. Check with the meter: red to the switch's output, black to ground, no connection between them.

**Every time:**

1. Set the module on the deck with the arrow of the lidar **forward** and its cable to the rear, into the cable window.
2. Turn in the 4 screws (M3 x 12, with washers) through the ears and the deck.
3. Push the 2-way plug together in the cable window.
4. Lift each arm to its end by hand. Nothing may touch the module or its cable.

To take it off: main switch off, unplug, undo the 4 screws, put the cap on the robot's plug.

## 4.4 Your first map

1. Switch the robot on. The lidar turns after a few seconds.
2. Join the laptop to the robot's Wi-Fi. The phone stays joined too: **the phone drives, the laptop only listens.**
3. Start the map:

   `.venv/Scripts/python sim/e6_map_link.py --name classroom`

4. Wait until the window says `ok` for the lidar module and for the robot.
5. Drive slowly, straight to the middle of the room, then once round. Turn slowly at the doors.
6. Stop, click the map window and press **S** to save.
7. Next time: press **L**. If it says `NOT SURE`, drive a little until it is sure.

**Blue** is the robot with the map, **orange** is where the wheels alone say it is, **red** is what the lidar sees now. Black is a wall,
white is open floor, grey has not been seen.

A map of a home or a school shows its rooms. Ask before you share one.

## 4.5 What the window says, and what you do

| It says | It means | You do |
|---|---|---|
| `sure` | the lidar fits the map | drive on |
| `unsure along the arrow` | a plain corridor: it cannot tell how far along it is | drive on to a corner or a door |
| `LOST: does not fit the map` | somebody lifted the robot, or much has moved | stop, wait 3 seconds, then drive a little |
| `NOT SURE: drive a little` | more than one place fits | drive a little, turn slowly |
| `NOT FOUND: is the module on?` | nothing has come from the module | check the plug, the fuse, and that the lidar turns |
| `SILENT: no Wi-Fi data` | it did work before | go closer; check that the laptop is still on the robot's Wi-Fi |
| `module answers, but the lidar sends nothing` | the board works, the lidar does not | main switch off, check the lidar's plug |
| `ok, but its tilt is unknown: no drawing` | the robot has not levelled itself yet | let it stand still on a flat floor |

**After the red button** the module stays on and the map goes on. Do what the [what to do if...](what_to_do.md) page says, as without the pack.
**The main switch turns the module off.** Use it after the lesson: with only the module on, a full battery lasts about 17 hours.

## 4.6 What it cannot see

- **Anything lower than its beam:** feet, bags, thresholds, a step down.
- **Glass and mirrors.** It sees through a window, and a mirror looks like a second room.
- **Black walls** further than about 3 m, and light ones further than about 9.5 m (Assumption).
- **The floor and walls while it is tilted** more than 4 degrees: on a ramp it keeps its place but draws nothing.
- **Whether two equal rooms are the same room.** It should then say `NOT SURE`.
- **A slow, level carry by hand.** The simulator could not test that. After carrying the robot, look at whether the map still fits.

The robot runs shorter with the pack: about 4.6 instead of 6.2 hours (Calculated).
