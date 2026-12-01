# Chapter 3: wiring the Salbotics Explorer 6

**Draft: nobody has wired an Explorer 6 yet.** The lengths are Calculated from the CAD, over the full travel of every joint.

**Tools:** a pin crimper, wire cutters and strippers, a soldering iron, a heat gun, a multimeter, 2 and 2.5 mm keys.

## 3.1 How the cables run

Each device on an arm has one cable. It follows the arm, goes in through the hollow pivot shaft in one piece, and ends in an inline
plug on the bracket beside the battery tray. A short tail runs on to the boards.

![The left side's cables](img/e6_routes.png)

At the end of the shaft the cables bend over the rubber grommet side by side, in one layer. The four cables of the rear arm go back
behind the front arm's hub. The four cables of the front arm go down and forward under the front arm, then across the bogie's
axis. The right side is the mirror image, without the home switch.

## 3.2 The plugs

Each side's arm cables run through its hollow pivot shaft, in one piece, to the bracket
beside the battery tray. There each ends in a latching 3 mm pitch plug, and a short tail runs on to the boards. Every kind of cable
has its own size of plug (the design intends that no two kinds fit each other: check this on your parts):

| Cable | Plug | Pins in order |
|---|---|---|
| Wheel motor and encoder (3 a side) | 6-way, two rows | M+, M-, encoder GND, encoder 5 V, encoder A, encoder B |
| Steering servo (2 a side) | 3-way | GND, 6 V, signal |
| Knee actuator (1 a side) | 5-way | M+, M-, position -, position signal, position + (the last three end capped) |
| Bogie angle sensor (1 a side) | 4-way | GND, 3.3 V, SDA, SCL |
| Knee home switch (left side only) | 2-way | switch, GND |

## 3.3 Cut lengths

The lengths already hold 10 % and one loop for every joint the cable crosses. Cut each wire of the cable to this length:

<!-- cable table -->

| Cable | Arm cable cut | Plug |
|---|---|---|
| Rear wheel motor | 710 mm | 6-way |
| Middle wheel motor | 760 mm | 6-way |
| Front wheel motor | 790 mm | 6-way |
| Rear steering servo | 540 mm | 3-way |
| Front steering servo | 620 mm | 3-way |
| Knee actuator | 450 mm | 5-way |
| Bogie angle sensor | 480 mm | 4-way |
| Knee home switch (left only) | 530 mm | 2-way |

<!-- end of cable table -->

Tails and board cables are in the cable list your kit came with.

## 3.4 Make and fit them

1. Pull a cable through the shaft first, then crimp its plug: the plugs do not pass the shaft with the other cables.
2. Use silicone wire no thicker than 1.85 mm over its insulation: 20 AWG for power, 24 AWG for the other wires.
3. Put the pin contacts on the arm cable and the socket contacts on the tail, so no live pin is bare when a plug is out.
4. Tie each tail's half to the bracket. Label both halves: two motor plugs on one side fit each other.
5. Switch the robot off before you pull a plug. The plugs are rated for about 30 matings.
6. Fit the board cables first: the shelf covers the drive board's connectors.
7. Pull one side's cables through the shaft, motors first, the home switch last.
8. Tie the cables at the arm's bolts. Leave a loop at the pivot, at the bogie, at each steered corner and at the knee actuator.
9. Before the last tie, turn every joint to both stops by hand: the arm, the knee, the bogie and the steering. No cable may pull
   tight or come within 3 mm of a part that moves past it.

## 3.5 Check before power

With both packs out:

| Check | How | Right when |
|---|---|---|
| Every wire | meter on continuity, device end to board end | under 1 Ω |
| Between wires | each pin to every other pin of its plug, and to the body | open |
| While moving | repeat on one wire while a helper turns the joints to both stops | never opens or shorts |
| Motor, servo and knee leads | meter, against the device's own data sheet | colours match: ours are not confirmed |
| Plugs | pull each one gently with the latch closed | stays in |
