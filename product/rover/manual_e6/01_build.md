# Chapter 1: Build the Explorer 6

**What you will have at the end:** the Explorer 6's mechanism, assembled and turning freely by hand:
- an aluminium body;
- two rockers, each split at its pivot into a rear arm and a front arm with a knee actuator between them;
- two bogies with oil dampers;
- six corner modules, four of them steered, on 130 mm wheels.

**Size and mass:** 620 x 544 x 282 mm and 10.0 kg (Calculated, CAD).
**Time:** about 6 hours (Assumption).
**Tools:** 2.5 mm and 3 mm hex keys, 5.5 mm and 13 mm spanners, a small file, thread-locker (medium strength), and a
vice or a bearing press for the 16 mm bearings.

## 1.1 Why: six wheels that always touch the ground

**The rocker-bogie.** A rigid six-wheel body lifts wheels off the ground on rough terrain. The Explorer 6 uses a
**rocker-bogie** instead, the suspension of the robots that explore Mars:
- Each side has a **rocker**, carrying the rear wheel, and a **bogie**, carrying the middle and front wheels. The
  bogie pivots on the rocker's front end.
- A **balance bar** on the deck links the two rockers. When one side climbs, the other side goes down by the same
  angle, and the body stays at the average of the two.
- There are no springs. Every wheel keeps its share of the weight because the links are free to turn.

**What it can do (Calculated):**
- It climbs a 150 mm kerb straight on, keeping every wheel loaded throughout. The geometry allows steps up to
  213 mm.
- It tips only past 57° of slope.

**The knees** do what plain rocker-bogies cannot: change the body's height.
- Each rocker is two plates on one shaft:
  - the **rear arm**, carrying the rear wheel and the balance bar's horn;
  - the **front arm**, carrying the bogie.
- A small linear actuator between them opens or closes the knee. From the driving height (mid-stroke) the body
  rises 29 mm or sits down 34 mm.
- Raising the body lifts the belly off a ridge it got stuck on. Opening and closing the knees in turn lets the
  robot crawl like an inchworm (chapter 2).

![The knees down, at driving height and up](img/e6_knee.png)

| | Value | Where it comes from |
|---|---|---|
| Wheels | 130 mm, 500 mm track | Calculated (sizing) and Design |
| Steering | 4 corners, +/-60° | Design |
| Tightest arc | 0.39 m from the turn centre to the middle axle | Calculated (the 60° lock) |
| Turn on the spot | corners at about 47° (front) and 44° (rear) | Calculated |
| Kerb, straight on | 150 mm (the geometry allows 213 mm) | Calculated (sizing) |
| Tipping | lowest 57° | Calculated (sizing) |
| Knees | body +29 mm / -34 mm from driving height | Calculated (CAD) |
| Knee actuator force | 89 N needed at most, 200 N rated | Calculated (CAD) / Supplier-published |
| Mass | 10.0 kg | Calculated (CAD) |

## 1.2 Parts

| Part | Material | Qty |
|---|---|---|
| Body tray, deck, 2 wall doublers | 2 mm aluminium 5052, laser cut and bent | 1 set |
| Bearing blocks, rear arm hub rings | 10 mm aluminium | 2 + 2 |
| Front arm hub rings | 6 mm aluminium | 2 |
| Rear arms, front arms, bogies and their doublers | 4 mm aluminium | 2 each |
| Corner heads (2 rear, 4 middle and front) and knuckles | 4 mm aluminium 5052, bent | 6 + 6 |
| Corner doublers, servo plates | 4 mm aluminium | 6, 4 |
| Balance bar | 4 mm aluminium | 1 |
| Flanged ball bearings 8 x 16 x 5 | bought | 16 |
| Thin ball bearings 25 x 37 x 7 (61805) | bought | 8 |
| Wheel motors with encoders (37 mm, 12 V, 70:1) | bought | 6 |
| 130 mm wheels and hubs | bought | 6 |
| Steering servos (MG996R class) | bought | 4 |
| Knee actuators (50 mm stroke, 12 V, with a position pot) | bought | 2 |
| Oil dampers, springs removed | bought | 2 |
| Angle sensors (AS5600) in printed caps | bought + printed | 3 |
| Drive board, ESP32-S3 brain, motor pack, control pack | kit | 1 each |

## 1.3 The order, step by step

Every picture is drawn from the CAD: the new parts of each step are coloured, the parts already fitted are grey.

**Step 1: body.** The two bearing blocks sit inside the tray, against the aluminium doublers. Bolt each one from
outside with 4 countersunk M3 screws; the heads must sit flush, because the rear arm turns 2 mm away. Slide the 25 mm
hollow pivot shafts into the blocks, 1 mm proud inside, and close each block's slit with its M3 pinch bolt, reached
inside the tray. Press a rubber grommet into both ends of each shaft: the arm cables run through it.

![Step 1](img/e6_step1_body.png)

**Step 2: inside the body, then the deck.** The motor pack, the control pack, the drive board and the brain sit on
the floor. Then bolt the deck to the tray lips (12 x M3) and the balance-bar bracket on top.

![Step 2](img/e6_step2_deck.png)

**Step 3: rear arms.** Each rear arm has a 10 mm hub ring bolted and doweled to its inner face, and the two are
bored together. Two 25 x 37 x 7 mm bearings sit in the hub side by side, glued in with bearing-retaining compound,
flush with the arm's outer face. The arm goes on the hollow shaft over a 6 mm spacer that reaches through the wall to
the block: it must turn 2 mm clear of the wall. Then fit the balance bar on its bolt, and the two links with
ball joints from the horns to the bar's ends. Fit the angle-sensor cap on the bar.

![Step 3](img/e6_step3_rear_arm.png)

**Step 4: front arms and knees.**
1. Put a 1 mm spacer on the shaft.
2. Fit the front arm, also on two 25 x 37 x 7 mm bearings, flush with the hub's inner face, then a 1 mm spacer and the circlip in the shaft's groove.
3. Fit the knee actuator between the pin on the rear arm and the pin on the front arm's lever, with the actuator's
   body toward the rear.

![Step 4](img/e6_step4_knee.png)

The stack along the pivot, from the body wall out to the wheel:

![Pivot stack](img/e6_pivot_stack.png)

**Step 5: bogies and dampers.**
1. Fit the bogie on the M8 bolt through the front arm's end, on two bearings.
2. Fit the oil damper between the front arm's lug and the pin on the bogie, with its spring removed.
3. Clip the angle-sensor cap over the bolt's end. The magnet sits on the bolt, so the sensor turns with the bogie.

![Step 5](img/e6_step5_bogie.png)

**Step 6: six corners.**
1. Every corner has the same bent head, bolted to its arm (2 x M3).
2. The knuckle hangs under the head on an 8 mm kingpin through the tyre's centre.
3. The wheel motor bolts to the knuckle (6 x M3 on a 31 mm circle).
4. On the two middle corners, lock the knuckle to the head with 2 x M3: they do not steer.

![Step 6](img/e6_step6_corners.png)

**Step 7: servos and wheels.**
1. On the four outer corners, fit the servo plate on four 20 mm standoffs.
2. Fit the servo upside down on it, its spline on the kingpin.
3. Push the wheels onto their hubs.

![Step 7](img/e6_step7_wheels.png)

## 1.4 Test: before any power

| Check | How | Expected |
|---|---|---|
| Rockers free | lift one rear wheel by hand | the other side's rear wheel goes down; nothing rubs |
| Bogies free | lift a front wheel 150 mm | the bogie turns; the damper slows it, with no springing back |
| Knees | push the actuator rod in and out by hand (power off: it is slow and stiff) | the body rises and falls; no rubbing |
| Steering | turn each outer wheel by hand to its stops | +/-60° without touching the arm, the motor or the body |
| Middle motors | turn a bogie to its stop each way | the middle motor's end clears the pivot |

## 1.5 Fault cards

| You see | Likely cause | Fix |
|---|---|---|
| A rocker is stiff | a hub rubs the wall or the other arm | check the 6 mm and 1 mm spacers on the shaft, and that no screw head stands proud |
| The body leans to one side at rest | the balance-bar links differ in length | set both links so the bar sits square with the body level |
| A wheel rubs its knuckle when steered | the hub is not pushed fully onto the shaft | push it home and tighten its set screw |
| The bogie springs back | the damper's spring is still on | take the spring off: the bogie must stay where it is put |
