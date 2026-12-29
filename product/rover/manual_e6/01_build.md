# Chapter 1: Build the Explorer 6

**What you will have at the end:** the Explorer 6's mechanism, assembled and turning freely by hand:
- an aluminium body;
- two rockers, each split at its pivot into a rear arm and a front arm with a knee actuator between them;
- two bogies with oil dampers;
- six corner modules, four of them steered, on 130 mm wheels.

**Size and mass:** 620 x 560 x 282 mm and 12.0 kg (Calculated, CAD).
**Time:** about 6 hours (Assumption).
**Tools:** 2.5 mm and 3 mm hex keys, 5.5, 10, 13 and 17 mm spanners, a torque wrench, a small file, thread-locker (medium strength), and a
vice or a bearing press for the bearings.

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
| Tightest arc | 0.40 m from the turn centre to the middle axle | Calculated (the 60° lock) |
| Turn on the spot | corners at about 46° (front) and 43° (rear) | Calculated |
| Kerb, straight on | 150 mm (the geometry allows 213 mm) | Calculated (sizing) |
| Tipping | lowest 57° | Calculated (sizing) |
| Knees | body +29 mm / -34 mm from driving height | Calculated (CAD) |
| Knee actuator force | 107 N needed at most, 200 N rated | Calculated (CAD) / Supplier-published |
| Mass | 12.0 kg | Calculated (CAD) |

## 1.2 Parts

| Part | Material | Qty |
|---|---|---|
| Body tray, deck, 2 wall doublers | 2 mm aluminium 5052, laser cut and bent | 1 set |
| Clamp posts | 20 mm aluminium 6061 | 2 |
| Rear and front arm hub rings, bogie hub rings | 10 mm aluminium | 2 + 2 + 4 |
| Rear arms, front arms, bogies and their doublers | 4 mm aluminium | 2 each |
| Corner heads (2 rear, 4 middle and front) | 3 mm aluminium 5052, bent | 6 |
| Knuckles | 6 mm aluminium 5052, bent | 6 |
| Corner doublers, corner pads | 6 mm aluminium | 6 + 6 |
| Servo plates | 4 mm aluminium | 4 |
| Balance bar | 4 mm aluminium | 1 |
| Kingpin ball bearings 8 x 22 x 7 (608) | bought | 12 |
| Bogie ball bearings 12 x 32 x 10 (6201) | bought | 4 |
| Arm pivot ball bearings 25 x 42 x 9 (61905) | bought | 8 |
| Hollow pivot shafts, 25 x 2 mm tube | 6061 aluminium, turned | 2 |
| Bogie bolts, 12 mm | stainless steel, turned | 2 |
| Stepped knee actuator pins, 8 mm | steel, turned | 4 |
| Wheel motors with encoders (37 mm, 12 V, 70:1) | bought | 6 |
| 130 mm wheels and hubs | bought | 6 |
| Steering servos (MG996R class) | bought | 4 |
| Servo discs, 25-tooth, 24.5 mm | bought | 4 |
| Steering clamps | aluminium 6061, turned and milled | 4 |
| Knee actuators (50 mm stroke, 12 V, with a position pot) | bought | 2 |
| Oil dampers, springs removed | bought | 2 |
| Angle sensors (AS5600) in printed caps | bought + printed | 3 |
| Drive board, ESP32-S3 brain, motor pack, control pack | kit | 1 each |

## 1.3 The order, step by step

Every picture is drawn from the CAD: the new parts of each step are coloured, the parts already fitted are grey.

**Step 1: body.** The two clamp posts stand inside the tray, against the aluminium doublers, from the floor up to the
lip. Bolt each one from outside with 4 countersunk M3 screws, from below with 2, and through the lip with 2. The heads
must sit flush: the rear arm turns 2 mm from the wall and the deck lies on the lip. Slide the 25 mm hollow pivot shafts
into the posts, 1 mm proud inside, and close each post's slit with its two M4 pinch bolts, reached inside the tray.
Tighten them to 2 N·m (Assumption: the torque the sums use; confirm it on the first build). Press a rubber grommet into
both ends of each shaft: the arm cables run through it.

![Step 1](img/e6_step1_body.png)

**Step 2: inside the body, then the deck.** The motor pack, the control pack, the drive board and the brain sit on
the floor. Screw a printed plug bracket to the floor on each side, between the battery tray and the side wall, with two
M3 x 12 screws from below. The arm cables end there. Then bolt the deck to the tray lips (12 x M3) and the balance-bar bracket on top.

![Step 2](img/e6_step2_deck.png)

**Step 3: rear arms.** Each rear arm has a 10 mm hub ring on its inner face and a doubler on its outer face, bolted and
doweled, and the three are bored together. Two 25 x 42 x 9 mm bearings sit in the hub side by side, glued in with
bearing-retaining compound, flush with both faces. The arm goes on the hollow shaft over a 6 mm spacer that reaches through the wall to
the post: it must turn 2 mm clear of the wall. Then fit the balance bar on its bolt, and the two links with
ball joints from the horns to the bar's ends. Fit the angle-sensor cap on the bar.

![Step 3](img/e6_step3_rear_arm.png)

**Step 4: front arms and knees.**
1. Put a 1 mm spacer on the shaft.
2. Fit the front arm, also on two 25 x 42 x 9 mm bearings with a 1 mm spacer between their inner rings. The inner
   bearing is flush with the hub's inner face; the outer one stands 1 mm out. Then a 1 mm spacer and the circlip in
   the shaft's groove. Feel for play under the circlip and take it up with a thin shim.
3. Fit the two stepped pins: the rear one in the rear arm, held by its clip inside; the front one in the front arm's
   lever, held by its M8 nut.
4. Fit the knee actuator between the two pins, with the actuator's body toward the rear, and clip both ends.

![Step 4](img/e6_step4_knee.png)

The stack along the pivot, from the body wall out to the wheel:

![Pivot stack](img/e6_pivot_stack.png)

**Step 5: bogies and dampers.**
1. Put the turned 12 mm bolt through the front arm's end, flange outside, and tighten its M10 nut inside to 17 N·m
   (Design: this preload keeps the flange seated).
2. The bogie's hub is two 10 mm rings bolted and doweled to the bogie plate, with two 12 x 32 x 10 mm bearings glued
   in. Slide it on the bolt and fit the thin M10 nut. The bogie must turn freely.
3. Slide a 4.5 mm spacer on the damper's rod inside its body (it stops the bogie about 37° front down, before the middle motor
   reaches the cables at the pivot). Fit the oil damper between the front arm's lug and the pin on the bogie, with its spring
   removed.
4. Clip the angle-sensor cap over the hub. The magnet sits on the bolt, so the sensor turns with the bogie.

![Step 5](img/e6_step5_bogie.png)

**Step 6: six corners.**
1. Every corner has the same bent head, bolted to its arm (4 x M3 and 2 dowels). A 6 mm doubler under the head and a
   6 mm pad over it make the 15 mm seat for two 8 x 22 x 7 mm bearings, glued in.
2. The knuckle hangs under the head on an 8 mm shoulder bolt through the tyre's centre. From the knuckle up: a 2 mm
   spacer, a bearing, a 4 mm spacer, a bearing, thin shims if there is play, the bolt's head. Tighten the thin M6 nut below
   to 6 N·m (Design), with threadlocker, and paint a line across the nut and the knuckle. The servo turns the wheel through
   this nut's grip: if the line breaks, the nut has moved.
3. The wheel motor bolts to the knuckle (6 x M3 on a 31 mm circle).
4. On the two middle corners, lock the knuckle to the head with 2 x M3: they do not steer.

![Step 6](img/e6_step6_corners.png)

**Step 7: servos and wheels.**
1. On the four outer corners, fit the servo plate on four 20 mm standoffs.
   Leave its screws loose.
2. On the bench: screw the clamp to the 25-tooth disc (4 flush M3), push the disc onto the servo's toothed shaft, and fit
   the disc's centre screw through the hole in the clamp. Use threadlocker on all of them. Buy the disc first and measure it: the
   clamp is made to fit it.
3. Fit the servo upside down on its plate, the clamp over the round head of the steering bolt.
4. Set the servo to the middle of its travel, turn the wheel straight, and tighten the clamp's M3 screw to 1 N·m (Design). Now
   tighten the plate's screws. The same screw lets you set the wheel again later.
5. Push the wheels onto their hubs.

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
| A wheel rocks on its kingpin | play in the bearing stack | add a thin shim under the shoulder bolt's head |
| The bogie springs back | the damper's spring is still on | take the spring off: the bogie must stay where it is put |
