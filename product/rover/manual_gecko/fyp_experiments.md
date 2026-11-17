# Salbotics Gecko: FYP experiments

Write down your prediction from the numbers below before you measure. Then explain the difference: the magnet's
leakage, the paint, the steel's thickness and the grip are Assumptions in the sums.

## G1. The magnet's pull against the gap

**Question.** How fast does the pull fall as the magnet moves away from the wall?

**Prediction (Calculated).**
- 85.9 N at 3 mm, 60.6 N at 5 mm, 39.4 N at 8 mm on 2 mm steel.
- The same 60.6 N at 5 mm on 5 mm steel: 2 mm steel already carries the flux.

**Method.** Take the module out. Put plastic shims (3, 5, 8 mm) between it and a steel sheet and pull it straight
off with a spring scale. Repeat on a thinner sheet (1 mm) to find where thin steel starts to limit it.

**Analysis.** Plot the pull against the gap. Does it fall like the sums or faster? The sums assume 60 % of the
magnet's flux crosses the gap.

## G2. The grip safety factor

**Question.** How much grip does the Gecko have left on a vertical wall?

**Prediction (Calculated).**
- The Gecko needs 50.8 N of pull to keep a sliding safety factor of 2.5 with a grip of 0.5.
- The magnet gives 60.6 N.
- With one axle on a 3 mm weld, the magnet rises 1.5 mm and gives 48.3 N, so the safety factor drops to 2.05.

**Method.**
1. Place the Gecko on the wall, motors off.
2. Hang weights from it until it slides, and note the total weight that slides it.
3. Repeat on a wall with paint, on bare steel, and on a damp wall.

**Analysis.** Work out the real grip from the weight that slides it and the pull from G1. How does it compare
with 0.5?

## G3. Turning on a wall

**Question.** Can it turn on the spot on a wall, and what does the turn cost?

**Prediction (Calculated).**
- Each side must push 0.6 of its grip to turn on the spot (wheelbase and track 150 mm, a sideways scrub factor of
  0.6, Assumption).
- Climbing needs 1.04 kg·cm per motor, 2.31 times under the motor's stall.

**Method.** Run `turn 90` on the wall nose up, nose sideways and nose down. Log the motor current and the heading
on the phone.

**Analysis.** Does it turn equally well facing every way? The sums treat the wheel loads as equal; on a wall the
weight also pulls the wheels sideways: where does it show up in the current and the heading?
