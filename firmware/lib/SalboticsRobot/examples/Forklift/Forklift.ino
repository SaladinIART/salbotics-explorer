// Forklift: pick up a box, carry it to a new place and set it down (forklift pack).
//
// Why: a real forklift job is a fixed sequence of steps, like a PLC step chain. Each step starts only when the one
// before it has finished, and any step that fails stops the whole chain (the safe state: robot stopped, forks
// where they are; the lead screw holds them). The steps:
//   HOME     - find the bottom switch: the lift has no encoder, so it must know where 0 mm is first
//   APPROACH - forks down, drive slowly forward until the box is on the forks
//              (FYP Pro lasers: the front laser on the forks sees it; without them: a fixed distance)
//   LIFT     - forks to CARRY_MM: the box comes off its blocks
//   CARRY    - back out, turn, drive to the drop-off place (stops ramp down while the forks are raised)
//   SET DOWN - forks to 0 mm, then back away and leave the box
//
// Set-up: put the box on two blocks about 15 mm high (a "pallet"), the gap between them wider than the forks, in
// front of the robot, about 30 cm from the fork tips, straight ahead. Clear floor around it.
#include <SalboticsRobot.h>

const float CARRY_MM = 20;       // just raised: the box clears the blocks, and a low load is a stable load
const float APPROACH_CM = 45;    // furthest the robot drives looking for the box
const float NO_LASER_CM = 30;    // without lasers: drive this far and assume the box is on the forks
const float SLOW = 25;           // % speed while the forks slide under the box
const float DROP_TURN = 90;      // degrees, + = left
const float DROP_CM = 40;

enum Step { HOME, APPROACH, LIFT, CARRY, SET_DOWN, DONE };
Step step = HOME;

void fail(const char* why) {     // any failed step: everything stops, 3 beeps, the chain ends
  robot.stop();
  robot.beep(3);
  Serial.printf("Forklift job stopped: %s\n", why);
  step = DONE;
}

void setup() {
  robot.begin();
  if (!robot.hasLift()) Serial.println("Forklift needs the forklift pack (the lift's limit loop was not found).");
  Serial.println("Forklift: starting in 3 s. Press Enter in the Serial Monitor to stop.");
  robot.wait(3000);
}

void loop() {
  robot.update();
  if (step == DONE || !robot.hasLift()) return;
  if (!robot.motorsAllowed()) {
    fail("the motors are off (motor switch or a flat pack)");
    return;
  }

  switch (step) {
    case HOME:
      Serial.println("1 HOME: finding the bottom switch");
      if (!robot.homeLift()) return fail("the lift did not home (see the Lift: line above)");
      step = APPROACH;
      break;

    case APPROACH: {
      Serial.println("2 APPROACH: forks down, sliding under the box");
      if (!robot.liftTo(0)) return fail("forks did not go down");
      if (robot.hasLasers()) {
        robot.startGo(APPROACH_CM, SLOW);
        while (robot.busy() && !robot.hasLoad()) robot.wait(10);
        robot.stop();
        if (!robot.hasLoad()) return fail("no box found on the forks");
      } else if (!robot.go(NO_LASER_CM, SLOW)) {
        return fail("the approach move did not finish");
      }
      Serial.printf("   box on the forks at x = %.1f cm\n", robot.x());
      step = LIFT;
      break;
    }

    case LIFT:
      Serial.printf("3 LIFT: forks to %.0f mm\n", CARRY_MM);
      if (!robot.liftTo(CARRY_MM)) return fail("the lift did not reach the carry height");
      if (robot.hasLasers() && !robot.hasLoad()) return fail("the box slipped off while lifting");
      step = CARRY;
      break;

    case CARRY:
      Serial.println("4 CARRY: back out, turn, drive to the drop-off");
      if (!robot.go(-15, 30) || !robot.turn(DROP_TURN, 30) || !robot.go(DROP_CM, 30))
        return fail("a carry move did not finish");
      if (robot.hasLasers() && !robot.hasLoad()) return fail("the box fell off while carrying");
      step = SET_DOWN;
      break;

    case SET_DOWN:
      Serial.println("5 SET DOWN: forks to 0 mm, back away");
      if (!robot.liftTo(0)) return fail("the forks did not go down");
      if (!robot.go(-20, 25)) return fail("the back-away move did not finish");
      robot.beep(1);
      Serial.printf("Done: box moved, robot at x = %.1f cm, y = %.1f cm, heading %.0f deg\n", robot.x(), robot.y(),
                    robot.heading());
      step = DONE;
      break;

    case DONE:
      break;
  }
}

// Try this:
//  - Time each step with millis() and print a table: which step takes longest, and why?
//  - Watch the phone dashboard's Forklift card during the job: when does "load yes" appear and disappear?
//  - Raise CARRY_MM to 60 and compare how the robot stops at the end of each move (the ramp is the same; is the
//    box as steady?).
//  - Add a RETURN step: drive back to x = 0, y = 0 and turn to heading 0, ready for the next box.
