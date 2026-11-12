// ObstacleAvoid: wander around a room without hitting anything (FYP Pro: laser sensors).
//
// Why: a simple state machine, like a PLC sequence. Two states:
//   CRUISE - drive straight while the way ahead is clear
//   AVOID  - stop, look which side has more room, turn that way, back to CRUISE
// The library's own obstacle stop is still on underneath as a safety net; this program reacts earlier, at
// SLOW_MM, so the safety stop should never be needed.
#include <SalboticsRobot.h>

const int SLOW_MM = 350;     // start avoiding when something is this close
const float SPEED = 45;

enum State { CRUISE, AVOID };
State state = CRUISE;

void setup() {
  robot.begin();
  if (!robot.hasLasers()) Serial.println("ObstacleAvoid needs the 3 laser sensors (FYP Pro kit).");
  Serial.println("ObstacleAvoid: starting in 3 s. Press Enter in the Serial Monitor to stop.");
  robot.wait(3000);
}

void loop() {
  robot.update();
  if (!robot.hasLasers() || !robot.motorsAllowed()) return;

  const int left = robot.distance(LASER_FRONT_LEFT);
  const int ahead = robot.distance(LASER_FRONT);
  const int right = robot.distance(LASER_FRONT_RIGHT);

  switch (state) {
    case CRUISE:
      if (ahead < SLOW_MM || left < SLOW_MM * 0.7 || right < SLOW_MM * 0.7) {
        robot.stop();
        state = AVOID;
      } else {
        robot.drive(SPEED, 0);
      }
      break;
    case AVOID: {
      const float angle = (left > right) ? 60 : -60;   // turn towards the side with more room
      Serial.printf("obstacle: left %d, ahead %d, right %d mm -> turn %+.0f\n", left, ahead, right, angle);
      robot.turn(angle);
      state = CRUISE;
      break;
    }
  }
}

// Try this:
//  - Count how often it gets stuck in a corner. Add a third state: back up 15 cm (robot.go(-15)) then turn 150.
//  - Make the speed depend on the free distance: robot.drive(map(ahead, 350, 1200, 25, 70), 0).
//  - Log the room: print x(), y() and each distance, then plot the points (a rough map).
