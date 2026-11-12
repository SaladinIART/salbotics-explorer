// WallFollow: drive along a wall on the robot's left, keeping a steady gap (FYP Pro: laser sensors).
//
// Why: this is a P controller, the same loop as a PLC level or temperature loop.
//   process value = the distance the front-left laser sees (it looks 45 deg out, so it sees the wall ahead)
//   set point     = WANT_MM
//   output        = turn %: too close -> turn right (away), too far -> turn left (towards)
// A bigger KP reacts faster but starts to weave; too small and the robot drifts into the wall on curves.
//
// Start with the robot parallel to a wall, about 20 cm from it, wall on the LEFT.
#include <SalboticsRobot.h>

const float WANT_MM = 250;   // gap the front-left laser should see (45 deg: about 18 cm square to the wall)
const float KP = 0.15;       // turn % per mm of error
const float SPEED = 35;      // %
const int FRONT_STOP_MM = 200;

void setup() {
  robot.begin();
  if (!robot.hasLasers()) Serial.println("WallFollow needs the 3 laser sensors (FYP Pro kit).");
  Serial.println("WallFollow: starting in 3 s. Press Enter in the Serial Monitor to stop.");
  robot.wait(3000);
}

void loop() {
  robot.update();
  if (!robot.hasLasers() || !robot.motorsAllowed()) return;

  const int side = robot.distance(LASER_FRONT_LEFT);
  const int ahead = robot.distance(LASER_FRONT);
  if (ahead < FRONT_STOP_MM) {      // a corner: stop, turn right, carry on
    robot.stop();
    robot.turn(-90);
    return;
  }
  float error = side - WANT_MM;     // + = too far from the wall
  error = constrain(error, -200, 200);
  const float turn = -KP * error;   // turn > 0 is right, so too far (error > 0) gives a left turn
  robot.drive(SPEED, constrain(turn, -40, 40));

  static uint32_t last = 0;
  if (millis() - last > 250) {
    last = millis();
    Serial.printf("wall %4d mm  error %+5.0f  turn %+5.1f %%\n", side, error, turn);
  }
}

// Try this:
//  - Double KP. When does the robot start to weave? Halve it: what happens at a corner?
//  - Add a D term: turn -= KD * (error - lastError) / dt. Does the weaving stop?
//  - Follow the wall on the right instead (LASER_FRONT_RIGHT, signs swapped).
