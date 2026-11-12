// LineFollow: follow a black line with your own controller (line follower pack).
//
// Why: the library has a ready-made line follower (robot.followLine(), or `lgo` in the console). Writing your own
// shows what it does inside: a PD loop.
//   process value = linePosition() in mm (+ = line to the left)
//   set point     = 0 (line under the middle of the sensor bar)
//   output        = turn %: line to the left -> turn left (a negative turn)
// The D part reacts to how fast the error changes: it brakes the turn before the robot overshoots the line.
//
// First calibrate the sensors once: put the robot on the track and type `lcal` in the Serial Monitor.
// Set USE_BUILT_IN to true to compare with the library's own follower.
#include <SalboticsRobot.h>

const bool USE_BUILT_IN = false;
const float SPEED = 40;
const float KP = 1.6;        // turn % per mm
const float KD = 0.10;       // turn % per mm/s

float lastError = 0;
uint32_t lastSeenMs = 0, lastMs = 0;

void setup() {
  robot.begin();
  if (!robot.hasLinePack()) Serial.println("LineFollow needs the line follower pack.");
  Serial.println("LineFollow: starting in 3 s. Press Enter in the Serial Monitor to stop.");
  robot.wait(3000);
  if (USE_BUILT_IN && !robot.followLine(SPEED)) Serial.println("Not calibrated: type lcal first.");
  lastMs = lastSeenMs = millis();
}

void loop() {
  robot.update();
  if (USE_BUILT_IN || !robot.hasLinePack() || !robot.motorsAllowed()) return;

  const uint32_t now = millis();
  if (now - lastMs < 20) return;            // run the controller at 50 Hz, like the robot's own scan
  const float dt = (now - lastMs) / 1000.0;
  lastMs = now;

  if (!robot.lineSeen()) {
    if (now - lastSeenMs > 500) {           // lost for half a second: stop
      robot.stop();
      Serial.println("Line lost.");
      while (true) robot.update();          // stay stopped (reset the board to try again)
    }
    return;                                 // keep the last command for a moment: the line may come back
  }
  lastSeenMs = now;
  const float error = robot.linePosition();
  const float turn = -(KP * error + KD * (error - lastError) / dt);
  lastError = error;
  robot.drive(SPEED, constrain(turn, -100, 100));
}

// Try this:
//  - Set KD to 0. Does it weave more on the straights? Set KP to 3: what happens in curves?
//  - Slow down in curves: speed = SPEED * (1 - abs(error) / 60). Lap time faster or slower?
//  - Time one lap and compare with USE_BUILT_IN = true.
