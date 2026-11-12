// SquareDrive: drive a 50 cm square and see how close the robot comes back to where it started.
//
// Why: this is the classic odometry test. The robot only "knows" where it is from its wheel encoders and its gyro
// (IMU). Every small error in a turn makes the next side point the wrong way, so the gap at the end shows how good
// the dead reckoning is. Mark the start on the floor with tape and measure the gap with a ruler.
//
// Put the robot on the floor with 70 cm of free space in front and to its left. Open the Serial Monitor (115200).
#include <SalboticsRobot.h>

const float SIDE_CM = 50;

void setup() {
  robot.begin();
  Serial.println("SquareDrive: starting in 3 s. Press Enter in the Serial Monitor to stop.");
  robot.wait(3000);          // the gyro learns its zero while the robot stands still
  robot.resetPose();

  for (int side = 1; side <= 4; side++) {
    if (!robot.go(SIDE_CM)) break;      // false = stopped (STOP, obstacle, battery): do not carry on
    if (!robot.turn(90)) break;
    Serial.printf("side %d: x %.1f cm, y %.1f cm, heading %.1f deg\n", side, robot.x(), robot.y(), robot.heading());
  }
  Serial.println(robot.lastMessage());
  Serial.printf("The robot thinks it is %.1f cm from the start. Measure the real gap and compare.\n",
                sqrt(robot.x() * robot.x() + robot.y() * robot.y()));
}

void loop() {
  robot.update();            // keep the console, dashboard and safety stops running
}

// Try this:
//  - Unplug the IMU (or test on a slippery floor) and compare the gap. Which errors does the gyro remove?
//  - Change speed: robot.go(SIDE_CM, 90). Does the gap grow? Why (wheel slip, braking distance)?
//  - Drive the square 5 times and plot x, y with robot.logToSerial(100) (see the DataLog example).
