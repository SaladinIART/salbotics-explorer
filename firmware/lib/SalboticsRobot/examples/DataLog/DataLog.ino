// DataLog: record an experiment as CSV for your report.
//
// Why: an FYP needs measured data, not just "it works". This sketch runs a speed step (0 -> 40 % -> 70 % -> 0) and
// prints a CSV row 10 times a second: time, battery, the 4 wheel speeds, pose, line position, laser distances and
// mode. Copy the rows from the Serial Monitor into a spreadsheet and plot wheel rpm against time: you will see how
// fast each wheel reaches its speed and whether the left and right side match.
// The phone dashboard keeps the same data for the last 10 minutes: "Download log.csv".
//
// Put the robot on its stand, wheels off the ground (or on the floor with 2 m of space).
#include <SalboticsRobot.h>

void setup() {
  robot.begin();
  Serial.println("DataLog: starting in 3 s. Copy everything after the header line into a spreadsheet.");
  robot.wait(3000);
  robot.logToSerial(100);           // a CSV row every 100 ms from now on

  robot.wait(1000);                 // 1 s standing still (zero line on the graph)
  robot.drive(40, 0);
  robot.wait(3000);
  robot.drive(70, 0);
  robot.wait(3000);
  robot.stop();
  robot.wait(1000);                 // and the stop

  robot.logToSerial(0);
  Serial.println("Done. Plot rpm_fl, rpm_rl, rpm_fr, rpm_rr against t_s.");
}

void loop() {
  robot.update();
}

// Try this:
//  - Run it at full and at low battery. How much slower is the top speed?
//  - Replace drive() with robot.go(100) and log again: you will see the speed profile (ramp, cruise, ramp).
//  - Add your own column: print your own value with Serial.printf after each row.
