// Dashboard: drive and watch the robot from a phone, no app needed.
//
// Why: the robot makes its own Wi-Fi hotspot and serves a web page. This is the same program the robot ships with;
// it shows how little your own sketch needs to keep the dashboard working: just robot.update() in loop().
//
// 1. Upload, open the Serial Monitor (115200): it prints the hotspot name and password.
// 2. On the phone, join that Wi-Fi and open http://192.168.4.1
// 3. Tap "Take control". The drive pad drives; letting go stops. STOP works from any phone.
#include <SalboticsRobot.h>

void setup() {
  robot.begin();
  Serial.printf("Phone dashboard: Wi-Fi %s, password %s, http://192.168.4.1\n", robot.wifiName(), robot.wifiPassword());
}

void loop() {
  robot.update();

  // Your own code can run here too, while a phone drives. Example: beep when something is close ahead.
  static bool warned = false;
  const int ahead = robot.distance(LASER_FRONT);
  if (ahead > 0 && ahead < 300 && !warned) {
    robot.beep(1);
    warned = true;
  } else if (ahead >= 400) {
    warned = false;
  }
}

// Try this:
//  - Type `wifi` in the Serial Monitor to see how many phones are connected.
//  - Download log.csv from the page after a drive and plot the path (x_m, y_m).
//  - Change the password: `wifi pass YourOwnPassword` (8-32 characters, saved on the robot).
