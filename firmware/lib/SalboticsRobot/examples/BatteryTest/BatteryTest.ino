// BatteryTest: how long does one charge last? (FYP guide, experiment 6)
//
// Why: every robot project has an energy budget. This sketch drives a 50 cm square over and over (go, turn,
// rest), the same mix of driving, turning and standing still a lesson has, and writes down the battery voltage
// once a minute. It stops by itself when the battery reaches the cut-off (motors off at 6.4 V) and then prints the
// whole table every 30 s, so you only plug in the USB cable at the end.
//
// Start with fully charged cells (both at 4.2 V). Put the robot on the floor with about 1 m x 1 m clear.
// The square needs the IMU (FYP Pro) to stay in place for hours; without it the robot slowly wanders off.
#include <SalboticsRobot.h>

const uint32_t EVERY_MS = 60000;   // one reading a minute
const int MAX_ROWS = 480;          // 8 hours
float volts[MAX_ROWS];
int rows = 0;
uint32_t start = 0, lastRow = 0, lastPrint = 0, restUntil = 0;
int leg = 0;                       // 0, 2, 4, 6: go; 1, 3, 5, 7: turn
bool flat = false;

void setup() {
  robot.begin();
  Serial.println("BatteryTest: starting in 5 s. Leave the USB cable out once it starts.");
  robot.wait(5000);
  start = millis();
  lastRow = start - EVERY_MS;      // first reading at once
}

void printTable() {
  Serial.println("minute,battery_v");
  for (int i = 0; i < rows; ++i) Serial.printf("%d,%.2f\n", i, volts[i]);
  Serial.printf("Run time to cut-off: %.1f h (%d rows)\n", rows / 60.0, rows);
}

void loop() {
  robot.update();
  const uint32_t now = millis();

  if (!flat && now - lastRow >= EVERY_MS && rows < MAX_ROWS) {
    lastRow = now;
    volts[rows++] = robot.batteryVolts();
    Serial.printf("%d min  %.2f V\n", rows - 1, volts[rows - 1]);
  }

  if (!flat && !robot.motorsAllowed() && rows > 1) {   // the battery cut-off stopped the motors
    flat = true;
    robot.stop();
    Serial.println("Battery cut-off reached. Plug in the USB cable and open the Serial Monitor.");
  }
  if (flat) {
    if (now - lastPrint > 30000) {
      lastPrint = now;
      printTable();
    }
    return;
  }

  // The duty cycle: go 50 cm, rest 1 s, turn 90 deg, rest 1 s, ... (non-blocking, so readings stay on time)
  static bool moving = false;
  if (robot.paused()) return;
  if (robot.busy()) {
    moving = true;
    return;
  }
  if (moving) {             // a move has just ended: rest 1 s
    moving = false;
    restUntil = now + 1000;
  }
  if (now < restUntil) return;
  if (leg % 2 == 0) robot.startGo(50, 50);
  else robot.startTurn(90, 40);
  leg = (leg + 1) % 8;
}

// Try this:
//  - Run it again with the Wi-Fi dashboard switched off (`wifi off`): how much longer does it last?
//  - Change the rest to 5 s. Does the run time follow the share of time spent driving?
//  - Plot volts against minutes: where is the curve flat, and where does it fall fast?
