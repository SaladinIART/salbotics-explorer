// SalboticsRobot: write your own robot program in a few lines (CP-P8, D-023).
//
//   #include <SalboticsRobot.h>
//   void setup() { robot.begin(); }
//   void loop()  { robot.go(50); robot.turn(90); }        // drive a square, forever
//
// `robot` is ready-made, like `Serial`. Everything the robot already does keeps running while your program runs:
// the safety stops (battery, obstacle, lost link), the serial console (Enter on an empty line stops the motors) and
// the phone dashboard. That only works if the library gets time: call robot.update() often in loop(), and use
// robot.wait(ms) instead of delay(ms). The blocking moves (go, turn) call update() for you while they run.
//
// Units: distances in cm (laser sensors in mm), angles in degrees (+ = left, counter-clockwise), speeds in % of
// the top speed, time in ms. Frame: x forward, y left, from where the robot was at start or resetPose().
#pragma once
#include <Arduino.h>

#define SALBOTICS_ROBOT_VERSION "0.1.0"

// Wheels, for wheelRpm() and encoderCount()
enum RobotWheel { FRONT_LEFT = 0, REAR_LEFT = 1, FRONT_RIGHT = 2, REAR_RIGHT = 3 };
// Laser distance sensors (FYP Pro), for distance()
enum RobotLaser { LASER_FRONT_LEFT = 0, LASER_FRONT_RIGHT = 1, LASER_FRONT = 2 };

class SalboticsRobot {
 public:
  // ---- start and keep running ----
  void begin();                  // in setup(): motors, sensors, console, phone dashboard
  void update();                 // in loop(), as often as you can: runs the 50 Hz control scan
  void wait(uint32_t ms);        // like delay(), but the robot keeps working (use this, not delay)

  // ---- moves that wait until done (simple) ----
  // Return true when the move finished on its mark; false if it was stopped (STOP, obstacle, battery, time-out)
  // or refused. lastMessage() says why.
  bool go(float cm, float speed = 50);          // straight, holding the heading; negative cm = backwards
  bool turn(float degrees, float speed = 40);   // on the spot; + = left

  // ---- moves that run in the background (advanced) ----
  void startGo(float cm, float speed = 50);
  void startTurn(float degrees, float speed = 40);
  bool busy() const;             // a move is still running
  bool lastMoveOk() const;       // the last move reached its mark

  // ---- direct driving ----
  // speed and turn in % (-100..100); turn > 0 turns right. Keeps going until stop() or a new drive()/move.
  void drive(float speed, float turn);
  void stop();                   // everything off at once (moves, drive, line following)
  // After a person presses STOP (Enter in the Serial Monitor, `stop`, or STOP on a phone), drive(), the moves and
  // followLine() are refused until someone types `resume`: a loop() that keeps calling drive() cannot restart the
  // robot by itself. Obstacle and battery stops do not pause the program.
  bool paused() const;

  // ---- line follower pack ----
  bool followLine(float speed = 40);   // start the built-in line follower; false if no pack or not calibrated
  bool following() const;              // still following (it stops by itself if the line is lost for 0.5 s)
  bool lineSeen() const;
  float linePosition() const;          // mm, + = line to the left of the robot's centre

  // ---- sensors ----
  // Two battery packs (D-025): the motor pack drives the wheels (and a forklift's servo and lift), the control pack
  // runs the ESP32 and the sensors.
  float batteryVolts() const;          // motor pack volts (0 with the motor switch off)
  float controlVolts() const;          // control pack volts (about 0 when the robot runs on USB only)
  float motorAmps() const;             // current the motor pack delivers, A (NAN without the INA219 monitor)
  bool motorSwitchOn() const;
  bool motorsAllowed() const;          // false when a pack is flat or the motor switch is off
  float x() const;                     // cm
  float y() const;                     // cm
  float heading() const;               // degrees, keeps counting past 360
  void resetPose();                    // x, y, heading to 0 here
  float wheelRpm(int wheel) const;     // FRONT_LEFT, REAR_LEFT, FRONT_RIGHT, REAR_RIGHT
  long encoderCount(int wheel) const;
  int distance(int laser) const;       // mm; 1200 = nothing within reach; -1 = no such sensor
  bool hasLasers() const;
  bool hasImu() const;
  bool hasLinePack() const;
  // ---- forklift steering (forklift pack: the rear wheels sit on a bogie that a servo turns) ----
  bool hasSteering() const;            // the steering servo board answered at start-up
  float steeringAngle() const;         // bogie angle in degrees, + = left; 0 = straight (0 without steering)
  // ---- forklift lift (forklift pack, CP-S7): no encoder, the height is counted from the motor's run time ----
  bool hasLift() const;                // the lift's limit loop was found at start-up
  bool homeLift();                     // lower to the bottom switch, then home just above it; true when homed
  bool liftTo(float mm);               // forks to this height, 0..78 mm (after homeLift); true when there
  float forkHeight() const;            // mm above home (NAN before homeLift)
  bool hasLoad() const;
  float tiltDegrees() const;           // tilt from level (IMU, FYP Pro); NAN without it (off-road pack: stop at 30)
  bool wheelSlip() const;              // a wheel spins on loose ground (warning only)                // the front laser on the forks sees a box on them (FYP Pro)

  // ---- settings and output ----
  void obstacleStop(bool on);          // the laser stop on forward moves (on at start)
  void beep(int times = 1);
  void logToSerial(uint32_t everyMs);  // print a CSV row of everything every everyMs (0 = off); paste into a sheet
  const char* lastMessage() const;     // last stop reason or move result, e.g. "STOP: obstacle 180 mm ahead ..."
  const char* wifiName() const;        // the phone dashboard hotspot
  const char* wifiPassword() const;
};

extern SalboticsRobot robot;
