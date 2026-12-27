// Rover base (D-021) CP-7: pins and constants. Pin map from product/rover/BOM.md (ESP32-S3-DevKitC-1 N16R8).
// Every number is labelled: Calculated, Supplier-published or Assumption (checked at CP-9 on the bench).
#pragma once
#include <stdint.h>

namespace rover {

constexpr int kWheels = 4;
enum Wheel : uint8_t { kFL = 0, kRL = 1, kFR = 2, kRR = 3 };

inline const char* wheel_name(int w) {
  static const char* const kNames[kWheels] = {"front-left", "rear-left", "front-right", "rear-right"};
  return (w >= 0 && w < kWheels) ? kNames[w] : "?";
}
inline const char* wheel_code(int w) {
  static const char* const kCodes[kWheels] = {"fl", "rl", "fr", "rr"};
  return (w >= 0 && w < kWheels) ? kCodes[w] : "?";
}
inline bool is_left(int w) { return w == kFL || w == kRL; }

// --- Pins (BOM.md pin map) ---
// Motor driver inputs: MDD3A #1 drives the left side, #2 the right side. {pin A, pin B} per wheel.
constexpr uint8_t kMotorPins[kWheels][2] = {{4, 5}, {6, 7}, {15, 16}, {17, 18}};
// Encoder channels A, B per wheel (3.3 V encoders).
constexpr uint8_t kEncoderPins[kWheels][2] = {{8, 9}, {10, 11}, {12, 13}, {14, 21}};
constexpr uint8_t kBatteryPin = 1;  // ADC1, through the 100k / 33k divider
constexpr uint8_t kBuzzerPin = 2;   // active buzzer through an NPN switch on the carrier PCB (CP-P3)
// I2C bus: carrier PCB sensor ports and pack header. Pack header spare pins (forklift: motor 41/42, limits 47).
constexpr uint8_t kI2cSda = 39;
constexpr uint8_t kI2cScl = 40;
constexpr uint8_t kPackGpio[3] = {41, 42, 47};
// FYP Pro laser sensors (3 x VL53L0X, all start at 0x29): XSHUT of sensors 1 and 2; sensor 3 is always on.
// GPIO 0 and 3 are boot pins: OPEN-DRAIN ONLY. Pull low = sensor off; set as input = on (10k pull-up on the
// carrier). Never drive them high (GPIO 0 is the BOOT button). Carrier PCB: product/rover/pcb/CARRIER.md.
constexpr uint8_t kTofXshutPins[2] = {0, 3};

// The right-side motors face the other way, so "forward" is reversed for both the motor and its encoder.
// If one wheel is still wrong after wiring, the self-test says which wires to swap.
constexpr bool kMotorInvert[kWheels] = {false, false, true, true};
constexpr bool kEncoderInvert[kWheels] = {false, false, true, true};

// --- Power ---
constexpr float kDividerRatio = 133.0f / 33.0f;  // Calculated: (100k + 33k) / 33k
constexpr float kMotorMaxVolts = 7.2f;           // 6 V motors on 2S: average voltage capped (BOM.md motor choice)
constexpr float kBattFullV = 8.4f;               // 2 x 4.2 V
constexpr float kBattWarnV = 6.8f;               // 3.4 V per cell: beep, keep driving
constexpr float kBattCutoffV = 6.4f;             // 3.2 V per cell (rover.json cell_cutoff_v): stop motors
constexpr float kBattRecoverV = 7.0f;            // cut-off clears only above this (cells must be recharged)
constexpr float kBattAbsentV = 5.0f;             // below this: switch off, running on USB only
constexpr uint32_t kBattTripMs = 2000;           // voltage must stay low this long (motor start sags are short)
// D-025 (CP-B4): the motor pack is measured by an INA219 on the carrier (socket U3) across shunt R11. The control
// pack uses the divider on kBatteryPin and the same thresholds (both packs are identical 2S packs).
constexpr uint8_t kInaAddr = 0x41;               // A0 bridged on the module (pcb/carrier.py I2C_ADDRS)
constexpr float kMotorShuntOhm = 0.01f;          // R11, 1 % (Design)
constexpr float kMotorCurrentScale = 1.0f;       // Assumption: set from a multimeter reading at CP-9
constexpr int kInaFailScans = 5;                 // 0.1 s without an answer: the motor pack is no longer watched

// --- Motor driver PWM (Cytron MDD3A accepts up to 20 kHz, Supplier-published) ---
constexpr uint32_t kPwmHz = 20000;
constexpr uint8_t kPwmBits = 10;
constexpr int kPwmMax = (1 << kPwmBits) - 1;

// --- Encoder and wheel ---
// 11 pulses per motor turn per channel (rover.json, Assumption) x 4 edges x gear ratio 34 (Assumption for the
// 170 rpm variant). Measure with the console `cal` command: turn one wheel 10 turns by hand.
constexpr float kDefaultCountsPerRev = 11.0f * 4.0f * 34.0f;
constexpr float kMinCountsPerRev = 200.0f;
constexpr float kMaxCountsPerRev = 20000.0f;
constexpr float kWheelDiameterM = 0.065f;  // rover.json

// --- Closed-loop motion (CP-P6) ---
constexpr float kTrackM = 0.200f;              // wheel track, centre to centre (rover.json frame.track_mm)
constexpr float kSkidTrackFactor = 1.5f;       // Assumption: skid steering turns as if the track were 1.5x wider
                                               // (wheels scrub sideways). Measure: `turn 360` with the IMU off.
constexpr float kMotorRpmAt6V = 170.0f;        // Supplier-published: JGA25-370 6 V 170 rpm variant (no load)
constexpr float kRpmPerVolt = kMotorRpmAt6V / 6.0f;   // Calculated: linear motor, 28.3 rpm per volt
constexpr float kFloorSpeedFactor = 0.85f;     // Assumption: speed on the floor vs no load
constexpr float kMaxWheelRpm = kRpmPerVolt * kMotorMaxVolts * kFloorSpeedFactor;   // about 173 rpm
// The values above are the standard chassis. The off-road pack (CP-O3, D-026) changes the wheels and the gearbox:
// rover_chassis.h reads the active one (console `chassis std|offroad`, service mode, saved).
constexpr float kOffroadWheelDiameterM = 0.100f;   // owner: 100 mm off-road tyres
constexpr float kOffroadMotorRpmAt6V = 77.0f;       // Supplier-published: JGA25-370 1:78 (one seller's 6 V table)
constexpr float kOffroadGearRatio = 78.0f;          // the same table: 3,432 counts per wheel turn
// Tilt guard (CP-O3, IMU accelerometer): sim/offroad_check.py, the off-road robot tips at 45.5 deg at the earliest.
constexpr float kTiltWarnDeg = 20.0f;              // owner's slope target: warn at it
constexpr float kTiltStopDeg = 30.0f;              // stop: 15.5 deg before it would tip
constexpr float kTiltHysteresisDeg = 3.0f;         // the warning clears 3 deg below it
constexpr float kTiltFilterS = 0.2f;               // low-pass on the tilt: a bump does not trip the stop
constexpr int kTiltLevelSamples = 25;              // 0.5 s standing still after start-up = "level"
// Wheel slip (CP-O3): warnings only
constexpr float kSlipMinRpm = 20.0f;               // Assumption: smaller differences are normal
constexpr float kSlipPairFraction = 0.3f;          // Assumption: a wheel 30 % faster than its partner spins
constexpr float kSlipYawMinRadS = 0.5f;            // Assumption: encoders' turn rate against the gyro's
constexpr float kSlipYawFraction = 0.5f;
constexpr float kSlipHoldS = 0.5f;                 // it must last this long to be reported (and to clear)
// Keep moving (CP-T1, owner 2026-11-15)
constexpr float kTractionMargin = 0.15f;           // a spinning wheel may run 15 % faster than its partner...
constexpr float kTractionMinRpm = 10.0f;           // ...plus 10 rpm (Assumption: normal differences stay untouched)
constexpr float kTippedDeg = 60.0f;                // on its side or roof: motors and lift off
constexpr float kUprightDeg = 30.0f;               // moves allowed again under this...
constexpr float kUprightHoldS = 2.0f;              // ...for this long
// Stuck (CP-T2, owner 2026-11-15; thresholds Assumption unless marked)
constexpr float kStallVolts = 3.0f;                // a wheel given at least this (a free wheel would turn ~85 rpm)...
constexpr float kStallRpm = 3.0f;                  // ...turning slower than this...
constexpr float kStallHoldS = 1.0f;                // ...for this long, every driven wheel: stalled
constexpr float kStuckForwardMps = 0.02f;          // the encoders say it drives forward...
constexpr float kStuckLaserTravelM = 0.10f;        // ...10 cm (owner)...
constexpr float kStuckLaserMinM = 0.04f;           // ...and the front distance changed less than this (laser noise)
constexpr float kStuckLaserMinE6M = 0.015f;        // Explorer 6: a gentle ramp comes only 3.4 cm closer in 10 cm (Simulated)
constexpr float kStuckLaserSmoothS = 0.1f;         // Explorer 6: the laser reading smoothed over this (noise) (Design)
constexpr float kStuckLinkMoveDeg = 1.0f;          // Explorer 6: the suspension moved this much: it is climbing (Design)
constexpr float kStuckLinkStirDeg = 0.05f;         // ...under that but this much (one sensor step): watch 10 cm more, once
constexpr float kStuckTurnRadS = 0.3f;             // the wheels turn the robot at least this fast...
constexpr float kStuckTurnEncDeg = 30.0f;          // ...through 30 deg...
constexpr float kStuckTurnGyroFrac = 0.25f;        // ...and the gyro saw less than a quarter of it
constexpr int kRecoverTries = 3;                   // owner
constexpr float kRecoverBackCm = 10.0f;            // owner: back off 10 cm...
constexpr float kRecoverTurnDeg = 20.0f;           // ...aim 20 deg left / right / left (owner)
constexpr float kRecoverSpeedPct = 40.0f;          // recovery moves' speed
constexpr float kRecoverFreeS = 5.0f;              // line following: freed after 5 s without a stuck
constexpr float kStictionVolts = 0.6f;         // Assumption: below this the gearmotor does not start
constexpr float kMoveAccel = 0.5f;             // m/s^2, speed profile for go (gentle: no wheel spin)
constexpr float kTurnAccel = 4.0f;             // rad/s^2, speed profile for turn
constexpr float kGyroWeight = 0.98f;           // heading: 98 % gyro, 2 % encoders (encoders slip in turns)

// --- Laser distance sensors (FYP Pro, CP-P6) ---
// Order: front-left (J15, XSHUT GPIO 0), front-right (J16, XSHUT GPIO 3), front (J17, always on).
constexpr uint8_t kTofAddr[3] = {0x2B, 0x2C, 0x2A};   // after the start-up sequence (pcb/CARRIER.md); 0x29 stays free for the floor
                                                      // sensors behind their hub (CP-N6, D-048)
constexpr uint16_t kTofFarMm = 1200;           // readings above this (or errors) count as "nothing there"
constexpr uint16_t kStopBaseMm = 120;          // obstacle stop: always keep at least this gap...
constexpr float kStopTimeS = 0.4f;             // ...plus the distance covered in this time at the current speed
constexpr uint8_t kImuAddr = 0x68;             // MPU6050 (GY-521), AD0 low
constexpr float kImuYawSign = 1.0f;            // +1: chip up (CAD). -1 if the IMU is mounted upside down

// --- Forklift steering bogie (D-024, CP-S4) ---
// Geometry Calculated from the CAD (cad/rover/out/steering_checks.json); servo figures are Assumptions (typical
// MG996R listing): trim kServoCentreUs and check kSteerServoSign on the bench (CP-9).
constexpr float kFrontAxleXM = 0.075f;         // front axle ahead of the body centre (rover.json axle_x_mm)
constexpr float kSteerWheelbaseM = 0.312f;     // front axle to the bogie's kingpin (CP-S2 CAD)
constexpr float kBogieTrackM = 0.200f;         // bogie wheels, centre to centre (same as the body's track)
constexpr float kSteerMaxDeg = 90.0f;          // bogie swing each way (CP-S2: clear of body and arm)
constexpr float kSteerRateDegS = 120.0f;       // Assumption: well under the servo's no-load 350 deg/s
constexpr float kSteerAlignDeg = 20.0f;        // bogie this far off its angle: the body waits for it
constexpr uint8_t kServoBoardAddr = 0x40;      // PCA9685 on carrier plug J14 (default address)
constexpr uint8_t kSteerServoChannel = 0;
constexpr float kServoHz = 50.0f;
constexpr float kServoCentreUs = 1500.0f;      // Assumption: bogie straight
constexpr float kServoUsPerDeg = 2000.0f / 180.0f;   // Assumption: 500-2500 us for 180 deg
constexpr float kSteerServoSign = 1.0f;        // +1: a longer pulse turns the bogie left; -1 if it turns right
constexpr float kServoTrimMinUs = 1300.0f;     // console `strim` range: the centre may move about +-18 deg
constexpr float kServoTrimMaxUs = 1700.0f;
constexpr uint32_t kServoRefreshMs = 200;      // CP-S7: the servo board is written at least this often (heartbeat)

// --- Forklift lift (CP-11 concept, CP-S7 firmware) ---
// H-bridge (MX1508 / DRV8833 class) on pack header GPIO 41 / 42; the two limit switches, normally closed and in
// series, on GPIO 47 with the pull-up on: low = both closed, high = a limit reached or a wire loose.
// The 8 LEDC channels all drive the wheels, so the lift's inputs use the ESP32-S3's sigma-delta outputs.
constexpr uint8_t kLiftPins[2] = {41, 42};       // H-bridge IN1, IN2
constexpr uint8_t kLiftLimitPin = 47;
constexpr float kLiftUpSign = 1.0f;              // Assumption: +1 = IN1 driven lifts; -1 if the forks go down
constexpr uint32_t kLiftSdmHz = 20000;           // sigma-delta clock (the H-bridge sees pulses at up to 20 kHz)
constexpr float kLiftMaxVolts = 6.0f;            // the N20 is a 6 V motor (FORKLIFT.md firmware rule 2)
constexpr float kLiftMmPerS = 10.4f;             // Calculated at 6 V (sim/forklift_check.py); measure at CP-9
constexpr float kLiftTopMm = 80.0f;              // travel from home (just above the bottom switch) to the top one
constexpr float kLiftMaxTargetMm = 78.0f;        // `fork` targets stop 2 mm short of the top switch
constexpr uint32_t kLiftTimeoutMs = 12000;       // stall guard: the motor's stall current is over the driver's rating
constexpr uint32_t kLiftBackOffMs = 2000;        // backing off a switch must close the loop within this
// Forklift safety locks (CP-F5, owner 2026-11-14 on study/FORKLIFT_MODES.md; OSHA: lift only when stopped, travel
// with the load low; ISO 3691-4: slow when the front detection is muted).
constexpr float kCarryMm = 20.0f;               // owner: the Carry height; above it travel is capped
constexpr float kRaisedSpeedFactor = 0.5f;      // owner: 50 % of top speed above kCarryMm, every mode
constexpr float kCreepMps = 0.14f;              // Calculated from Assumptions (1:5 scale of 0.3 m/s); check at CP-9
constexpr uint16_t kCreepZoneMm = 300;          // owner default: creep while the front laser reads under this
constexpr uint32_t kLiftWaitStopMs = 3000;      // a sketch's liftTo() waits this long for the wheels to stop
// Auto job (CP-F7, owner 2026-11-14): settings from the phone or `job <approach> <turn> <drop>`, saved on the robot.
constexpr float kJobApproachCm = 45.0f;         // default: furthest it drives looking for the box
constexpr float kJobTurnDeg = 90.0f;            // default: turn after backing out, + = left
constexpr float kJobDropCm = 40.0f;             // default: drive this far to the drop-off
constexpr float kJobBackOutCm = 15.0f;          // back out with the box before turning
constexpr float kJobWithdrawCm = 20.0f;         // back away from the set-down box
constexpr float kJobApproachPct = 25.0f;        // approach speed (the creep cap slows it further near the box)
constexpr float kJobSpeedPct = 30.0f;           // other job moves
constexpr uint32_t kJobWarnMs = 2000;           // start warning: beep, then 2 s before the first move (AGV practice)
constexpr uint32_t kJobClearMs = 3000;          // paused for an obstacle: carry on once clear this long
constexpr uint32_t kJobRetriableMs = 30000;     // still blocked after this: wait for a person (job resume)
constexpr float kForkRaisedMm = 10.0f;           // above this, normal stops ramp down instead of braking at once
constexpr uint16_t kForkLoadMm = 90;             // front laser on the carriage: a box on the 80 mm forks reads closer
constexpr uint32_t kForkLoadSteadyMs = 500;      // the reading must stay on one side this long to change the state

// --- Control loop and safety ---
constexpr uint32_t kTickMs = 20;           // 50 Hz scan
constexpr float kRampVoltsPerS = 14.4f;    // 0 to full 7.2 V in 0.5 s (soft start)
constexpr uint32_t kDriveDefaultMs = 1000; // console drive / motor commands run this long by default
constexpr uint32_t kDriveMaxMs = 5000;     // and never longer
constexpr uint32_t kRemoteHoldMs = 300;    // a remote (rc) must resend at least every 300 ms or the robot stops
constexpr uint32_t kWheelStepMs = 2000;    // wstep: default length of the wheel speed step (FYP experiment 1)

}  // namespace rover
