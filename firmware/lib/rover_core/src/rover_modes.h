// Who is in charge of the robot (CP-F6, owner 2026-11-14 on study/FORKLIFT_MODES.md), host-testable.
// Five modes, named after the real ones (VDA 5050 operating modes; ISO 3691-4 automatic / manual / maintenance):
//   Start-up   - booting: packs, lift and steering checked; nothing may move (VDA STARTUP)
//   Manual     - a person drives: console, phone, ROS 2, a sketch (VDA MANUAL)
//   Auto job   - the robot runs a pick-and-drop job by itself; a person may pause or stop it (VDA AUTOMATIC, CP-F7)
//   Taken over - a person drives in the middle of a job; the job waits to be resumed (VDA INTERVENED)
//   Service    - on the stand, from the console only: self-test, cal, single motors, servo trim (VDA SERVICE)
// PLC view: a mode selector with permissives; each transition has a condition, and a refused one says why.
// CP-V8a (D-045 2, 5): Service may also be entered from Start-up (bench work before the start-up gate passes) and
// leaving it returns there; the six-wheel settings (ctrim, azero, bpid, kpot, kstroke) change only in Service.
#pragma once
#include <stdint.h>

#include "rover_console.h"

namespace rover {

enum class OpMode : uint8_t { kStartup, kManual, kAuto, kTakenOver, kService };

inline const char* op_mode_name(OpMode m) {
  switch (m) {
    case OpMode::kStartup: return "start-up";
    case OpMode::kManual: return "manual";
    case OpMode::kAuto: return "auto job";
    case OpMode::kTakenOver: return "taken over";
    case OpMode::kService: return "service";
  }
  return "?";
}

// Bench commands: only in Service (the robot on its stand). `strim` alone (show) is allowed anywhere.
inline bool is_bench_cmd(const Command& c) {
  switch (c.cmd) {
    case Cmd::kTest: case Cmd::kCal: case Cmd::kMotor:
      return true;
    case Cmd::kServoTrim:
      return c.a > 0.0f;                 // setting the centre or direction
    case Cmd::kChassis:
      return c.a > 0.0f;                 // CP-O3: changing the wheels and gearbox is bench work
    case Cmd::kCornerTrim:               // CP-V8a (D-045 5): six-wheel settings; showing them works anywhere
      return c.wheel >= 0;
    case Cmd::kAngleZero:
    case Cmd::kBoardStep: case Cmd::kLevel: case Cmd::kCurrentZero:   // CP-V8c: bench work, robot on its stand
      return true;
    case Cmd::kCornerScale: case Cmd::kAngleSign:                       // CP-V8c: setting; showing works anywhere
      return c.wheel >= 0;
    case Cmd::kBoardPid: case Cmd::kKneePot: case Cmd::kKneeStroke:
      return c.a > 0.0f;
    default:
      return false;
  }
}

class ModeMachine {
 public:
  OpMode mode() const { return mode_; }
  const char* why() const { return why_; }   // the reason for the last refusal

  // Start-up ends when setup() has finished its checks.
  void started() {
    started_ = true;
    if (mode_ == OpMode::kStartup) mode_ = OpMode::kManual;
  }
  bool start_done() const { return started_; }

  // Service: from Manual (or Start-up, CP-V8a), with the robot standing and the lift still (the caller stops
  // everything first).
  bool enter_service(bool wheels_moving, bool lift_busy) {
    if (mode_ == OpMode::kService) return ok();
    if (mode_ != OpMode::kManual && mode_ != OpMode::kStartup) return refuse("finish or stop the job first");
    if (wheels_moving || lift_busy) return refuse("the robot is still moving: stop it first");
    mode_ = OpMode::kService;
    return ok();
  }
  bool leave_service() {
    if (mode_ != OpMode::kService) return refuse("not in service mode");
    mode_ = started_ ? OpMode::kManual : OpMode::kStartup;
    return ok();
  }

  // Auto job (CP-F7): from Manual only.
  bool start_job() {
    if (mode_ == OpMode::kService) return refuse("service mode: type service off first");
    if (mode_ != OpMode::kManual) return refuse(mode_ == OpMode::kStartup ? "still starting" : "a job is running");
    mode_ = OpMode::kAuto;
    return ok();
  }
  // A person drives in the middle of a job; the job waits.
  bool take_over() {
    if (mode_ != OpMode::kAuto) return refuse("no job running");
    mode_ = OpMode::kTakenOver;
    return ok();
  }
  bool resume_job() {
    if (mode_ != OpMode::kTakenOver) return refuse("no job taken over");
    mode_ = OpMode::kAuto;
    return ok();
  }
  // The job finished, failed or was stopped: back to Manual.
  void job_ended() {
    if (mode_ == OpMode::kAuto || mode_ == OpMode::kTakenOver) mode_ = OpMode::kManual;
  }

  // --- Permissives ---
  // The console: everything but bench commands outside Service; in Start-up nothing moves yet.
  bool console_allows(const Command& c) {
    if (c.cmd == Cmd::kService || c.cmd == Cmd::kStop || c.cmd == Cmd::kHelp || c.cmd == Cmd::kStatus) return ok();
    if (mode_ == OpMode::kStartup && (is_motion_cmd(c.cmd) || is_lift_cmd(c.cmd))) return refuse("still starting");
    if (is_bench_cmd(c) && mode_ != OpMode::kService) return refuse("type service first (robot on its stand)");
    if (mode_ == OpMode::kAuto && (is_motion_cmd(c.cmd) || is_lift_cmd(c.cmd)))
      return refuse("a job is running: pause it or take over first");
    return ok();
  }
  // Phones and the ROS 2 bridge: may watch and STOP in every mode; may move only in Manual (and Taken over).
  bool remote_may_move() {
    if (mode_ == OpMode::kService) return refuse("service mode: phones may only watch and STOP");
    if (mode_ == OpMode::kStartup) return refuse("still starting");
    if (mode_ == OpMode::kAuto) return refuse("a job is running: pause it or take over first");
    return ok();
  }
  // A student's sketch may move the robot in Manual only.
  bool sketch_may_move() const { return mode_ == OpMode::kManual || mode_ == OpMode::kTakenOver; }

 private:
  bool ok() {
    why_ = "";
    return true;
  }
  bool refuse(const char* why) {
    why_ = why;
    return false;
  }
  OpMode mode_ = OpMode::kStartup;
  bool started_ = false;                 // the start-up gate has passed once
  const char* why_ = "";
};

}  // namespace rover
