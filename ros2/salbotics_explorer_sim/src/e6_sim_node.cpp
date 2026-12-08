// Explorer 6 in Gazebo (CP-V13, D-040): the ROS 2 side of the simulated robot.
//
// Owner grill 2026-12-07: /cmd_vel is turned into six wheel speeds and four corner angles by the firmware's own maths
// (firmware/lib/rover_core/src/rover2.h: r2::kinematics, the tightest-arc clamp, spin on the spot, and SteerTracker,
// which slows the wheels until the corners line up), so the simulated robot turns exactly like the brain drives it.
// /odom comes from the simulated wheel speeds and corner angles through r2::measured_twist, as on the robot (it drifts
// on slip the same way); Gazebo's true pose is on /odom/ground_truth (bridged) to show the error. Each laser is a
// 25 deg cone of 7 x 7 rays; the nearest return is published as sensor_msgs/Range, like the robot bridge
// (REP 117: nothing within reach = +inf). The knees hold at drive height (pot 500) and follow /knees (0-1000, the
// firmware's pot scale, up = body high) at the L16's 6.25 s stroke.
// The brain's soft start is copied: 0 to full in 0.5 s (rover_config.h kRampVoltsPerS 14.4 V/s of 7.2 V), full being
// the 0.50 m/s Flat cap, so 1.0 m/s2 and, at a wheel 0.25 m out, 4 rad/s2; without it the wheels jumped to speed and
// slipped about 2 cm at every start (CP-V13 test). Not simulated: the battery.
//
// CP-V14 (owner grill 2026-12-08): the node is a mini-brain. It calls the firmware's own setups and guards in the
// brain's scan order (SalboticsRobot.cpp): IMU -> TiltGuard (level learnt standing still at start-up) and TiltHold;
// the laser floor rule (setups::floor_mask) and the obstacle stop (obstacle_ahead, 145 mm setback) when the setup has
// it, a trip clearing the command as all_stop does; the twist into the virtual skid wheels with the tilt hold's 20 %
// cap; the setup's speed limit (speed_limit / speed_cap_factor), the Flat tilt warning, the Kerb close note and the
// Kerb gate (front wheel amps from the e6_wheel_current plugin); tilt_creep while held; the soft start; Rover2::step
// with the setup's steering rule. /setup (std_msgs/String: flat, rough, slope, kerb) goes through setups::Selector;
// every message the brain would print is published on /robot/note (std_msgs/String).
//
// PLC view: the same function blocks (rover2.h, rover_setups.h, rover_safety.h) are called from a different task in
// the same rung order; only their I/O mapping changed.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <cstdarg>
#include <cstdio>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover2.h"
#include "rover_chassis.h"
#include "rover_safety.h"
#include "rover_setups.h"
#include "rover_speed.h"
#include "rover_tof.h"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"

namespace r2 = rover::r2;
namespace setups = rover::setups;
namespace safety = rover::safety;
using std_msgs::msg::Float64;
using std_msgs::msg::String;

namespace {
constexpr double kTickS = 0.020;                       // Design: the brain's 20 ms scan (kTickMs)
constexpr double kRampFullPerS = 14.4 / 7.2;           // Design (rover_config.h): full scale in 0.5 s
constexpr double kAccelMps2 = kRampFullPerS * 0.50;    // Design: full = the 0.50 m/s Flat cap
constexpr double kWheelR = r2::kWheelD / 2.0;          // Calculated (CP-R1): 130 mm wheels
constexpr double kDeg = M_PI / 180.0;
constexpr double kKneeLoRad = -21.8 * kDeg;            // CAD (rover2_links.json): knee travel ends
constexpr double kKneeHiRad = 23.6 * kDeg;
constexpr double kKneeStrokeS = 6.25;                  // Supplier-published: L16 50 mm at 8 mm/s
constexpr double kKneeRadS = (kKneeHiRad - kKneeLoRad) / kKneeStrokeS;
constexpr double kKneeDrivePot = 500.0;                // Design: drive height
constexpr double kLaserFovRad = 25.0 * kDeg;           // Supplier-published: VL53L0X
constexpr double kImuDlpfHz = 44.0;                    // Design (firmware): the MPU6050 DLPF setting 3
constexpr double kLaserMinM = 0.03, kLaserMaxM = 1.2;  // Supplier-published: VL53L0X (1.2 m, as the SIL)

// Order as rover2.h: wheels RL, ML, FL, RR, MR, FR; corners (servos) FL, FR, RL, RR.
const std::array<std::string, r2::kWheels6> kWheelName = {"wheel_RL", "wheel_ML", "wheel_FL",
                                                          "wheel_RR", "wheel_MR", "wheel_FR"};
const std::array<std::string, r2::kServos> kCornerName = {"corner_FL", "corner_FR", "corner_RL", "corner_RR"};
const std::array<std::string, 3> kLaser = {"front", "front_left", "front_right"};
const std::array<int, 3> kTofIndex = {2, 0, 1};        // rover_tof.h order: 0 left, 1 right, 2 front

// Knee pot (0-1000, up = body high) <-> knee joint angle: up is the joint's low end (as sim/sil/sil.py).
double knee_rad(double pot) { return kKneeHiRad - std::clamp(pot, 0.0, 1000.0) / 1000.0 * (kKneeHiRad - kKneeLoRad); }
double knee_pot(double rad) { return std::clamp((kKneeHiRad - rad) / (kKneeHiRad - kKneeLoRad) * 1000.0, 0.0, 1000.0); }
}  // namespace

class E6Sim : public rclcpp::Node {
 public:
  E6Sim() : Node("e6_sim") {
    cmd_timeout_ = declare_parameter("cmd_timeout", 0.5);   // Design: as the robot bridge
    for (int i = 0; i < r2::kWheels6; ++i)
      pub_wheel_[i] = create_publisher<Float64>("e6/" + kWheelName[i] + "/cmd_vel", 10);
    for (int s = 0; s < r2::kServos; ++s)
      pub_corner_[s] = create_publisher<Float64>("e6/" + kCornerName[s] + "/cmd_pos", 10);
    pub_knee_[0] = create_publisher<Float64>("e6/knee_L/cmd_pos", 10);
    pub_knee_[1] = create_publisher<Float64>("e6/knee_R/cmd_pos", 10);
    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    pub_note_ = create_publisher<String>("robot/note", rclcpp::QoS(50).reliable());
    for (int i = 0; i < r2::kWheels6; ++i)
      sub_amps_[i] = create_subscription<Float64>("e6/" + kWheelName[i] + "/current", rclcpp::SensorDataQoS(),
                                                  [this, i](Float64::ConstSharedPtr m) { amps_[i] = m->data; });
    sub_setup_ = create_subscription<String>("setup", 10, [this](String::ConstSharedPtr m) { on_setup(m->data); });
    pub_imu_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
    for (size_t k = 0; k < kLaser.size(); ++k) {
      pub_range_[k] = create_publisher<sensor_msgs::msg::Range>("range/" + kLaser[k], 10);
      // The whole 7 x 7 cone as points: the bridged LaserScan carries one row of 7 only, which passed over a 150 mm
      // kerb (CP-V14 test).
      sub_scan_[k] = create_subscription<sensor_msgs::msg::PointCloud2>(
          "e6/laser_" + kLaser[k] + "/points", rclcpp::SensorDataQoS(),
          [this, k](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { on_scan(k, *m); });
    }
    sub_cmd_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
          v_ = m->linear.x;
          w_ = m->angular.z;
          last_cmd_ = now();
          have_cmd_ = true;
        });
    sub_knees_ = create_subscription<Float64>("knees", 10, [this](Float64::ConstSharedPtr m) {
      knee_target_ = knee_rad(m->data);
    });
    sub_js_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::ConstSharedPtr m) { on_js(*m); });
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
        "e6/imu", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
          auto out = *m;
          out.header.frame_id = "imu_link";
          pub_imu_->publish(out);
          // The MPU6050's own 44 Hz low-pass (firmware rover_odom.h kDlpf44Hz), first order, on the 1 kHz Gazebo
          // IMU: without it the wheels' contact chatter (+-5 m/s2) read as 9-15 deg of tilt on a flat floor and
          // tripped the Flat warning and the 30 deg hold on stones (CP-V14 test).
          const double a[3] = {m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z};
          const double t = rclcpp::Time(m->header.stamp).seconds();
          const double dt = have_imu_ ? std::clamp(t - imu_t_, 0.0, 0.1) : 0.0;
          const double k = have_imu_ ? dt / (1.0 / (2.0 * M_PI * kImuDlpfHz) + dt) : 1.0;
          for (int j = 0; j < 3; ++j) acc_[j] += k * (a[j] - acc_[j]);
          imu_t_ = t;
          have_imu_ = true;
        });
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    geometry_msgs::msg::TransformStamped t;                 // the URDF's root is `body`; the robot's frame is base_link
    t.header.stamp = now();
    t.header.frame_id = "base_link";
    t.child_frame_id = "body";
    t.transform.rotation.w = 1.0;
    static_tf_->sendTransform(t);
    knee_target_ = knee_at_ = knee_rad(kKneeDrivePot);
    rover::set_chassis(rover::ChassisType::kRover2);       // max_wheel_mps(): the six-wheel's 0.52 m/s
    tof_mm_.fill(rover::kTofFarMm);
    obst_mm_.fill(rover::kTofFarMm);
    timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(20), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "Explorer 6 sim: firmware rover2.h kinematics, tightest arc radius %.3f m; setup %s",
                r2::min_radius(), sel_.row_now().name);
  }

 private:
  void note(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    String m;
    m.data = buf;
    pub_note_->publish(m);
    RCLCPP_INFO(get_logger(), "%s", buf);
  }

  // The brain's all_stop: the command is dropped (a new one is needed) and the wheels stop now, not down the ramp.
  void all_stop(const char* why) {
    have_cmd_ = false;
    l_out_ = r_out_ = 0.0;
    note("Stopped: %s", why);
  }

  bool moving() const {                                  // E6_MOTION 3: any wheel over 0.5 rpm
    for (float v : wheel_mps_)
      if (std::fabs(v) * 60.0 / (M_PI * r2::kWheelD) > setups::kMovingRpm) return true;
    return false;
  }

  void on_setup(const std::string& name) {
    setups::Setup want;
    if (!setups::from_name(name.c_str(), &want)) {
      note("Setup '%s' unknown: flat, rough, slope or kerb.", name.c_str());
      return;
    }
    setups::Context cx;
    cx.moving = moving();
    for (int s = 0; s < r2::kServos; ++s) cx.max_corner_deg = std::max(cx.max_corner_deg, std::fabs(rover_.corner_deg(s)));
    cx.tilt_known = tilt_.level_known();
    cx.tilt_deg = tilt_.angle_deg();
    const char* why = sel_.request(setups::Source::kConsole, want, cx);
    if (why) note("Setup %s refused: %s.", name.c_str(), why);
    else note("Setup: %s.", sel_.row_now().name);
  }

  void tick() {
    const float dt = (float)kTickS;
    // 1. IMU: level learnt standing still after start-up, then the tilt and the held stop (30 deg on, 27 off)
    if (have_imu_) {
      if (!tilt_.level_known()) {
        if (!moving() && !have_cmd_) tilt_.learn_level(acc_[0], acc_[1], acc_[2]);
        if (tilt_.level_known()) note("Level learnt: tilt guard on.");
      } else {
        tilt_.update(acc_[0], acc_[1], acc_[2], dt);
        const int th = hold_.update(true, tilt_.angle_deg());
        if (th > 0) {
          char why[96];
          snprintf(why, sizeof why, "tilted %.0f deg: held; drive it off by hand (rc / pad) at up to 20 %%",
                   tilt_.angle_deg());
          all_stop(why);
        } else if (th < 0) {
          note("Tilt under 27 deg: full speed again.");
        }
      }
    }
    // 2. Lasers through the floor rule (knee position), then the obstacle stop on a forward command
    const uint16_t knee_pm = (uint16_t)std::lround(knee_pot(knee_at_));
    setups::floor_mask(tof_mm_.data(), obst_mm_.data(), 3, knee_pm, rover::kTofFarMm);
    if (have_cmd_ && (now() - last_cmd_).seconds() > cmd_timeout_) have_cmd_ = false;
    double v = have_cmd_ ? v_ : 0.0, w = have_cmd_ ? w_ : 0.0;
    if (have_cmd_ && sel_.row_now().obstacle_stop && v > 0.0) {
      const int k = rover::obstacle_ahead(obst_mm_.data(), std::fabs(v_meas_), true, false, setups::kLaserSetbackMm);
      if (k >= 0) {
        char why[64];
        snprintf(why, sizeof why, "obstacle %u mm ahead (%s sensor)", obst_mm_[k],
                 k == 2 ? "front" : (k == 0 ? "left" : "right"));
        all_stop(why);
        v = w = 0.0;
      }
    }
    // 3. The twist into the virtual skid wheels; the tilt hold leaves a person 20 %
    const double half = 0.5 * w * rover::kTrackM * rover::kSkidTrackFactor;
    double cap = hold_.cap();
    double left = (v - half) * cap, right = (v + half) * cap;
    // 4. The setup's guards (E6_MOTION section 4)
    const bool tk = tilt_.level_known();
    const float td = tilt_.angle_deg();
    const setups::Setup su = sel_.active();
    const float f = setups::speed_cap_factor((float)left, (float)right, setups::speed_limit(su, tk, td, knee_pm));
    left *= f;
    right *= f;
    if (knees_low_.rose(setups::knees_low(knee_pm)))
      note("Knees low: speed capped to %.2f m/s.", setups::kKneeLowCapMps);
    if (flat_warn_.rose(setups::flat_warn(su, tk, td, knee_pm)))
      note("Tilt %.0f deg: select Slope. Speed capped to %.2f m/s.", td, setups::kFlatTiltCapMps);
    const bool kerb = su == setups::Setup::kKerb;
    const uint16_t near_mm = std::min({obst_mm_[0], obst_mm_[1], obst_mm_[2]});
    if (kerb_close_.rose(kerb && near_mm < setups::kKerbWarnMm)) note("Kerb close: keep straight.");
    const float front_a = (float)std::max(amps_[2], amps_[5]);   // FL, FR
    const float vcmd = (float)(0.5 * (left + right));
    const bool refuse = gate_.step(kerb, vcmd, moving(), tk, td, obst_mm_[2], front_a, dt) && vcmd > 0.0f;
    if (refuse) left = right = 0.0;
    if (kerb_refused_.rose(refuse))
      note("Forward refused: tilt over 13.7 deg before the front wheels touch the kerb; back off.");
    if (hold_.held()) {                                  // only the way off the tilt, at up to 20 %
      float lr[2] = {(float)left, (float)right};
      safety::tilt_creep(lr, 2, rover::max_wheel_mps(), tilt_.nose_up());
      left = lr[0];
      right = lr[1];
    }
    // 5. Soft start, then Rover2 with the setup's steering rule
    l_out_ += std::clamp(left - l_out_, -kAccelMps2 * kTickS, kAccelMps2 * kTickS);
    r_out_ += std::clamp(right - r_out_, -kAccelMps2 * kTickS, kAccelMps2 * kTickS);
    const uint16_t knee_cmd = hold_.held() ? (uint16_t)knee_pm : (uint16_t)std::lround(knee_pot(knee_target_));
    const r2::Rover2::Out o = rover_.step((float)l_out_, (float)r_out_, false, knee_cmd, false, dt, sel_.row_now().steer);
    if (steer_limited_.rose(o.steer_limited))
      note("Setup %s: turn changed (%s).", sel_.row_now().name,
           sel_.row_now().steer == r2::Steering::kStraight ? "straight only" : "arcs only, no spin");
    for (int i = 0; i < r2::kWheels6; ++i) {
      Float64 m;
      m.data = r2::rpm_x10_to_mps(o.drive.wheel_rpm_x10[i]) / kWheelR;   // rad/s, forward positive (axis +y)
      pub_wheel_[i]->publish(m);
    }
    for (int s = 0; s < r2::kServos; ++s) {
      Float64 m;
      m.data = rover_.corner_deg(s) * kDeg;              // the servo's own speed limit, as the brain models it
      pub_corner_[s]->publish(m);
    }
    const double target = hold_.held() ? knee_at_ : knee_target_;
    const double step = kKneeRadS * kTickS;
    const double e = target - knee_at_;
    knee_at_ += std::fabs(e) <= step ? e : std::copysign(step, e);
    for (auto& p : pub_knee_) {
      Float64 m;
      m.data = knee_at_;
      p->publish(m);
    }
    publish_odom();
  }

  void on_js(const sensor_msgs::msg::JointState& m) {
    for (size_t j = 0; j < m.name.size(); ++j) {
      for (int i = 0; i < r2::kWheels6; ++i)
        if (m.name[j] == kWheelName[i] + "_joint" && j < m.velocity.size()) wheel_mps_[i] = m.velocity[j] * kWheelR;
      for (int s = 0; s < r2::kServos; ++s)
        if (m.name[j] == kCornerName[s] + "_joint" && j < m.position.size()) steer_[s] = m.position[j];
    }
    have_js_ = true;
  }

  void publish_odom() {
    const rclcpp::Time t = now();
    if (!have_js_) return;
    float v = 0.0f, w = 0.0f;
    r2::measured_twist(wheel_mps_.data(), steer_.data(), 0x3F, &v, &w);
    v_meas_ = v;
    if (last_odom_.nanoseconds() > 0) {
      const double dt = (t - last_odom_).seconds();
      const double mid = yaw_ + 0.5 * w * dt;
      x_ += v * std::cos(mid) * dt;
      y_ += v * std::sin(mid) * dt;
      yaw_ += w * dt;
    }
    last_odom_ = t;
    nav_msgs::msg::Odometry o;
    o.header.stamp = t;
    o.header.frame_id = "odom";
    o.child_frame_id = "base_link";
    o.pose.pose.position.x = x_;
    o.pose.pose.position.y = y_;
    o.pose.pose.orientation.z = std::sin(yaw_ / 2);
    o.pose.pose.orientation.w = std::cos(yaw_ / 2);
    o.twist.twist.linear.x = v;
    o.twist.twist.angular.z = w;
    pub_odom_->publish(o);
    geometry_msgs::msg::TransformStamped tf;
    tf.header = o.header;
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = x_;
    tf.transform.translation.y = y_;
    tf.transform.rotation = o.pose.pose.orientation;
    tf_->sendTransform(tf);
  }

  void on_scan(size_t k, const sensor_msgs::msg::PointCloud2& m) {
    double best = std::numeric_limits<double>::infinity();
    sensor_msgs::PointCloud2ConstIterator<float> x(m, "x"), y(m, "y"), z(m, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      const double r = std::sqrt((double)*x * *x + (double)*y * *y + (double)*z * *z);
      if (std::isfinite(r) && r >= kLaserMinM && r <= kLaserMaxM) best = std::min(best, r);
    }
    sensor_msgs::msg::Range rg;
    rg.header.stamp = m.header.stamp;
    rg.header.frame_id = "laser_" + kLaser[k];
    rg.radiation_type = sensor_msgs::msg::Range::INFRARED;
    rg.field_of_view = kLaserFovRad;
    rg.min_range = kLaserMinM;
    rg.max_range = kLaserMaxM;
    rg.range = best;
    pub_range_[k]->publish(rg);
    tof_mm_[kTofIndex[k]] = std::isfinite(best) ? (uint16_t)std::min(best * 1000.0, (double)rover::kTofFarMm)
                                                : rover::kTofFarMm;
  }

  double cmd_timeout_;
  double v_ = 0.0, w_ = 0.0, l_out_ = 0.0, r_out_ = 0.0, v_meas_ = 0.0;
  bool have_imu_ = false;
  double imu_t_ = 0.0;
  std::array<double, 3> acc_{};
  std::array<double, r2::kWheels6> amps_{};
  std::array<uint16_t, 3> tof_mm_{}, obst_mm_{};
  r2::Rover2 rover_;
  rover::TiltGuard tilt_;
  safety::TiltHold hold_;
  setups::Selector sel_;
  setups::KerbGate gate_;
  setups::Edge flat_warn_, kerb_close_, kerb_refused_, steer_limited_, knees_low_;
  bool have_cmd_ = false, have_js_ = false;
  rclcpp::Time last_cmd_{0, 0, RCL_ROS_TIME}, last_odom_{0, 0, RCL_ROS_TIME};
  double knee_target_ = 0.0, knee_at_ = 0.0;
  std::array<float, r2::kWheels6> wheel_mps_{};
  std::array<float, r2::kServos> steer_{};
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
  std::array<rclcpp::Publisher<Float64>::SharedPtr, r2::kWheels6> pub_wheel_;
  std::array<rclcpp::Publisher<Float64>::SharedPtr, r2::kServos> pub_corner_;
  std::array<rclcpp::Publisher<Float64>::SharedPtr, 2> pub_knee_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr, 3> pub_range_;
  std::array<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr, 3> sub_scan_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
  rclcpp::Subscription<Float64>::SharedPtr sub_knees_;
  rclcpp::Subscription<String>::SharedPtr sub_setup_;
  std::array<rclcpp::Subscription<Float64>::SharedPtr, r2::kWheels6> sub_amps_;
  rclcpp::Publisher<String>::SharedPtr pub_note_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<E6Sim>());
  rclcpp::shutdown();
  return 0;
}
