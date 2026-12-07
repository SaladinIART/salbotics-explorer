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
// slipped about 2 cm at every start (CP-V13 test). Not simulated: the setups, caps and guards (CP-V14), the battery.
//
// PLC view: the same function block (rover2.h) is called from a different task; only its I/O mapping changed.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover2.h"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"

namespace r2 = rover::r2;
using std_msgs::msg::Float64;

namespace {
constexpr double kTickS = 0.020;                       // Design: the brain's 20 ms scan (kTickMs)
constexpr double kRampFullPerS = 14.4 / 7.2;           // Design (rover_config.h): full scale in 0.5 s
constexpr double kAccelMps2 = kRampFullPerS * 0.50;    // Design: full = the 0.50 m/s Flat cap
constexpr double kAccelRadS2 = kAccelMps2 / r2::kHalfTrack;
constexpr double kWheelR = r2::kWheelD / 2.0;          // Calculated (CP-R1): 130 mm wheels
constexpr double kDeg = M_PI / 180.0;
constexpr double kKneeLoRad = -21.8 * kDeg;            // CAD (rover2_links.json): knee travel ends
constexpr double kKneeHiRad = 23.6 * kDeg;
constexpr double kKneeStrokeS = 6.25;                  // Supplier-published: L16 50 mm at 8 mm/s
constexpr double kKneeRadS = (kKneeHiRad - kKneeLoRad) / kKneeStrokeS;
constexpr double kKneeDrivePot = 500.0;                // Design: drive height
constexpr double kLaserFovRad = 25.0 * kDeg;           // Supplier-published: VL53L0X
constexpr double kLaserMinM = 0.03, kLaserMaxM = 1.2;  // Supplier-published: VL53L0X (1.2 m, as the SIL)

// Order as rover2.h: wheels RL, ML, FL, RR, MR, FR; corners (servos) FL, FR, RL, RR.
const std::array<std::string, r2::kWheels6> kWheelName = {"wheel_RL", "wheel_ML", "wheel_FL",
                                                          "wheel_RR", "wheel_MR", "wheel_FR"};
const std::array<std::string, r2::kServos> kCornerName = {"corner_FL", "corner_FR", "corner_RL", "corner_RR"};
const std::array<std::string, 3> kLaser = {"front", "front_left", "front_right"};

// Knee pot (0-1000, up = body high) <-> knee joint angle: up is the joint's low end (as sim/sil/sil.py).
double knee_rad(double pot) { return kKneeHiRad - std::clamp(pot, 0.0, 1000.0) / 1000.0 * (kKneeHiRad - kKneeLoRad); }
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
    pub_imu_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
    for (size_t k = 0; k < kLaser.size(); ++k) {
      pub_range_[k] = create_publisher<sensor_msgs::msg::Range>("range/" + kLaser[k], 10);
      sub_scan_[k] = create_subscription<sensor_msgs::msg::LaserScan>(
          "e6/laser_" + kLaser[k], rclcpp::SensorDataQoS(),
          [this, k](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { on_scan(k, *m); });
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
    timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(20), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "Explorer 6 sim: firmware rover2.h kinematics, tightest arc radius %.3f m",
                r2::min_radius());
  }

 private:
  void tick() {
    double v = 0.0, w = 0.0;
    if (have_cmd_ && (now() - last_cmd_).seconds() <= cmd_timeout_) {
      v = v_;
      w = w_;
    }
    v_out_ += std::clamp(v - v_out_, -kAccelMps2 * kTickS, kAccelMps2 * kTickS);
    w_out_ += std::clamp(w - w_out_, -kAccelRadS2 * kTickS, kAccelRadS2 * kTickS);
    const r2::Cmd c = r2::kinematics((float)v_out_, (float)w_out_);
    const float k = tracker_.step(c, (float)kTickS);       // 0..1: wheels wait for the corners
    for (int i = 0; i < r2::kWheels6; ++i) {
      Float64 m;
      m.data = c.idle ? 0.0 : c.wheel_mps[i] * k / kWheelR;  // rad/s, forward positive (axis +y)
      pub_wheel_[i]->publish(m);
    }
    for (int s = 0; s < r2::kServos; ++s) {
      Float64 m;
      m.data = tracker_.angle(s);                          // the servo's own speed limit, as the brain models it
      pub_corner_[s]->publish(m);
    }
    const double step = kKneeRadS * kTickS;
    const double e = knee_target_ - knee_at_;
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

  void on_scan(size_t k, const sensor_msgs::msg::LaserScan& m) {
    double best = std::numeric_limits<double>::infinity();
    for (float r : m.ranges)
      if (std::isfinite(r) && r >= kLaserMinM && r <= kLaserMaxM) best = std::min(best, (double)r);
    sensor_msgs::msg::Range rg;
    rg.header.stamp = m.header.stamp;
    rg.header.frame_id = "laser_" + kLaser[k];
    rg.radiation_type = sensor_msgs::msg::Range::INFRARED;
    rg.field_of_view = kLaserFovRad;
    rg.min_range = kLaserMinM;
    rg.max_range = kLaserMaxM;
    rg.range = best;
    pub_range_[k]->publish(rg);
  }

  double cmd_timeout_;
  double v_ = 0.0, w_ = 0.0, v_out_ = 0.0, w_out_ = 0.0;
  bool have_cmd_ = false, have_js_ = false;
  rclcpp::Time last_cmd_{0, 0, RCL_ROS_TIME}, last_odom_{0, 0, RCL_ROS_TIME};
  r2::SteerTracker tracker_;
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
  std::array<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr, 3> sub_scan_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
  rclcpp::Subscription<Float64>::SharedPtr sub_knees_;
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
