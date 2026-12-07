#!/usr/bin/env python3
"""CP-V13 drive check: run with the sim launched (gui:=false is fine).

    ros2 run salbotics_explorer_sim drive_check.py [out.json]

Drives the simulated Explorer 6 through /cmd_vel and compares with Gazebo's true pose (/odom/ground_truth):
  1. forward until /odom reads 1.00 m at 0.30 m/s: /odom against the true distance (the hardware test's 3 cm),
     and the front laser against the box face's true gap;
  2. a spin on the spot at 0.5 rad/s and 3. an arc at 0.30 m/s, 0.5 rad/s: the true turn rate against the asked one;
  4. /knees 1000 (body up): both knees reach the up end in the L16's 6.25 s stroke (+1 s), and the differential bar
     holds rocker_R = -rocker_L throughout.
Every result is Simulated; the limits are Design.
"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Range
from std_msgs.msg import Float64

BOX_FACE_X = 1.6          # Design (worlds/flat.sdf): the box's near face, 1.6 m ahead of the spawn point
LASER_FRONT_X = 0.1718    # CAD (rover2_links.json): the front laser, ahead of the body origin
KNEE_UP_RAD = math.radians(-21.8)   # CAD: the knee's up end (pot 1000)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Check(Node):
    def __init__(self):
        super().__init__("e6_drive_check", parameter_overrides=[rclpy.Parameter("use_sim_time", value=True)])
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.pub_knees = self.create_publisher(Float64, "knees", 10)
        self.odom = self.gt = None
        self.range_front = None
        self.js = {}
        self.bar_err = 0.0
        self.create_subscription(Odometry, "odom", lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(Odometry, "odom/ground_truth", lambda m: setattr(self, "gt", m), 10)
        self.create_subscription(Range, "range/front", lambda m: setattr(self, "range_front", m.range), 10)
        self.create_subscription(JointState, "joint_states", self.on_js, qos_profile_sensor_data)

    def on_js(self, m):
        self.js = dict(zip(m.name, m.position))
        if "rocker_L_joint" in self.js and "rocker_R_joint" in self.js:
            self.bar_err = max(self.bar_err, abs(self.js["rocker_L_joint"] + self.js["rocker_R_joint"]))

    def sim_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def spin_for(self, s, v=None, w=None, until=None):
        t0 = self.sim_now()
        while rclpy.ok() and self.sim_now() - t0 < s:
            if v is not None:
                m = Twist()
                m.linear.x, m.angular.z = float(v), float(w)
                self.pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.02)
            if until and until():
                return True
        return False

    def gt_pose(self):
        p = self.gt.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def turn_rate(self, v, w, settle=1.5, hold=4.0):
        self.spin_for(settle, v, w)
        x0, y0, a0 = self.gt_pose()
        t0 = self.sim_now()
        total, last = 0.0, a0
        while self.sim_now() - t0 < hold:
            self.spin_for(0.1, v, w)
            a = self.gt_pose()[2]
            total += math.atan2(math.sin(a - last), math.cos(a - last))
            last = a
        x1, y1, _ = self.gt_pose()
        rate = total / (self.sim_now() - t0)
        self.spin_for(1.0, 0.0, 0.0)
        return rate, math.hypot(x1 - x0, y1 - y0)


def main():
    out_path = sys.argv[1] if len(sys.argv) > 1 else None
    rclpy.init()
    n = Check()
    deadline = time.time() + 60
    while (n.odom is None or n.gt is None or not n.js) and time.time() < deadline:
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.odom is None or n.gt is None:
        print("no /odom or /odom/ground_truth: is the sim running?")
        sys.exit(2)
    n.spin_for(2.0, 0.0, 0.0)                                   # settle on the floor
    gx0, gy0, _ = n.gt_pose()
    ox0 = n.odom.pose.pose.position.x
    t0 = n.sim_now()
    n.spin_for(8.0, 0.30, 0.0, until=lambda: n.odom.pose.pose.position.x - ox0 >= 1.0)
    t_drive = n.sim_now() - t0
    n.spin_for(1.5, 0.0, 0.0)
    gx, gy, gyaw = n.gt_pose()
    odom_m = n.odom.pose.pose.position.x - ox0
    true_m = math.hypot(gx - gx0, gy - gy0)
    expect_gap = BOX_FACE_X - (gx + LASER_FRONT_X * math.cos(gyaw))
    fwd = {"odom_m": round(odom_m, 3), "true_m": round(true_m, 3), "odom_error_m": round(abs(odom_m - true_m), 3),
           "sideways_m": round(abs(gy - gy0), 3), "time_s": round(t_drive, 2),
           "laser_front_m": None if n.range_front is None else round(n.range_front, 3),
           "laser_expected_m": round(expect_gap, 3)}
    fwd["pass"] = (fwd["odom_error_m"] <= 0.03 and fwd["sideways_m"] <= 0.03 and n.range_front is not None
                   and abs(n.range_front - expect_gap) <= 0.03)

    rate, drift = n.turn_rate(0.0, 0.5)
    spin = {"asked_rad_s": 0.5, "true_rad_s": round(rate, 3), "centre_drift_m": round(drift, 3)}
    spin["pass"] = abs(rate - 0.5) <= 0.05 and drift <= 0.08

    rate, _ = n.turn_rate(0.30, 0.5)
    arc = {"asked_rad_s": 0.5, "true_rad_s": round(rate, 3)}
    arc["pass"] = abs(rate - 0.5) <= 0.05

    def knees_up():
        return all(abs(n.js.get(k, 0.0) - KNEE_UP_RAD) <= math.radians(1.0) for k in ("front_L_joint", "front_R_joint"))

    t0, reached = n.sim_now(), False
    while n.sim_now() - t0 < 6.25 + 1.0 and not reached:
        n.pub_knees.publish(Float64(data=1000.0))
        reached = n.spin_for(0.2, until=knees_up)
    knees = {"up_in_s": round(n.sim_now() - t0, 2) if reached else None,
             "knee_deg": [round(math.degrees(n.js.get(k, 0.0)), 1) for k in ("front_L_joint", "front_R_joint")],
             "pass": bool(reached)}
    n.pub_knees.publish(Float64(data=500.0))
    bar = {"worst_rocker_sum_deg": round(math.degrees(n.bar_err), 2)}
    bar["pass"] = bar["worst_rocker_sum_deg"] <= 0.5

    res = {"forward_1m": fwd, "spin": spin, "arc": arc, "knees_up": knees, "differential_bar": bar}
    res["pass"] = all(v["pass"] for v in res.values())
    print(json.dumps(res, indent=1))
    if out_path:
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump(res, f, indent=1)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if res["pass"] else 1)


if __name__ == "__main__":
    main()
