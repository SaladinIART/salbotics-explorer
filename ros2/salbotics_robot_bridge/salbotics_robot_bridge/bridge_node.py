"""ROS 2 node: the Salbotics robot as standard ROS 2 topics (CP-P9, D-023).

    ros2 run salbotics_robot_bridge bridge          (laptop joined to the robot's Wi-Fi hotspot)
Subscribes  /cmd_vel (geometry_msgs/Twist)
Publishes   /odom (nav_msgs/Odometry) + TF odom -> base_link, /imu/data (sensor_msgs/Imu: yaw and yaw rate),
            /range/front, /range/front_left, /range/front_right (sensor_msgs/Range), /battery_state
            (sensor_msgs/BatteryState), /robot/note (std_msgs/String: stop reasons, move results)
Static TF   base_link -> laser_front, laser_front_left, laser_front_right, imu_link (positions from the CAD)
Parameters  url (ws://192.168.4.1/ws), cmd_timeout (0.5 s), publish_tf (true)
"""
import math
import threading
import time

import rclpy
import websocket
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, Range
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from . import protocol as P


class Bridge(Node):
    def __init__(self):
        super().__init__("salbotics_robot_bridge")
        self.url = self.declare_parameter("url", "ws://192.168.4.1/ws").value
        self.hold = P.CmdHold(self.declare_parameter("cmd_timeout", 0.5).value)
        self.publish_tf = self.declare_parameter("publish_tf", True).value
        self.pub_odom = self.create_publisher(Odometry, "odom", 10)
        self.pub_imu = self.create_publisher(Imu, "imu/data", 10)
        self.pub_range = [self.create_publisher(Range, f"range/{name}", 10) for name, _, _ in P.LASERS]
        self.pub_batt = self.create_publisher(BatteryState, "battery_state", 10)
        self.pub_note = self.create_publisher(String, "robot/note", 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, 10)
        self.lock = threading.Lock()
        self.latest = None
        self.last_published = None
        self.last_note = -1
        self.warned_taken = False
        self.ws = None
        self.send_static_tf()
        self.create_timer(1.0 / P.SEND_HZ, self.tick)
        threading.Thread(target=self.ws_loop, daemon=True).start()
        self.get_logger().info(f"connecting to {self.url} (join the robot's Wi-Fi hotspot first)")

    # ---------------- WebSocket (its own thread) ----------------
    def ws_loop(self):
        def on_open(ws):
            self.get_logger().info("connected; asking for control")
            ws.send("take")

        def on_message(ws, text):
            try:
                t = P.parse_telemetry(text)
            except (ValueError, KeyError) as e:
                self.get_logger().warning(f"bad telemetry line: {e}")
                return
            with self.lock:
                self.latest = t

        def on_close(ws, *args):
            self.get_logger().warning("link to the robot closed; retrying")

        while rclpy.ok():
            self.ws = websocket.WebSocketApp(self.url, on_open=on_open, on_message=on_message, on_close=on_close)
            self.ws.run_forever(ping_interval=5, ping_timeout=3)
            time.sleep(1.0)

    def send(self, line):
        ws = self.ws
        if ws is not None and ws.sock is not None and ws.sock.connected:
            try:
                ws.send(line)
            except websocket.WebSocketException:
                pass

    # ---------------- ROS side ----------------
    def on_cmd_vel(self, msg: Twist):
        self.hold.set(msg.linear.x, msg.angular.z, time.monotonic())

    def tick(self):
        line = self.hold.due(time.monotonic())
        if line:
            self.send(line)
        with self.lock:
            t = self.latest
        if t is None or t is self.last_published:
            return
        self.last_published = t
        self.publish(t)

    def publish(self, t: P.Telemetry):
        now = self.get_clock().now().to_msg()
        if t.taken and not t.you_drive and not self.warned_taken:
            self.get_logger().warning("another phone has control: /cmd_vel is ignored until it releases")
            self.warned_taken = True
        if t.you_drive:
            self.warned_taken = False
        q = P.yaw_quaternion(t.yaw)
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = t.x, t.y
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y, odom.pose.pose.orientation.z,
         odom.pose.pose.orientation.w) = q
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = P.POSE_VAR
        cov[14] = cov[21] = cov[28] = 1e6          # z, roll, pitch: not measured
        odom.pose.covariance = cov
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = t.vx, t.wz
        tcov = [0.0] * 36
        tcov[0], tcov[35] = P.TWIST_VAR
        tcov[7] = tcov[14] = tcov[21] = tcov[28] = 1e6
        odom.twist.covariance = tcov
        self.pub_odom.publish(odom)
        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = now
            tf.header.frame_id, tf.child_frame_id = "odom", "base_link"
            tf.transform.translation.x, tf.transform.translation.y = t.x, t.y
            r = tf.transform.rotation
            r.x, r.y, r.z, r.w = q
            self.tf.sendTransform(tf)
        if t.imu:
            imu = Imu()
            imu.header.stamp = now
            imu.header.frame_id = "imu_link"
            o = imu.orientation
            o.x, o.y, o.z, o.w = q                   # fused heading (98 % gyro); roll and pitch not measured
            imu.orientation_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.01]
            imu.angular_velocity.z = t.wz
            imu.angular_velocity_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.0004]
            imu.linear_acceleration_covariance = [-1.0] + [0.0] * 8   # not provided (REP 145)
            self.pub_imu.publish(imu)
        if t.tof_mm:
            for (name, _, _), pub, mm in zip(P.LASERS, self.pub_range, t.tof_mm):
                rg = Range()
                rg.header.stamp = now
                rg.header.frame_id = f"laser_{name}"
                rg.radiation_type = Range.INFRARED
                rg.field_of_view = P.LASER_FOV_RAD
                rg.min_range, rg.max_range = P.LASER_MIN_M, P.LASER_MAX_M
                rg.range = P.range_m(mm)
                pub.publish(rg)
        b = BatteryState()
        b.header.stamp = now
        b.voltage = t.volts                        # the motor pack (D-025); the control pack is not published
        b.percentage = P.battery_fraction(t.volts)
        if t.amps is not None:
            b.current = -float(t.amps)               # REP: negative while discharging
        b.present = t.volts > 5.0
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        b.cell_voltage = [t.volts / 2.0, t.volts / 2.0] if b.present else []
        self.pub_batt.publish(b)
        if t.note_id != self.last_note:
            if self.last_note >= 0 and t.note:
                self.pub_note.publish(String(data=t.note))
                self.get_logger().info(f"robot: {t.note}")
            self.last_note = t.note_id

    def send_static_tf(self):
        tfs = []
        for name, (x, y, z), yaw_deg in P.LASERS:
            tfs.append(self.static(f"laser_{name}", x, y, z, math.radians(yaw_deg)))
        tfs.append(self.static("imu_link", *P.IMU_XYZ, 0.0))
        self.static_tf.sendTransform(tfs)

    def static(self, child, x, y, z, yaw):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = "base_link", child
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = x, y, z
        r = tf.transform.rotation
        r.x, r.y, r.z, r.w = P.yaw_quaternion(yaw)
        return tf

    def shutdown(self):
        self.send("vel 0 0")
        self.send("release")


def main(args=None):
    rclpy.init(args=args)
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
