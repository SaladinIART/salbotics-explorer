"""CP-14 (design study): an advisory detector on the Gazebo camera.

    ros2 launch salbotics_explorer_ai ai.launch.py          # with the sim launched camera:=true

Reads /camera/image_raw, runs YOLOX-Nano (onnxruntime, CPU) and publishes ONLY:
    /detections        vision_msgs/Detection2DArray  (label, score, box in image pixels)
    /detections/image  sensor_msgs/Image             (the camera image with boxes, for RViz)
    /ai/advice         std_msgs/String               (one line for a person; advice only)
It never publishes /cmd_vel, /setup or /knees: the firmware's guards and the e-stop stay the only things that stop
the robot (lesson e6-25). base_station/tests/test_e6_ai_advisory.py checks this in the source.
"""
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from .advice import advise
from .yolox import letterbox, postprocess

PUBLISHES = ("detections", "detections/image", "ai/advice")    # the only topics this node may publish


class Detector(Node):
    def __init__(self):
        super().__init__("e6_detector")
        self.declare_parameter("model", "/root/e6_ws/models/yolox_nano.onnx")
        self.declare_parameter("score_min", 0.4)               # Assumption: YOLOX demo default is 0.3
        self.declare_parameter("max_hz", 5.0)                  # Design: of wall time; drops frames, never queues
        import onnxruntime as ort                              # from the venv; see ai.launch.py
        model = self.get_parameter("model").value
        self.sess = ort.InferenceSession(model, providers=["CPUExecutionProvider"])
        self.inp = self.sess.get_inputs()[0].name
        self.pub_det = self.create_publisher(Detection2DArray, PUBLISHES[0], 5)
        self.pub_img = self.create_publisher(Image, PUBLISHES[1], 2)
        self.pub_adv = self.create_publisher(String, PUBLISHES[2], 10)
        # reliable, depth 2: best effort (sensor-data QoS) lost most 0.9 MB images over shared memory (CP-14 test)
        self.create_subscription(Image, "camera/image_raw", self.on_image, 2)
        self.last_run = 0.0
        self.last_img = None                                   # sim time of the last image
        self.ms = []
        self.create_timer(1.0, self.watch)                     # stale check, in sim time
        self.get_logger().info(f"YOLOX-Nano loaded from {model}; advisory only, publishes {', '.join(PUBLISHES)}")

    def on_image(self, msg):
        if msg.encoding != "rgb8":
            self.get_logger().warn(f"expected rgb8, got {msg.encoding}; skipped", throttle_duration_sec=10.0)
            return
        now = time.monotonic()
        if now - self.last_run < 1.0 / self.get_parameter("max_hz").value:
            return
        self.last_run = now
        self.last_img = self.get_clock().now()
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        bgr = rgb.reshape(msg.height, msg.width, 3)[:, :, ::-1]
        x, scale = letterbox(bgr)
        t0 = time.perf_counter()
        raw = self.sess.run(None, {self.inp: x})[0][0]
        self.ms.append((time.perf_counter() - t0) * 1000)
        dets = postprocess(raw, scale, self.get_parameter("score_min").value)
        self.publish(msg, bgr, dets)

    def publish(self, msg, bgr, dets):
        arr = Detection2DArray(header=msg.header)
        for label, score, x1, y1, x2, y2 in dets:
            d = Detection2D(header=msg.header)
            d.bbox.center.position.x, d.bbox.center.position.y = (x1 + x2) / 2, (y1 + y2) / 2
            d.bbox.size_x, d.bbox.size_y = x2 - x1, y2 - y1
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id, h.hypothesis.score = label, score
            d.results.append(h)
            arr.detections.append(d)
        self.pub_det.publish(arr)
        img = np.ascontiguousarray(bgr[:, :, ::-1])            # back to RGB for the overlay image
        for label, score, x1, y1, x2, y2 in dets:
            p1, p2 = (int(x1), int(y1)), (int(x2), int(y2))
            cv2.rectangle(img, p1, p2, (255, 140, 0), 2)
            cv2.putText(img, f"{label} {score:.2f}", (p1[0], max(12, p1[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (255, 140, 0), 1, cv2.LINE_AA)
        cv2.putText(img, "AI advice only", (6, msg.height - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1,
                    cv2.LINE_AA)
        out = Image(header=msg.header, height=msg.height, width=msg.width, encoding="rgb8", step=msg.width * 3,
                    data=img.tobytes())
        self.pub_img.publish(out)
        self.pub_adv.publish(String(data=advise(dets, msg.width, msg.height)))

    def watch(self):
        if self.last_img is not None:
            age = (self.get_clock().now() - self.last_img).nanoseconds / 1e9
            if age > 0.5:
                self.pub_adv.publish(String(data=advise([], 1, 1, age)))
        if self.ms:
            self.get_logger().info(f"model {np.mean(self.ms):.1f} ms per image over {len(self.ms)} images",
                                   throttle_duration_sec=10.0)


def main():
    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
