import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .core import Stream


class Lidar(Node):
    def __init__(self):
        super().__init__("lk_lidar")
        self.yaw = self.declare_parameter("yaw_deg", 0.0).value
        self.replay = self.declare_parameter("replay", False).value
        self.age_ns = self.declare_parameter("max_age_ms", 1000).value * 1000000
        self.stream = Stream(time.monotonic())
        self.pub = self.create_publisher(String, "/patrol/sectors", 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, "/scan_raw", self.receive, qos)
        self.create_timer(1., self.report)
        self.error = ""
        self.get_logger().info("Waiting for first scan")

    def receive(self, scan):
        stamp = scan.header.stamp
        raw = {k: getattr(scan, k) for k in
               ("ranges", "range_min", "range_max", "angle_min", "angle_increment")}
        raw["header"] = {"stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec}}
        try:
            clock = None if self.replay else self.get_clock().now().nanoseconds
            msg = self.stream.accept(raw, time.monotonic(), self.yaw, clock, self.age_ns)
        except ValueError as exc:
            self.error = str(exc)
            return
        if not any(msg["valid"]):
            self.error = "all sectors missing"
        elif self.stream.valid == 1:
            self.get_logger().info(f"First usable scan: {scan.header.frame_id}")
        self.pub.publish(String(data=json.dumps(msg, allow_nan=False)))

    def report(self):
        info = self.stream.stats(time.monotonic())
        if info["gap_s"] >= 1 or self.error:
            self.get_logger().warning(f"{self.error or 'no fresh scan'} {info}")
        else:
            self.get_logger().info(str(info))
        self.error = ""


def main():
    rclpy.init()
    node = Lidar()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
