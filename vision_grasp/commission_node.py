"""ROS 2 interface for the simulated commissioning fixture, with no hardware interface."""

import json
import sqlite3
from array import array
from pathlib import Path

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .dispatch import Station


class Commission(Node):
    def __init__(self):
        super().__init__("commissioning_cell")
        default = str(Path.home() / ".ros" / "vision_commission.sqlite3")
        path = Path(self.declare_parameter("journal", default).value).expanduser()
        path.parent.mkdir(exist_ok=True, parents=True)
        self.station = Station(str(path))
        self.results = self.create_publisher(String, "workcell/result", 10)
        self.camera = self.create_publisher(Image, "workcell/observation", qos_profile_sensor_data)
        self.create_subscription(String, "workcell/request", self.on_request, 10)

    def on_request(self, msg):
        frames = []
        try:
            result = self.station.process(msg.data, frames)
        except (sqlite3.Error, RuntimeError, ValueError, cv2.error) as exc:
            self.get_logger().error(f"Commissioning error: {type(exc).__name__}")
            result = dict(status="reconcile", accepted=False)
        for frame in frames:
            packet = Image(
                height=frame.shape[0],
                width=frame.shape[1],
                encoding="mono8",
                step=frame.shape[1],
                data=array("B", frame.tobytes()),
            )
            packet.header.stamp = self.get_clock().now().to_msg()
            packet.header.frame_id = "simulated_overhead_optical_frame"
            self.camera.publish(packet)
        self.results.publish(String(data=json.dumps(result, allow_nan=False)))


def main(args=None):
    cv2.setNumThreads(1)
    rclpy.init(args=args)
    node = Commission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.station.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
