#!/usr/bin/env python3
"""Tampilkan kamera BR (/camera/image_raw) atau POV TR (/tr/camera/image_raw).

Parameter:
  topic (default /camera/image_raw)
  title (default "BR camera")
  hud (default false): tampilkan overlay status + koordinat TR di POV.
Tekan q di jendela untuk menutup.
"""
import math

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class View(Node):
    def __init__(self):
        super().__init__("cam_view")
        topic = self.declare_parameter("topic", "/camera/image_raw").value
        self.title = self.declare_parameter("title", "BR camera").value
        self.hud = bool(self.declare_parameter("hud", False).value)
        self.status = ""
        self.pose = None
        if self.hud:
            self.create_subscription(String, "/tr/status", self.on_status, 10)
            self.create_subscription(Odometry, "/tr/odom", self.on_odom, 10)
        self.create_subscription(Image, topic, self.cb, 1)

    def on_status(self, m):
        self.status = m.data

    def on_odom(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, math.degrees(yaw))

    def cb(self, m):
        a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)
        if m.encoding.startswith("rgb"):
            a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
        a = cv2.copyMakeBorder(a, 30, 0, 0, 0, cv2.BORDER_CONSTANT, value=(20, 20, 20))
        if self.hud:
            info = f"TR POV | {self.status}"
            if self.pose:
                info += f" | x={self.pose[0]:.2f} y={self.pose[1]:.2f} yaw={self.pose[2]:.0f}"
            cv2.putText(a, info[:68], (6, 21), cv2.FONT_HERSHEY_SIMPLEX,
                        0.48, (70, 230, 230), 1, cv2.LINE_AA)
        cv2.imshow(self.title, a)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = View()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
