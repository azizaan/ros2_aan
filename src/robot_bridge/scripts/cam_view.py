#!/usr/bin/env python3
"""Tampilkan kamera BR (/camera/image_raw). Tekan q di jendela untuk menutup."""
import cv2, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

class View(Node):
    def __init__(self):
        super().__init__("cam_view")
        self.create_subscription(Image, "/camera/image_raw", self.cb, 1)

    def cb(self, m):
        a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)
        if m.encoding.startswith("rgb"):
            a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
        cv2.imshow("BR camera", a)
        cv2.waitKey(1)

rclpy.init()
rclpy.spin(View())
