#!/usr/bin/env python3
"""Driver kamera USB generik untuk BR (target: Logitech 1080p USB di Pi 5).

OpenCV V4L2 dipakai supaya tidak bergantung pada paket usb_cam/v4l2_camera.
Publish:
  /camera/image_raw    sensor_msgs/Image (rgb8)
  /camera/camera_info  sensor_msgs/CameraInfo

Parameter utama:
  device      /dev/video0
  width       1920
  height      1080
  fps         30.0
  fourcc      MJPG (hemat bandwidth USB 2.0/3.0; kosongkan untuk format default)
  frame_id    gripper_camera
  hfov        1.2 rad (dipakai untuk estimasi matriks K)
"""
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class UsbCamera(Node):
    def __init__(self):
        super().__init__("usb_camera")
        self.device = self.declare_parameter("device", "/dev/video0").value
        self.width = int(self.declare_parameter("width", 1920).value)
        self.height = int(self.declare_parameter("height", 1080).value)
        self.fps = float(self.declare_parameter("fps", 30.0).value)
        self.fourcc = str(self.declare_parameter("fourcc", "MJPG").value)
        self.frame_id = str(self.declare_parameter("frame_id", "gripper_camera").value)
        self.image_topic = str(
            self.declare_parameter("image_topic", "/camera/image_raw").value)
        self.info_topic = str(
            self.declare_parameter("camera_info_topic", "/camera/camera_info").value)
        self.hfov = float(self.declare_parameter("hfov", 1.2).value)
        self.reconnect_period = float(
            self.declare_parameter("reconnect_period", 1.0).value)
        self.img_pub = self.create_publisher(Image, self.image_topic, 10)
        self.info_pub = self.create_publisher(CameraInfo, self.info_topic, 10)
        self.cap = None
        self.last_open_attempt = -1e9
        self.warned = False
        self._open_camera()
        period = 1.0 / max(1.0, self.fps)
        self.create_timer(period, self.tick)

    def _open_camera(self):
        self.last_open_attempt = time.monotonic()
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            if not self.warned:
                self.get_logger().warn(
                    f"kamera {self.device} belum tersedia; mencoba lagi...")
                self.warned = True
            return False
        if self.fourcc:
            try:
                cap.set(cv2.CAP_PROP_FOURCC,
                        cv2.VideoWriter_fourcc(*self.fourcc[:4].ljust(4)))
            except Exception as exc:
                self.get_logger().warn(f"set fourcc gagal: {exc}")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self.width))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self.height))
        cap.set(cv2.CAP_PROP_FPS, float(self.fps))
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = cap.get(cv2.CAP_PROP_FPS)
        self.cap = cap
        self.warned = False
        self.get_logger().info(
            f"kamera {self.device} aktif: {actual_w}x{actual_h} "
            f"@ {actual_fps:.1f} fps (diminta {self.width}x{self.height} "
            f"@ {self.fps:.1f} fps, fourcc={self.fourcc or 'default'})")
        return True

    def _release(self):
        if self.cap is not None:
            try:
                self.cap.release()
            except Exception:
                pass
            self.cap = None

    def tick(self):
        if self.cap is None:
            if time.monotonic() - self.last_open_attempt < self.reconnect_period:
                return
            if not self._open_camera():
                return
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.get_logger().warn("gagal membaca frame kamera; membuka ulang")
            self._release()
            return
        h, w = frame.shape[:2]
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        stamp = self.get_clock().now().to_msg()
        img = Image()
        img.header.stamp = stamp
        img.header.frame_id = self.frame_id
        img.height = int(h)
        img.width = int(w)
        img.encoding = "rgb8"
        img.is_bigendian = 0
        img.step = int(w * 3)
        img.data = np.ascontiguousarray(rgb).tobytes()
        self.img_pub.publish(img)
        info = CameraInfo()
        info.header = img.header
        info.width = int(w)
        info.height = int(h)
        info.distortion_model = "plumb_bob"
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        hfov = self.hfov if self.hfov > 0.0 else 1.2
        fx = float(w) / (2.0 * math.tan(hfov / 2.0))
        fy = fx
        cx = float(w) / 2.0
        cy = float(h) / 2.0
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(info)

    def shutdown(self):
        self._release()


def main():
    rclpy.init()
    node = UsbCamera()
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
