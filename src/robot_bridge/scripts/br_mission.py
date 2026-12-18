#!/usr/bin/env python3
"""Misi otomatis BR. Koordinat = koordinat arena (m), yaw dalam derajat. Edit MISSION sesuai strategi."""
import math, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener

GRIP_CLOSED = 0.14
# Langkah untuk sisi BIRU (sisi merah dicerminkan otomatis):
# ("go", x, y, yaw) | ("grip", True/False) | ("lift", meter) | ("wait", detik)
MISSION = [
    ("lift", 0.0), ("grip", False),
    ("go", 4.60, -3.00, 90),      # naik lewat sisi timur, menghindari tangga
    ("go", 4.60, 4.00, 180),
    ("go", 3.50, 4.00, -90),      # depan kaki ramp
    ("drive", 3.50, 4.00, -90, 5.30, 0.4),   # lurus naik ramp -> Transfer Area (y=-1.3)
    ("wait", 5.0),                # TR menaruh blok di depan gripper BR
    ("grip", True), ("wait", 1.5), ("lift", 0.15),
    ("go", 2.20, -1.50, -90),     # masuk L1
    ("go", 2.72, -2.28, -90),     # depan Building Spot L1 (2.72, -2.72)
    ("lift", 0.0), ("wait", 1.5), ("grip", False), ("wait", 1.5),
    ("go", 2.72, -1.50, -90),
]


def mirror(s):
    if s[0] == "go":
        return ("go", -s[1], s[2], (180.0 - s[3] + 180.0) % 360.0 - 180.0)
    if s[0] == "drive":
        return ("drive", -s[1], s[2], (180.0 - s[3] + 180.0) % 360.0 - 180.0, s[4], s[5])
    return s


class Mission(Node):
    def __init__(self):
        super().__init__("br_mission")
        side = self.declare_parameter("side", "blue").value
        n = f"br_{side}"
        self.pubs = {k: self.create_publisher(Float64, f"/model/{n}/{k}", 10)
                     for k in ("lift_cmd", "grip_l_cmd", "grip_r_cmd")}
        self.vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf = Buffer()
        self.tl = TransformListener(self.tf, self)
        self.steps = MISSION if side == "blue" else [mirror(s) for s in MISSION]

    def pause(self, sec):
        end = time.time() + sec
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def send(self, key, v):
        for _ in range(3):
            self.pubs[key].publish(Float64(data=float(v)))
            self.pause(0.05)

    def pose(self):
        t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def drive(self, x0, y0, yaw_deg, dist, speed):
        """Jalan lurus di garis (x0,y0) arah yaw_deg sejauh dist, dengan koreksi arah dan simpangan."""
        h = math.radians(yaw_deg)
        t_end = time.time() + 3.0 * dist / speed + 5.0
        while rclpy.ok() and time.time() < t_end:
            try:
                x, y, yaw = self.pose()
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.05)
                continue
            dx, dy = x - x0, y - y0
            if math.cos(h) * dx + math.sin(h) * dy >= dist:
                self.vel.publish(Twist())
                return True
            ct = -math.sin(h) * dx + math.cos(h) * dy
            err = math.atan2(math.sin(h - max(-0.5, min(0.5, 2.0 * ct)) - yaw), math.cos(h - max(-0.5, min(0.5, 2.0 * ct)) - yaw))
            cmd = Twist()
            cmd.linear.x = speed * max(0.2, 1.0 - abs(err))
            cmd.angular.z = max(-1.0, min(1.0, 2.0 * err))
            self.vel.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.vel.publish(Twist())
        return False

    def go(self, x, y, yaw_deg):
        yaw = math.radians(yaw_deg)
        goal = NavigateToPose.Goal()
        p = goal.pose
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        for _ in range(3):
            p.header.stamp = self.get_clock().now().to_msg()
            fut = self.nav.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, fut)
            h = fut.result()
            if h is None or not h.accepted:
                self.pause(2.0)
                continue
            rf = h.get_result_async()
            rclpy.spin_until_future_complete(self, rf)
            if rf.result().status == 4:
                return True
            self.get_logger().warn("goal gagal, coba lagi")
            self.pause(1.0)
        return False


def main():
    rclpy.init()
    m = Mission()
    m.get_logger().info("menunggu Nav2...")
    m.nav.wait_for_server()
    while rclpy.ok() and not m.tf.can_transform("map", "base_link", rclpy.time.Time()):
        rclpy.spin_once(m, timeout_sec=0.1)
    m.pause(3.0)
    for i, s in enumerate(m.steps, 1):
        m.get_logger().info(f"[{i}/{len(m.steps)}] {s}")
        if s[0] == "go":
            if not m.go(s[1], s[2], s[3]):
                m.get_logger().error("langkah gagal, misi dihentikan")
                break
        elif s[0] == "drive":
            if not m.drive(*s[1:]):
                m.get_logger().error("drive gagal, misi dihentikan")
                break
        elif s[0] == "grip":
            v = GRIP_CLOSED if s[1] else 0.0
            m.send("grip_l_cmd", v); m.send("grip_r_cmd", v)
        elif s[0] == "lift":
            m.send("lift_cmd", s[1])
        elif s[0] == "wait":
            m.pause(s[1])
    m.get_logger().info("misi selesai")


main()
