#!/usr/bin/env python3
"""Gamepad BR: Y/A lift gripper naik/turun, B penjepit utama (Earth Block), X penjepit atas (Sky Block),
LB flip, RB/RT speed. Gerak badan dari /cmd_vel_raw (teleop_twist_joy) -> /cmd_vel."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64

UP, DOWN, MAIN, TOP, FLIP, SPD_UP, SPD_DN = 4, 0, 1, 3, 6, 7, 9


class Pad(Node):
    def __init__(self):
        super().__init__("br_pad")
        self.pub = {k: self.create_publisher(Float64, f"/br/{k}", 10) for k in ("gripper_lift", "main_clamp", "top_clamp", "top_clamp_flip")}
        self.vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Twist, "/cmd_vel_raw", self.on_vel, 10)
        self.create_subscription(Joy, "/joy", self.on_joy, 10)
        self.create_timer(0.02, self.tick)
        self.lift, self.d, self.main, self.top, self.flip, self.speed, self.prev = 0.0, 0.0, 0.20, 0.15, 0.0, 1.0, {}

    def on_vel(self, m):
        m.linear.x *= self.speed; m.linear.y *= self.speed; m.angular.z *= self.speed
        self.vel.publish(m)

    def on_joy(self, m):
        b = lambda i: i < len(m.buttons) and m.buttons[i] == 1
        e = lambda i: b(i) and not self.prev.get(i, False)
        self.d = (1 if b(UP) else 0) - (1 if b(DOWN) else 0)
        if e(MAIN): self.main = 0.10 if self.main > 0.15 else 0.20      # 0.10 = menjepit (gaya dibatasi)
        if e(TOP): self.top = 0.095 if self.top > 0.12 else 0.15
        if e(FLIP): self.flip = 3.1416 if self.flip < 1.0 else 0.0
        for btn, st in ((SPD_UP, 0.1), (SPD_DN, -0.1)):
            if e(btn):
                self.speed = round(min(max(self.speed + st, 0.1), 2.0), 2); self.get_logger().info(f"speed x{self.speed}")
        self.prev = {i: b(i) for i in (MAIN, TOP, FLIP, SPD_UP, SPD_DN)}

    def tick(self):
        self.lift = min(max(self.lift + self.d * 0.2 * 0.02, 0.0), 0.35)
        for k, v in (("gripper_lift", self.lift), ("main_clamp", self.main), ("top_clamp", self.top), ("top_clamp_flip", self.flip)):
            self.pub[k].publish(Float64(data=float(v)))


rclpy.init()
rclpy.spin(Pad())
