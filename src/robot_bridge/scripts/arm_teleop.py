#!/usr/bin/env python3
"""Gamepad: Y/A lift naik/turun, B jepit (toggle), RB speed +, RT speed -."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64

BTN_UP, BTN_DOWN, BTN_GRIP = 4, 0, 1        # Y, A, B
BTN_SPD_UP, BTN_SPD_DOWN = 7, 9             # RB, RT
LIFT_MAX, LIFT_SPEED, GRIP_CLOSED = 0.75, 0.30, 0.14
SPD_MIN, SPD_MAX, SPD_STEP = 0.1, 2.0, 0.1

class Arm(Node):
    def __init__(self):
        super().__init__("arm_teleop")
        r = self.declare_parameter("robot", "tr_blue").value
        self.lift_pub = self.create_publisher(Float64, f"/model/{r}/lift_cmd", 10)
        self.gl = self.create_publisher(Float64, f"/model/{r}/grip_l_cmd", 10)
        self.gr = self.create_publisher(Float64, f"/model/{r}/grip_r_cmd", 10)
        self.vel = self.create_publisher(Twist, f"/model/{r}/cmd_vel", 10)
        self.create_subscription(Twist, "/cmd_vel_raw", self.on_vel, 10)
        self.create_subscription(Joy, "/joy", self.on_joy, 10)
        self.create_timer(0.02, self.tick)
        self.lift, self.grip, self.d, self.speed, self.prev = 0.0, 0.0, 0.0, 1.0, {}

    def on_vel(self, m):
        m.linear.x *= self.speed; m.linear.y *= self.speed; m.angular.z *= self.speed
        self.vel.publish(m)

    def on_joy(self, m):
        b = lambda i: i < len(m.buttons) and m.buttons[i] == 1
        edge = lambda i: b(i) and not self.prev.get(i, False)
        self.d = (1 if b(BTN_UP) else 0) - (1 if b(BTN_DOWN) else 0)
        if edge(BTN_GRIP): self.grip = 0.0 if self.grip else GRIP_CLOSED
        for btn, step in ((BTN_SPD_UP, SPD_STEP), (BTN_SPD_DOWN, -SPD_STEP)):
            if edge(btn):
                self.speed = round(min(max(self.speed + step, SPD_MIN), SPD_MAX), 2)
                self.get_logger().info(f"speed x{self.speed}")
        self.prev = {i: b(i) for i in (BTN_GRIP, BTN_SPD_UP, BTN_SPD_DOWN)}

    def tick(self):
        self.lift = min(max(self.lift + self.d * LIFT_SPEED * 0.02, 0.0), LIFT_MAX)
        for p, v in ((self.lift_pub, self.lift), (self.gl, self.grip), (self.gr, self.grip)):
            p.publish(Float64(data=float(v)))

rclpy.init()
rclpy.spin(Arm())
