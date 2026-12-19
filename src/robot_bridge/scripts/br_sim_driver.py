#!/usr/bin/env python3
"""Sim BR mecanum: cmd_vel (badan) -> gerak holonomik kinematik, tinggi mengikuti medan arena,
/br/body_lift mengangkat badan (naik L2 dengan kaki), odometri sempurna, animasi roda, posisi awal lengan."""
import math
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64
from tf2_ros import TransformBroadcaster

R, L = 0.0635, 0.18 + 0.295
CLEARANCE = 0.005  # jarak aman roda di atas permukaan (m)
START = {"front_legs": 0.24, "rear_leg_right": 0.015, "rear_leg_left": 0.015, "main_clamp": 0.20, "top_clamp": 0.15}
ARM = ["front_deploy", "front_legs", "rear_leg_right", "rear_leg_left", "gripper_lift", "gripper_side_shift",
       "gripper_head_deploy", "main_clamp", "top_clamp_lift", "top_clamp", "top_clamp_flip"]


def ramp_stairs(y):
    if -0.8 <= y <= 2.7: return 0.6 * (2.7 - y) / 3.5
    if -1.8 <= y < -0.8: return 0.6
    if -2.1 <= y < -1.8: return 0.45
    if -2.4 <= y < -2.1: return 0.30
    if -2.7 <= y < -2.4: return 0.15
    return 0.0


WHEEL_X, WHEEL_Y = 0.18, 0.318  # jarak kontak roda ke pusat badan (m)


def surface_at(px, py):
    """Tinggi permukaan arena di titik (px, py)."""
    ax, ay = abs(px), abs(py)
    if ax <= 1.5 and ay <= 1.5:
        return 0.9
    if ax <= 3.0 and ay <= 3.0:
        return 0.6
    if 3.0 <= ax <= 4.0:
        return ramp_stairs(py)
    return 0.0


def terrain(x, y, yaw):
    """Tinggi tumpuan pusat badan mengikuti kontak 4 roda (m).

    Penyangga dihitung dari titik kontak roda (x +/-0.18, y +/-0.318) saja,
    bukan seluruh footprint 0.4 m: robot yang berjalan di lajur datar x=4.35
    tidak lagi ikut terangkat karena menyentuh ramp/tangga di x 3..4. Pada
    ramp, roda yang lebih tinggi menentukan tinggi badan sehingga tidak
    menembus permukaan/tertahan bibir platform; L2 hanya ditumpu roda saat
    roda sudah di atasnya (naik L2 tetap memakai lift/kaki).
    """
    c, s = math.cos(yaw), math.sin(yaw)
    h = 0.0
    for a in (-WHEEL_X, WHEEL_X):
        for b in (-WHEEL_Y, WHEEL_Y):
            px = x + c * a - s * b
            py = y + s * a + c * b
            h = max(h, surface_at(px, py))
    return h


class Driver(Node):
    def __init__(self):
        super().__init__("br_sim_driver")
        side = self.declare_parameter("side", "blue").value
        sg = 1 if side == "blue" else -1
        self.x0, self.y0, self.yaw0 = sg * 4.35, -5.15, math.pi / 2
        f = lambda t: self.create_publisher(Float64, t, 10)
        self.sl = {k: f(f"/br/slide_{k}_vel") for k in ("x", "y", "z", "yaw")}
        self.wh = {k: f(f"/br/wheel_{k}_vel") for k in ("fl", "fr", "rl", "rr")}
        self.arm = {k: f(f"/br/{k}") for k in ARM}
        self.odom = self.create_publisher(Odometry, "/odom", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Twist, "/br/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Float64, "/br/body_lift", self.on_lift, 10)
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.create_subscription(
            Bool, self.declare_parameter("freeze_topic", "/br/freeze").value,
            self.on_freeze, 10)
        self.cmd, self.t_cmd, self.q = Twist(), -9.0, {}
        self.frozen = False
        self.lift_cmd, self.lift, self.lvl, self.lifting = 0.0, 0.0, 0.0, False
        self.t0 = self.now()
        self.arm_next = 0.0
        self.create_timer(0.04, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m):
        self.cmd, self.t_cmd = m, self.now()

    def on_freeze(self, m):
        self.frozen = bool(m.data)
        if self.frozen:
            self.cmd = Twist()
            for p in self.sl.values():
                p.publish(Float64(data=0.0))
            for p in self.wh.values():
                p.publish(Float64(data=0.0))

    def on_lift(self, m):
        self.lift_cmd = m.data

    def on_js(self, m):
        self.q.update(zip(m.name, m.position))

    def tick(self):
        if "slide_x" not in self.q:
            return
        x, y = self.x0 + self.q["slide_x"], self.y0 + self.q["slide_y"]
        yaw, z = self.yaw0 + self.q["slide_yaw"], self.q["slide_z"]
        c = self.cmd if (not self.frozen and self.now() - self.t_cmd < 0.5) else Twist()
        vx, vy, wz = c.linear.x, c.linear.y, c.angular.z
        cy, sy = math.cos(yaw), math.sin(yaw)
        base = terrain(x, y, yaw)
        if not self.frozen:
            self.lift += max(-0.008, min(0.008, self.lift_cmd - self.lift))       # 0.4 m/s
        if self.lift > 0.001 and not self.lifting:
            self.lifting, self.lvl = True, base
        elif self.lift <= 0.001:
            self.lifting = False
        tgt = (max(base, self.lvl + self.lift) if self.lifting else base) + CLEARANCE
        out = {"x": vx * cy - vy * sy, "y": vx * sy + vy * cy, "z": max(-0.5, min(0.5, 4.0 * (tgt - z))), "yaw": wz}
        for k, v in out.items(): self.sl[k].publish(Float64(data=float(v)))
        for k, v in (("fl", vx - vy - L * wz), ("fr", vx + vy + L * wz), ("rl", vx + vy - L * wz), ("rr", vx - vy + L * wz)):
            self.wh[k].publish(Float64(data=float(v / R)))
        now_s = self.now()
        if now_s - self.t0 < 1.5 and now_s >= self.arm_next:
            for k in ARM: self.arm[k].publish(Float64(data=START.get(k, 0.0)))
            self.arm_next = now_s + 0.2
        now = self.get_clock().now().to_msg()
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = x, y, z
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.twist.twist = c
        self.odom.publish(o)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, "odom", "base_footprint"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf.sendTransform(t)


if __name__ == "__main__":
    rclpy.init()
    rclpy.spin(Driver())
