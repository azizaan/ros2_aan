#!/usr/bin/env python3
"""Misi BR sesuai video: Start -> L2 (14 langkah). Koordinat arena (m), yaw derajat (0 = hadap +x, 90 = hadap +y).
Ditulis untuk sisi MERAH (seperti video); sisi biru dicerminkan otomatis. Gripper ada di BELAKANG badan.
Langkah:
  ("arm", kunci, nilai)   sendi -> /br/<kunci>        ("lift", m)   angkat badan (kaki) -> /br/body_lift
  ("move", x, y, yaw, v)  ke pose, kontrol langsung   ("drive", x0, y0, arah, jarak, v, hadap)  lurus di garis
  ("go", x, y, yaw)       Nav2 (opsional)             ("wait", detik)"""
import math
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener

ARM = ["front_deploy", "front_legs", "rear_leg_right", "rear_leg_left", "gripper_lift", "gripper_side_shift",
       "gripper_head_deploy", "main_clamp", "top_clamp_lift", "top_clamp", "top_clamp_flip"]
LEGS_SIAGA = [("arm", "front_legs", 0.33), ("arm", "rear_leg_right", 0.04), ("arm", "rear_leg_left", 0.04)]

MISSION = [
    # 1/14 Start: deploy kaki depan, posisi siaga
    ("arm", "front_deploy", 0.12), *LEGS_SIAGA, ("arm", "gripper_head_deploy", -0.23), ("arm", "top_clamp_lift", 0.24),
    ("arm", "main_clamp", 0.20), ("arm", "top_clamp", 0.15), ("wait", 2.0),
    # 2/14 Maju ke utara 8,45 m di lajur dalam
    ("drive", -4.35, -5.15, 90, 8.45, 0.5, 90),
    # 3/14 Geser ke tengah lebar ramp (sisa 180 mm tiap sisi)
    ("move", -3.50, 3.30, 90, 0.3),
    # 4/14 Naik ramp dengan mundur, berhenti di Transfer Area
    ("drive", -3.50, 3.30, -90, 4.45, 0.4, 90),
    # 5/14 Masuk L1 lewat bukaan barrier (geser ke timur)
    ("move", -2.20, -1.15, 90, 0.3),
    # 6/14 Putar menghadap L2
    ("move", -2.20, -1.15, 0, 0.3),
    # 7/14 Menuju titik naik: tengah sisi L2, jauh dari Building Spot dan Center Divider
    ("move", -2.20, 0.00, 0, 0.3),
    # 8/14 Sejajar dengan dinding: bumper 10 mm dari dinding L2
    ("move", -1.78, 0.00, 0, 0.1),
    # 9/14 Kaki menapak: kaki depan di lantai L2, kaki belakang di lantai L1
    ("arm", "front_legs", 0.30), ("arm", "rear_leg_right", 0.0), ("arm", "rear_leg_left", 0.0), ("wait", 1.5),
    # 10/14 Angkat badan 320 mm
    ("arm", "front_legs", -0.02), ("arm", "rear_leg_right", -0.32), ("arm", "rear_leg_left", -0.32), ("lift", 0.32), ("wait", 3.0),
    # 11/14 Maju di atas kaki 520 mm
    ("move", -1.26, 0.00, 0, 0.2),
    # 12/14 Turunkan ke L2 20 mm
    ("arm", "front_legs", 0.0), ("arm", "rear_leg_right", -0.30), ("arm", "rear_leg_left", -0.30), ("lift", 0.30), ("wait", 2.0),
    # 13/14 Tarik kaki
    *LEGS_SIAGA, ("lift", 0.0), ("wait", 2.0),
    # 14/14 Masuk ke L2: siap ke Building Spot atau Central Pillar
]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def mirror(s):
    m = lambda d: (180.0 - d + 180.0) % 360.0 - 180.0
    if s[0] in ("go", "move"):
        return (s[0], -s[1], s[2], m(s[3])) + tuple(s[4:])
    if s[0] == "drive":
        return ("drive", -s[1], s[2], m(s[3]), s[4], s[5], m(s[6]))
    return s


def body(vwx, vwy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vwx + s * vwy, -s * vwx + c * vwy


def drive_cmd(x, y, yaw, x0, y0, line_deg, dist, speed, face_deg):
    """(vx, vy, wz) badan, atau None jika sudah sampai."""
    h, f = math.radians(line_deg), math.radians(face_deg)
    dx, dy = x - x0, y - y0
    if math.cos(h) * dx + math.sin(h) * dy >= dist:
        return None
    ct = -math.sin(h) * dx + math.cos(h) * dy
    k = max(-0.3, min(0.3, -1.5 * ct))
    vx, vy = body(speed * math.cos(h) - k * math.sin(h), speed * math.sin(h) + k * math.cos(h), yaw)
    return vx, vy, max(-1.0, min(1.0, 2.0 * wrap(f - yaw)))


def move_cmd(x, y, yaw, tx, ty, tyaw_deg, speed, tol=0.02):
    """(vx, vy, wz) badan menuju pose, atau None jika sudah sampai."""
    ex, ey, d = tx - x, ty - y, math.hypot(tx - x, ty - y)
    eyaw = wrap(math.radians(tyaw_deg) - yaw)
    if d < tol and abs(eyaw) < math.radians(3):
        return None
    v = 0.0 if d < 1e-6 else min(speed, max(0.04, 1.5 * d)) if d >= tol else 0.0
    vx, vy = body(v * ex / d if d > 1e-6 else 0.0, v * ey / d if d > 1e-6 else 0.0, yaw)
    return vx, vy, max(-1.0, min(1.0, 2.0 * eyaw))


class Mission(Node):
    def __init__(self):
        super().__init__("br_mission")
        side = self.declare_parameter("side", "red").value
        self.arm = {k: self.create_publisher(Float64, f"/br/{k}", 10) for k in ARM}
        self.lift = self.create_publisher(Float64, "/br/body_lift", 10)
        self.vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf = Buffer()
        self.tl = TransformListener(self.tf, self)
        self.steps = MISSION if side == "red" else [mirror(s) for s in MISSION]

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pause(self, sec):
        end = self.now() + sec
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def pose(self):
        t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def publish(self, pub, v):
        for _ in range(3):
            pub.publish(Float64(data=float(v)))
            self.pause(0.05)

    def run_ctrl(self, fn, timeout, name):
        t_end = self.now() + timeout
        while rclpy.ok() and self.now() < t_end:
            try:
                x, y, yaw = self.pose()
            except Exception:
                self.pause(0.05); continue
            c = fn(x, y, yaw)
            cmd = Twist()
            if c is None:
                self.vel.publish(cmd); return True
            cmd.linear.x, cmd.linear.y, cmd.angular.z = c
            self.vel.publish(cmd)
            self.pause(0.05)
        self.vel.publish(Twist())
        self.get_logger().warn(f"{name}: waktu habis, lanjut")
        return False

    def move(self, x, y, yaw_deg, speed):
        try:
            px, py, _ = self.pose(); d = math.hypot(x - px, y - py)
        except Exception:
            d = 3.0
        self.run_ctrl(lambda a, b, c: move_cmd(a, b, c, x, y, yaw_deg, speed), 2.5 * d / speed + 12.0, "move")
        return True

    def drive(self, x0, y0, line_deg, dist, speed, face_deg):
        return self.run_ctrl(lambda a, b, c: drive_cmd(a, b, c, x0, y0, line_deg, dist, speed, face_deg), 3.0 * dist / speed + 8.0, "drive")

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
                self.pause(2.0); continue
            rf = h.get_result_async()
            rclpy.spin_until_future_complete(self, rf)
            if rf.result().status == 4:
                return True
            self.pause(1.0)
        return False


def main():
    rclpy.init()
    m = Mission()
    if any(s[0] == "go" for s in m.steps):
        m.get_logger().info("menunggu Nav2...")
        m.nav.wait_for_server()
    while rclpy.ok():
        try:
            m.pose(); break
        except Exception:
            rclpy.spin_once(m, timeout_sec=0.1)
    m.pause(3.0)
    for i, s in enumerate(m.steps, 1):
        m.get_logger().info(f"[{i}/{len(m.steps)}] {s}")
        ok = True
        if s[0] == "arm":
            m.publish(m.arm[s[1]], s[2])
        elif s[0] == "lift":
            m.publish(m.lift, s[1])
        elif s[0] == "wait":
            m.pause(s[1])
        elif s[0] == "move":
            m.move(*s[1:])
        elif s[0] == "drive":
            ok = m.drive(*s[1:])
        elif s[0] == "go":
            ok = m.go(*s[1:])
        if not ok:
            m.get_logger().error("langkah gagal, misi dihentikan"); break
    m.get_logger().info("misi selesai")


if __name__ == "__main__":
    main()
