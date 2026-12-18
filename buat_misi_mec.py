#!/usr/bin/env python3
"""BR mecanum FULL OTOMATIS: misi Nav2 + lengan, jalan sendiri saat launch (gamepad hanya untuk TR).
Jalankan setelah buat_br_mec.py."""
import os, sys

PKG = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else "~/ros2_aan/src/robot_bridge")

open(f"{PKG}/scripts/br_mission_mec.py", "w").write('''#!/usr/bin/env python3
"""Misi otomatis BR mecanum. Koordinat arena (m), sudut dalam derajat (yaw badan; gripper ada di BELAKANG badan).
Langkah sisi BIRU (sisi merah dicerminkan otomatis):
  ("go", x, y, yaw)                          Nav2 ke pose
  ("drive", x0, y0, arah, jarak, v, hadap)   lurus di garis (x0,y0) arah derajat sejauh jarak; badan tetap menghadap `hadap`
  ("arm", kunci, nilai)                      perintah sendi -> topik /br/<kunci>
  ("wait", detik)"""
import math, time
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener

ARM = ["front_deploy", "front_legs", "rear_leg_right", "rear_leg_left", "gripper_lift", "gripper_side_shift",
       "gripper_head_deploy", "main_clamp", "top_clamp_lift", "top_clamp", "top_clamp_flip"]

MISSION = [
    # posisi siaga saat main (README br_description)
    ("arm", "front_deploy", 0.12), ("arm", "front_legs", 0.33), ("arm", "rear_leg_right", 0.04), ("arm", "rear_leg_left", 0.04),
    ("arm", "gripper_head_deploy", -0.23), ("arm", "top_clamp_lift", 0.24), ("arm", "main_clamp", 0.20),
    ("arm", "top_clamp", 0.15), ("arm", "gripper_lift", 0.0), ("wait", 2.0),
    ("go", 4.60, -3.00, 90),                       # naik lewat sisi timur, menghindari tangga
    ("go", 4.60, 4.00, 90),
    ("go", 3.50, 4.00, 90),                        # depan kaki ramp
    ("drive", 3.50, 4.00, -90, 5.30, 0.4, 90),     # mundur lurus naik ramp -> Transfer Area (y=-1.3), gripper di depan
    ("wait", 5.0),                                 # TR menaruh blok di depan gripper BR
    ("arm", "main_clamp", 0.10), ("wait", 1.5), ("arm", "gripper_lift", 0.15),   # jepit, angkat
    ("go", 2.20, -1.50, 90),                       # masuk L1
    ("go", 2.72, -2.27, 90),                       # blok tepat di Building Spot L1 (2.72, -2.72)
    ("arm", "gripper_lift", 0.0), ("wait", 1.5), ("arm", "main_clamp", 0.20), ("wait", 1.5),
    ("go", 2.72, -1.50, 90),
]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def mirror(s):
    m = lambda d: (180.0 - d + 180.0) % 360.0 - 180.0
    if s[0] == "go":
        return ("go", -s[1], s[2], m(s[3]))
    if s[0] == "drive":
        return ("drive", -s[1], s[2], m(s[3]), s[4], s[5], m(s[6]))
    return s


def drive_cmd(x, y, yaw, x0, y0, line_deg, dist, speed, face_deg):
    """Kembalikan (vx, vy, wz) badan, atau None jika sudah sampai."""
    h, f = math.radians(line_deg), math.radians(face_deg)
    dx, dy = x - x0, y - y0
    if math.cos(h) * dx + math.sin(h) * dy >= dist:
        return None
    ct = -math.sin(h) * dx + math.cos(h) * dy
    k = max(-0.3, min(0.3, -1.5 * ct))
    vwx, vwy = speed * math.cos(h) - k * math.sin(h), speed * math.sin(h) + k * math.cos(h)
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vwx + s * vwy, -s * vwx + c * vwy, max(-1.0, min(1.0, 2.0 * wrap(f - yaw)))


class Mission(Node):
    def __init__(self):
        super().__init__("br_mission")
        side = self.declare_parameter("side", "blue").value
        self.arm = {k: self.create_publisher(Float64, f"/br/{k}", 10) for k in ARM}
        self.vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf = Buffer()
        self.tl = TransformListener(self.tf, self)
        self.steps = MISSION if side == "blue" else [mirror(s) for s in MISSION]

    def pause(self, sec):
        end = time.time() + sec
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def pose(self):
        t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def set_arm(self, key, v):
        for _ in range(3):
            self.arm[key].publish(Float64(data=float(v)))
            self.pause(0.05)

    def drive(self, x0, y0, line_deg, dist, speed, face_deg):
        t_end = time.time() + 3.0 * dist / speed + 5.0
        while rclpy.ok() and time.time() < t_end:
            try:
                x, y, yaw = self.pose()
            except Exception:
                self.pause(0.05); continue
            c = drive_cmd(x, y, yaw, x0, y0, line_deg, dist, speed, face_deg)
            cmd = Twist()
            if c is None:
                self.vel.publish(cmd); return True
            cmd.linear.x, cmd.linear.y, cmd.angular.z = c
            self.vel.publish(cmd)
            self.pause(0.05)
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
                self.pause(2.0); continue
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
    while rclpy.ok():
        try:
            m.pose(); break
        except Exception:
            rclpy.spin_once(m, timeout_sec=0.1)
    m.pause(3.0)
    for i, s in enumerate(m.steps, 1):
        m.get_logger().info(f"[{i}/{len(m.steps)}] {s}")
        if s[0] == "go" and not m.go(*s[1:]):
            m.get_logger().error("go gagal, misi dihentikan"); break
        elif s[0] == "drive" and not m.drive(*s[1:]):
            m.get_logger().error("drive gagal, misi dihentikan"); break
        elif s[0] == "arm":
            m.set_arm(s[1], s[2])
        elif s[0] == "wait":
            m.pause(s[1])
    m.get_logger().info("misi selesai")


if __name__ == "__main__":
    main()
''')

# ---- launch: Nav2 dan misi otomatis aktif secara bawaan
OLD_ARG = 'DeclareLaunchArgument("nav", default_value="false", description="true = jalankan Nav2 untuk BR"),'
NEW_ARG = ('DeclareLaunchArgument("nav", default_value="true", description="true = jalankan Nav2 untuk BR"),\n'
           '        DeclareLaunchArgument("auto", default_value="true", description="true = BR menjalankan misi otomatis"),')
OLD_RET = "    return acts\n"
NEW_RET = (
    '    if nav and LaunchConfiguration("auto").perform(context) == "true":\n'
    '        acts.append(TimerAction(period=10.0, actions=[ExecuteProcess(cmd=[\n'
    '            "python3", os.path.join(SCRIPTS, "br_mission_mec.py"), "--ros-args", "-p", f"side:={SIDE}", "-p", "use_sim_time:=true"], output="screen")]))\n'
    "    return acts\n")
for side in ("blue", "red"):
    f = f"{PKG}/launch/mec_{side}.launch.py"
    s = open(f).read()
    if "br_mission_mec" in s:
        continue
    if OLD_ARG not in s or OLD_RET not in s:
        sys.exit(f"GAGAL: {f} tidak sesuai (sudah diubah?)")
    open(f, "w").write(s.replace(OLD_ARG, NEW_ARG, 1).replace(OLD_RET, NEW_RET, 1))
print("[OK] br_mission_mec.py; mec_blue/mec_red sekarang: Nav2 + misi otomatis (BR), gamepad = TR")
