#!/usr/bin/env python3
"""Perbaikan BR: lidar di bawah + kamera (CV) + jendela kamera + misi ramp lurus. Jalankan setelah buat_auto.py."""
import os, re, sys, shutil
import yaml

PKG = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else "~/ros2_aan/src/robot_bridge")
LIDAR_X, LIDAR_Z = 0.15, 0.03            # lidar A1 di bawah sasis, bidang scan 3 cm dari lantai
CAM_X, CAM_Z, CAM_PITCH = 0.20, 0.62, 0.52   # kamera di mast, menunduk ~30 derajat
CAM_W, CAM_H, CAM_HZ = 640, 480, 15

def sub1(s, old, new, label):
    if old not in s:
        sys.exit(f"GAGAL: '{label}' tidak ketemu (file sudah diubah?)")
    return s.replace(old, new, 1)

# ---- 1. model BR: lidar turun, caster tidak terlihat lidar, kamera
CAM = f'''<sensor name="camera" type="camera"><pose>{CAM_X} 0 {CAM_Z-0.15:.3f} 0 {CAM_PITCH} 0</pose><topic>/camera/image_raw</topic><gz_frame_id>camera_link</gz_frame_id>
<update_rate>{CAM_HZ}</update_rate><always_on>1</always_on><visualize>false</visualize>
<camera><horizontal_fov>1.396</horizontal_fov><image><width>{CAM_W}</width><height>{CAM_H}</height><format>R8G8B8</format></image><clip><near>0.05</near><far>12</far></clip></camera></sensor>
'''
for side in ("blue", "red"):
    f = f"{PKG}/models/robots/br_{side}.sdf"
    s = open(f).read()
    s = re.sub(r"<pose>0\.2 0 0\.5[0-9]* 0 0 0</pose>", f"<pose>{LIDAR_X} 0 {LIDAR_Z-0.15:.3f} 0 0 0</pose>", s)
    s = re.sub(r'<visual name="cs\d_v">.*?</visual>\n', "", s, flags=re.S)
    if 'name="camera"' not in s:
        s = s.replace("</link>", CAM + "</link>", 1)
    open(f, "w").write(s)

# ---- 2. launch nav_* dan auto_*: URDF, bridge kamera, jendela kamera
for kind in ("nav", "auto"):
    for side in ("blue", "red"):
        f = f"{PKG}/launch/{kind}_{side}.launch.py"
        if not os.path.exists(f):
            continue
        s = open(f).read()
        if "camera_link" in s or "cam_view" in s:
            continue
        s = s.replace("import os\n", "import os\nfrom launch.actions import ExecuteProcess as _EP\n", 1)
        if kind == "nav":
            s = re.sub(r'<origin xyz="0\.2 0 0\.665"/>', f'<origin xyz="{LIDAR_X} 0 {LIDAR_Z}"/>', s)
            s = sub1(s, "</robot>", f'<link name="camera_link"/>\n<joint name="camera_joint" type="fixed"><parent link="base_link"/><child link="camera_link"/><origin xyz="{CAM_X} 0 {CAM_Z}" rpy="0 {CAM_PITCH} 0"/></joint>\n</robot>', "</robot>")
        s = sub1(s, 'Twist]gz.msgs.Twist"],',
                 'Twist]gz.msgs.Twist",\n        "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",\n        "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"],', "bridge")
        s = sub1(s, "    return LaunchDescription([",
                 '    viewer = _EP(cmd=["python3", os.path.join(PKG, "scripts", "cam_view.py")], output="screen")\n    return LaunchDescription([viewer, ', "return")
        open(f, "w").write(s)

# auto_*: URDF diambil dari nav_* jadi ikut berubah. ---- 3. Nav2: collision monitor tidak melihat badan robot sendiri
f = f"{PKG}/config/nav2_br.yaml"
y = yaml.safe_load(open(f))
cm = y.get("collision_monitor", {}).get("ros__parameters", {})
for name in cm.get("polygons", []):
    cm.setdefault(name, {})["enabled"] = False
yaml.safe_dump(y, open(f, "w"))

# ---- 4. viewer kamera
open(f"{PKG}/scripts/cam_view.py", "w").write('''#!/usr/bin/env python3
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
''')

# ---- 5. misi: naik ramp lurus (lidar rendah melihat ramp sebagai dinding)
m = f"{PKG}/scripts/br_mission.py"
if os.path.exists(m) and "def drive" not in open(m).read():
    shutil.copy(m, m + ".bak")
    s = open(m).read()
    s = sub1(s, "from std_msgs.msg import Float64", "from geometry_msgs.msg import Twist\nfrom std_msgs.msg import Float64", "import")
    s = re.sub(r"MISSION = \[.*?\n\]\n", '''MISSION = [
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
''', s, count=1, flags=re.S)
    s = sub1(s, '''def mirror(s):
    if s[0] != "go":
        return s
    yaw = (180.0 - s[3] + 180.0) % 360.0 - 180.0
    return ("go", -s[1], s[2], yaw)
''', '''def mirror(s):
    if s[0] == "go":
        return ("go", -s[1], s[2], (180.0 - s[3] + 180.0) % 360.0 - 180.0)
    if s[0] == "drive":
        return ("drive", -s[1], s[2], (180.0 - s[3] + 180.0) % 360.0 - 180.0, s[4], s[5])
    return s
''', "mirror")
    s = sub1(s, "        self.nav = ActionClient", '        self.vel = self.create_publisher(Twist, "/cmd_vel", 10)\n        self.nav = ActionClient', "nav")
    s = sub1(s, "    def go(self, x, y, yaw_deg):", '''    def pose(self):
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

    def go(self, x, y, yaw_deg):''', "go")
    s = sub1(s, '        elif s[0] == "grip":', '''        elif s[0] == "drive":
            if not m.drive(*s[1:]):
                m.get_logger().error("drive gagal, misi dihentikan")
                break
        elif s[0] == "grip":''', "grip")
    open(m, "w").write(s)
print("[OK] lidar bawah, kamera /camera/image_raw, cam_view.py, misi diperbarui")
