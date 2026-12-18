#!/usr/bin/env python3
"""Misi otomatis BR: satu launch langsung jalan. Jalankan setelah buat_nav.py."""
import os, sys

PKG = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else "~/ros2_aan/src/robot_bridge")
os.makedirs(f"{PKG}/scripts", exist_ok=True)

open(f"{PKG}/scripts/br_mission.py", "w").write('''#!/usr/bin/env python3
"""Misi otomatis BR. Koordinat = koordinat arena (m), yaw dalam derajat. Edit MISSION sesuai strategi."""
import math, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener

GRIP_CLOSED = 0.14
# Langkah untuk sisi BIRU (sisi merah dicerminkan otomatis):
# ("go", x, y, yaw) | ("grip", True/False) | ("lift", meter) | ("wait", detik)
MISSION = [
    ("lift", 0.0), ("grip", False),
    ("go", 4.60, -3.00, 90),      # naik lewat sisi timur, menghindari tangga
    ("go", 4.60, 3.60, 180),
    ("go", 3.50, 3.60, -90),      # depan kaki ramp
    ("go", 3.50, -1.30, -90),     # naik ramp -> Transfer Area
    ("wait", 5.0),                # TR menaruh blok di depan gripper BR
    ("grip", True), ("wait", 1.5), ("lift", 0.15),
    ("go", 2.20, -1.50, -90),     # masuk L1
    ("go", 2.72, -2.28, -90),     # depan Building Spot L1 (2.72, -2.72)
    ("lift", 0.0), ("wait", 1.5), ("grip", False), ("wait", 1.5),
    ("go", 2.72, -1.50, -90),
]


def mirror(s):
    if s[0] != "go":
        return s
    yaw = (180.0 - s[3] + 180.0) % 360.0 - 180.0
    return ("go", -s[1], s[2], yaw)


class Mission(Node):
    def __init__(self):
        super().__init__("br_mission")
        side = self.declare_parameter("side", "blue").value
        n = f"br_{side}"
        self.pubs = {k: self.create_publisher(Float64, f"/model/{n}/{k}", 10)
                     for k in ("lift_cmd", "grip_l_cmd", "grip_r_cmd")}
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
        elif s[0] == "grip":
            v = GRIP_CLOSED if s[1] else 0.0
            m.send("grip_l_cmd", v); m.send("grip_r_cmd", v)
        elif s[0] == "lift":
            m.send("lift_cmd", s[1])
        elif s[0] == "wait":
            m.pause(s[1])
    m.get_logger().info("misi selesai")


main()
''')

TEMPLATE = '''import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource as Src
from launch_ros.actions import Node

SIDE = "@SIDE@"
SIGN = @SIGN@
HERE = os.path.dirname(os.path.realpath(__file__))
PKG = os.path.dirname(HERE)
BR = f"br_{SIDE}"
X0, Y0, YAW0 = SIGN * 4.35, -5.15, 1.5708          # posisi spawn BR = asal frame odom
URDF = open(os.path.join(HERE, f"nav_{SIDE}.launch.py")).read().split('URDF = """')[1].split('"""')[0]


def generate_launch_description():
    sim = IncludeLaunchDescription(Src(os.path.join(HERE, f"sim_{SIDE}.launch.py")),
                                   launch_arguments={"drive": "tr"}.items())
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen", arguments=[
        "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        f"/model/{BR}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        f"/model/{BR}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        f"/model/{BR}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist"],
        remappings=[(f"/model/{BR}/odometry", "/odom"), (f"/model/{BR}/tf", "/tf"),
                    (f"/model/{BR}/cmd_vel", "/cmd_vel")])
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"robot_description": URDF, "use_sim_time": True}])
    # map = koordinat arena: odom dimulai dari pose spawn BR
    map_odom = Node(package="tf2_ros", executable="static_transform_publisher", arguments=[
        "--x", str(X0), "--y", str(Y0), "--yaw", str(YAW0), "--frame-id", "map", "--child-frame-id", "odom"])
    nav2 = IncludeLaunchDescription(
        Src(os.path.join(share("nav2_bringup"), "launch", "navigation_launch.py")),
        launch_arguments={"params_file": os.path.join(PKG, "config", "nav2_br.yaml"), "use_sim_time": "true"}.items())
    rviz = Node(package="rviz2", executable="rviz2", output="screen", parameters=[{"use_sim_time": True}],
                arguments=["-d", os.path.join(share("nav2_bringup"), "rviz", "nav2_default_view.rviz")])
    mission = ExecuteProcess(output="screen", cmd=[
        "python3", os.path.join(PKG, "scripts", "br_mission.py"),
        "--ros-args", "-p", f"side:={SIDE}", "-p", "use_sim_time:=true"])
    return LaunchDescription([sim, bridge, rsp, map_odom, rviz, TimerAction(period=8.0, actions=[nav2, mission])])
'''
for side, sign in (("blue", 1), ("red", -1)):
    open(f"{PKG}/launch/auto_{side}.launch.py", "w").write(TEMPLATE.replace("@SIDE@", side).replace("@SIGN@", str(sign)))
print("[OK] scripts/br_mission.py, launch/auto_blue.launch.py, launch/auto_red.launch.py")
