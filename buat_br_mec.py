#!/usr/bin/env python3
"""BR mecanum (br_description) -> model Gazebo + driver holonomik + launch mec_blue/mec_red + Nav2 omni.
Jalankan: python3 buat_br_mec.py [PKG] [URDF]  (bawaan: ~/ros2_aan/src/robot_bridge dan ../br_description/urdf/br_robot.urdf)"""
import math, os, sys
import xml.etree.ElementTree as E
from collections import defaultdict
import numpy as np
import yaml

PKG = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else "~/ros2_aan/src/robot_bridge")
URDF = os.path.expanduser(sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(PKG.rstrip("/")), "br_description/urdf/br_robot.urdf"))
ROS = os.environ.get("ROS_PREFIX", "/opt/ros/jazzy")
for d in ("models/robots", "scripts", "launch", "config"):
    os.makedirs(f"{PKG}/{d}", exist_ok=True)

YAW0 = math.pi / 2                                   # BR dispawn menghadap +y
LIDAR = (0.2, 0.0, 0.03)                             # RPLIDAR A1 di base_link
# topik /br/<kunci> -> sendi (clamp kiri/kanan berbagi satu topik = mimic)
ARM = {"front_deploy": ["front_deploy"], "front_legs": ["front_legs_joint"],
       "rear_leg_right": ["rear_leg_right_joint"], "rear_leg_left": ["rear_leg_left_joint"],
       "gripper_lift": ["gripper_lift"], "gripper_side_shift": ["gripper_side_shift"],
       "gripper_head_deploy": ["gripper_head_deploy"],
       "main_clamp": ["main_clamp_left_joint", "main_clamp_right_joint"], "top_clamp_lift": ["top_clamp_lift"],
       "top_clamp": ["top_clamp_left_joint", "top_clamp_right_joint"], "top_clamp_flip": ["top_clamp_flip"]}
START = {"front_legs": 0.24, "rear_leg_right": 0.015, "rear_leg_left": 0.015, "main_clamp": 0.20, "top_clamp": 0.15}
WHEELS = {"fl": "wheel_front_left_joint", "fr": "wheel_front_right_joint",
          "rl": "wheel_rear_left_joint", "rr": "wheel_rear_right_joint"}

# ------------------------------------------------------------------ baca URDF
def rpy_m(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])

def T(o):
    M = np.eye(4)
    if o is not None:
        M[:3, :3] = rpy_m(*[float(v) for v in o.get("rpy", "0 0 0").split()])
        M[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
    return M

def m_rpy(R):
    if abs(R[2, 0]) < 0.999999:
        return math.atan2(R[2, 1], R[2, 2]), math.asin(-R[2, 0]), math.atan2(R[1, 0], R[0, 0])
    return 0.0, math.asin(max(-1, min(1, -R[2, 0]))), math.atan2(-R[0, 1], R[1, 1])

def pose_s(M):
    r, p, y = m_rpy(M[:3, :3])
    return "%.6f %.6f %.6f %.6f %.6f %.6f" % (M[0, 3], M[1, 3], M[2, 3], r, p, y)

root = E.parse(URDF).getroot()
mats = {m.get("name"): m.find("color").get("rgba") for m in root.findall("material") if m.find("color") is not None}
links = {l.get("name"): l for l in root.findall("link")}
joints = root.findall("joint")
cj = {j.find("child").get("link"): j for j in joints}
kids = defaultdict(list)
for j in joints:
    kids[j.find("parent").get("link")].append(j.find("child").get("link"))
_w = {}
def world(n):
    if n not in _w:
        _w[n] = np.eye(4) if n not in cj else world(cj[n].find("parent").get("link")) @ T(cj[n].find("origin"))
    return _w[n]
def mass(n):
    i = links[n].find("inertial")
    return (float(i.find("mass").get("value")) if i is not None else 0.0) + sum(mass(c) for c in kids[n])
real = [n for n, l in links.items() if n != "base_footprint" and (l.find("inertial") is not None or l.findall("visual"))]
BASE = np.eye(4); BASE[:3, :3] = rpy_m(0, 0, YAW0)

# ------------------------------------------------------------------ SDF
def link_sdf(n):
    l = links[n]
    s = f'<link name="{n}"><pose>{pose_s(BASE @ world(n))}</pose>\n'
    i = l.find("inertial")
    if i is not None:
        a = i.find("inertia")
        s += (f'<inertial><pose>{pose_s(T(i.find("origin")))}</pose><mass>{i.find("mass").get("value")}</mass><inertia>'
              + "".join(f"<{k}>{a.get(k)}</{k}>" for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")) + "</inertia></inertial>\n")
    else:
        s += "<inertial><mass>0.01</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>\n"
    mu = 1.5 if "clamp" in n else 0.8
    for k, v in enumerate(l.findall("visual")):
        g = v.find("geometry")
        if g.find("box") is not None:
            geo = f'<box><size>{g.find("box").get("size")}</size></box>'
        elif g.find("cylinder") is not None:
            c = g.find("cylinder"); geo = f'<cylinder><radius>{c.get("radius")}</radius><length>{c.get("length")}</length></cylinder>'
        else:
            sys.exit(f"geometri tidak didukung di {n}")
        mt = v.find("material"); col = mats.get(mt.get("name") if mt is not None else "", "0.5 0.5 0.5 1")
        p = pose_s(T(v.find("origin")))
        s += f'<visual name="v{k}"><pose>{p}</pose><geometry>{geo}</geometry><material><ambient>{col}</ambient><diffuse>{col}</diffuse></material></visual>\n'
        if "wheel" not in n:       # roda tidak bertabrakan (badan digerakkan kinematik)
            s += f'<collision name="c{k}"><pose>{p}</pose><geometry>{geo}</geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>\n'
    if n == "base_link":
        s += (f'<sensor name="rplidar" type="gpu_lidar"><pose>{LIDAR[0]} {LIDAR[1]} {LIDAR[2]} 0 0 0</pose><topic>/scan</topic><gz_frame_id>laser</gz_frame_id>'
              '<update_rate>5.5</update_rate><always_on>1</always_on><visualize>false</visualize><lidar><scan><horizontal><samples>360</samples><resolution>1</resolution>'
              '<min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan><range><min>0.15</min><max>12.0</max><resolution>0.01</resolution></range>'
              '<noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></lidar></sensor>\n')
    if n == "gripper_head":
        o = cj["gripper_camera"].find("origin")
        s += (f'<sensor name="camera" type="camera"><pose>{pose_s(T(o))}</pose><topic>/camera/image_raw</topic><gz_frame_id>gripper_camera</gz_frame_id>'
              '<update_rate>15</update_rate><always_on>1</always_on><visualize>false</visualize><camera><horizontal_fov>1.396</horizontal_fov>'
              '<image><width>640</width><height>480</height><format>R8G8B8</format></image><clip><near>0.05</near><far>12</far></clip></camera></sensor>\n')
    return s + "</link>\n"

def virt_link(n):
    return (f'<link name="{n}"><pose>0 0 0 0 0 0</pose><inertial><mass>1</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial></link>\n')

def virt_joint(n, typ, par, chi, ax, lo, hi):
    return (f'<joint name="{n}" type="{typ}"><parent>{par}</parent><child>{chi}</child><axis><xyz expressed_in="__model__">{ax}</xyz>'
            f'<limit><lower>{lo}</lower><upper>{hi}</upper></limit></axis></joint>\n')

def plug(kind, body):
    return f'<plugin filename="gz-sim-{kind}-system" name="gz::sim::systems::{ {"joint-controller":"JointController","joint-position-controller":"JointPositionController","joint-state-publisher":"JointStatePublisher"}[kind] }">{body}</plugin>\n'

def model_sdf(name):
    s = f'<?xml version="1.0" ?>\n<sdf version="1.9"><model name="{name}"><self_collide>false</self_collide>\n'
    s += "".join(link_sdf(n) for n in real)
    s += virt_link("slide_x_link") + virt_link("slide_y_link") + virt_link("slide_z_link")
    s += virt_joint("slide_x", "prismatic", "world", "slide_x_link", "1 0 0", -40, 40)
    s += virt_joint("slide_y", "prismatic", "slide_x_link", "slide_y_link", "0 1 0", -40, 40)
    s += virt_joint("slide_z", "prismatic", "slide_y_link", "slide_z_link", "0 0 1", -1, 3)
    s += virt_joint("slide_yaw", "revolute", "slide_z_link", "base_link", "0 0 1", "-1.79769e+308", "1.79769e+308")
    for j in joints:
        ch, pa, t = j.find("child").get("link"), j.find("parent").get("link"), j.get("type")
        if ch not in real or pa not in real:
            continue
        if t == "fixed":
            s += f'<joint name="{j.get("name")}" type="fixed"><parent>{pa}</parent><child>{ch}</child></joint>\n'; continue
        ax = j.find("axis").get("xyz"); lim = j.find("limit")
        if t == "continuous":
            lo, hi, ef, ve = "-1.79769e+308", "1.79769e+308", 10, 50
        else:
            lo, hi, ef, ve = lim.get("lower"), lim.get("upper"), lim.get("effort"), lim.get("velocity")
        s += (f'<joint name="{j.get("name")}" type="{"revolute" if t != "prismatic" else "prismatic"}"><parent>{pa}</parent><child>{ch}</child>'
              f'<axis><xyz>{ax}</xyz><limit><lower>{lo}</lower><upper>{hi}</upper><effort>{ef}</effort><velocity>{ve}</velocity></limit></axis></joint>\n')
    for v in ("slide_x", "slide_y", "slide_z", "slide_yaw"):
        s += plug("joint-controller", f"<joint_name>{v}</joint_name><topic>/br/{v}_vel</topic>")
    for k, jn in WHEELS.items():
        s += plug("joint-controller", f"<joint_name>{jn}</joint_name><topic>/br/wheel_{k}_vel</topic>")
    for key, jl in ARM.items():
        for jn in jl:
            j = [x for x in joints if x.get("name") == jn][0]; lim = j.find("limit"); eff = float(lim.get("effort"))
            m = max(mass(j.find("child").get("link")), 0.3)
            if j.get("type") == "revolute":
                p, d = eff / 0.3, 1.0
            else:
                p = eff / 0.03; d = 2 * 0.8 * math.sqrt(p * m)
            s += plug("joint-position-controller",
                      f"<joint_name>{jn}</joint_name><topic>/br/{key}</topic><p_gain>{p:.1f}</p_gain><i_gain>0</i_gain><d_gain>{d:.1f}</d_gain>"
                      f"<cmd_max>{eff}</cmd_max><cmd_min>-{eff}</cmd_min><initial_position>{START.get(key, 0.0)}</initial_position>")
    s += plug("joint-state-publisher", "")
    return s + "</model></sdf>\n"

for side in ("blue", "red"):
    open(f"{PKG}/models/robots/brm_{side}.sdf", "w").write(model_sdf(f"brm_{side}"))

# ------------------------------------------------------------------ driver holonomik + medan
open(f"{PKG}/scripts/br_sim_driver.py", "w").write('''#!/usr/bin/env python3
"""Sim BR mecanum: cmd_vel (badan) -> gerak holonomik kinematik + tinggi mengikuti medan arena,
odometri sempurna (/odom, TF odom->base_footprint), animasi roda mecanum, posisi awal lengan."""
import math, time
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster

R, L = 0.0635, 0.18 + 0.295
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


def terrain(x, y, yaw):
    """Tinggi lantai di bawah badan. L1 hanya naik lewat ramp/tangga (tanpa look-ahead); L2 dan ramp/tangga dengan look-ahead 0.15 m."""
    c, s = math.cos(yaw), math.sin(yaw)
    def pts(hx, hy, n):
        return [(x + c * a - s * b, y + s * a + c * b) for a in [hx * (2 * i / (n - 1) - 1) for i in range(n)] for b in [hy * (2 * k / (n - 1) - 1) for k in range(n)]]
    h = 0.0
    for px, py in pts(0.26, 0.25, 3):
        if abs(px) <= 3 and abs(py) <= 3: h = max(h, 0.6)
    for px, py in pts(0.41, 0.40, 5):
        ax = abs(px)
        if ax <= 1.5 and abs(py) <= 1.5: h = max(h, 0.9)
        elif 3 <= ax <= 4: h = max(h, ramp_stairs(py))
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
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.cmd, self.t_cmd, self.q, self.t0 = Twist(), 0.0, {}, time.time()
        self.create_timer(0.02, self.tick)

    def on_cmd(self, m):
        self.cmd, self.t_cmd = m, time.time()

    def on_js(self, m):
        self.q.update(zip(m.name, m.position))

    def tick(self):
        if "slide_x" not in self.q:
            return
        x, y = self.x0 + self.q["slide_x"], self.y0 + self.q["slide_y"]
        yaw, z = self.yaw0 + self.q["slide_yaw"], self.q["slide_z"]
        c = self.cmd if time.time() - self.t_cmd < 0.5 else Twist()
        vx, vy, wz = c.linear.x, c.linear.y, c.angular.z
        cy, sy = math.cos(yaw), math.sin(yaw)
        tgt = terrain(x, y, yaw) + 0.003
        out = {"x": vx * cy - vy * sy, "y": vx * sy + vy * cy, "z": max(-0.4, min(0.4, 4.0 * (tgt - z))), "yaw": wz}
        for k, v in out.items(): self.sl[k].publish(Float64(data=float(v)))
        for k, v in (("fl", vx - vy - L * wz), ("fr", vx + vy + L * wz), ("rl", vx + vy - L * wz), ("rr", vx - vy + L * wz)):
            self.wh[k].publish(Float64(data=float(v / R)))
        if time.time() - self.t0 < 4.0:          # posisi awal lengan (aturan: muat 700 mm)
            for k in ARM: self.arm[k].publish(Float64(data=START.get(k, 0.0)))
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
''')

# ------------------------------------------------------------------ gamepad BR
open(f"{PKG}/scripts/br_pad.py", "w").write('''#!/usr/bin/env python3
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
''')

# ------------------------------------------------------------------ Nav2 omni
def load(path):
    if not os.path.exists(path):
        sys.exit(f"Tidak ada {path}\nInstall: sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup")
    return yaml.safe_load(open(path))
nav = load(f"{ROS}/share/nav2_bringup/params/nav2_params.yaml")
foot = "[[0.34, 0.33], [0.34, -0.33], [-0.60, -0.33], [-0.60, 0.33]]"
for cm in ("local_costmap", "global_costmap"):
    q = nav[cm][cm]["ros__parameters"]
    q.pop("robot_radius", None); q["footprint"] = foot
g = nav["global_costmap"]["global_costmap"]["ros__parameters"]
g.update(rolling_window=True, width=30, height=30, resolution=0.05)
g["plugins"] = [p for p in g.get("plugins", []) if p != "static_layer"]
fp = nav["controller_server"]["ros__parameters"]["FollowPath"]
fp.update(motion_model="Omni", vy_max=0.5, vy_std=0.2)
for c in ("PreferForwardCritic", "PathAngleCritic"):
    fp.setdefault(c, {})["enabled"] = False
vs = nav["velocity_smoother"]["ros__parameters"]
vs.update(max_velocity=[0.5, 0.5, 2.0], min_velocity=[-0.5, -0.5, -2.0], max_accel=[2.5, 2.5, 3.2], max_decel=[-2.5, -2.5, -3.2])
cmon = nav.get("collision_monitor", {}).get("ros__parameters", {})
for name in cmon.get("polygons", []):
    cmon.setdefault(name, {})["enabled"] = False
yaml.safe_dump(nav, open(f"{PKG}/config/nav2_mec.yaml", "w"))

# ------------------------------------------------------------------ launch
TEMPLATE = '''import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource as Src
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIDE = "@SIDE@"
SIGN = @SIGN@
PKG = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
WORLD = os.path.join(PKG, "worlds", "arena_world.sdf")
SCRIPTS = os.path.join(PKG, "scripts")
TR, BRM = f"tr_{SIDE}", f"brm_{SIDE}"
ARM = @ARM@
SIM = {"use_sim_time": True}


def setup(context):
    drive = LaunchConfiguration("drive").perform(context)
    nav = LaunchConfiguration("nav").perform(context) == "true"
    urdf = open(os.path.join(share("br_description"), "urdf", "br_robot.urdf")).read()
    f64 = lambda t: f"/br/{t}@std_msgs/msg/Float64]gz.msgs.Double"
    bridge = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock", "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
              "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image", "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
              f"/world/arena_world/model/{BRM}/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model",
              f"/model/{TR}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist"]
    bridge += [f"/model/{TR}/{t}@std_msgs/msg/Float64]gz.msgs.Double" for t in ("lift_cmd", "grip_l_cmd", "grip_r_cmd")]
    bridge += [f64(f"slide_{k}_vel") for k in ("x", "y", "z", "yaw")] + [f64(f"wheel_{k}_vel") for k in ("fl", "fr", "rl", "rr")]
    bridge += [f64(k) for k in ARM]
    spawn = lambda n, x, y, z, yaw: Node(package="ros_gz_sim", executable="create", output="screen", arguments=[
        "-world", "arena_world", "-file", os.path.join(PKG, "models", "robots", f"{n}.sdf"), "-name", n,
        "-x", str(x), "-y", str(y), "-z", str(z), "-Y", str(yaw)])
    acts = [
        ExecuteProcess(cmd=["gz", "sim", "-r", WORLD], output="screen"),
        TimerAction(period=5.0, actions=[spawn(TR, SIGN * 5.15, -5.15, 0.02, 1.5708), spawn(BRM, SIGN * 4.35, -5.15, 0.0, 0.0)]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen", arguments=bridge,
             remappings=[(f"/world/arena_world/model/{BRM}/joint_state", "/joint_states")]),
        Node(package="joy", executable="joy_node", parameters=[{"deadzone": 0.1}]),
        Node(package="teleop_twist_joy", executable="teleop_node", parameters=[{
            "axis_linear.x": 1, "scale_linear.x": 1.0, "axis_linear.y": 0, "scale_linear.y": 1.0,
            "axis_angular.yaw": 2, "scale_angular.yaw": 1.5, "require_enable_button": False}],
            remappings=[("cmd_vel", "/cmd_vel_raw")]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": urdf, **SIM}]),
        Node(package="tf2_ros", executable="static_transform_publisher", arguments=[
            "--frame-id", "map", "--child-frame-id", "odom"]),
        Node(package="tf2_ros", executable="static_transform_publisher", arguments=[
            "--x", "0.2", "--z", "0.03", "--frame-id", "base_link", "--child-frame-id", "laser"]),
        ExecuteProcess(cmd=["python3", os.path.join(SCRIPTS, "br_sim_driver.py"), "--ros-args", "-p", f"side:={SIDE}", "-p", "use_sim_time:=true"], output="screen"),
        ExecuteProcess(cmd=["python3", os.path.join(SCRIPTS, "cam_view.py")], output="screen"),
        Node(package="rviz2", executable="rviz2", output="screen", parameters=[SIM],
             arguments=["-d", os.path.join(share("nav2_bringup"), "rviz", "nav2_default_view.rviz")]),
    ]
    if drive == "br":
        acts.append(ExecuteProcess(cmd=["python3", os.path.join(SCRIPTS, "br_pad.py")], output="screen"))
    else:
        acts.append(ExecuteProcess(cmd=["python3", os.path.join(SCRIPTS, "arm_teleop.py"), "--ros-args", "-p", f"robot:={TR}"], output="screen"))
    if nav:
        acts.append(TimerAction(period=8.0, actions=[IncludeLaunchDescription(
            Src(os.path.join(share("nav2_bringup"), "launch", "navigation_launch.py")),
            launch_arguments={"params_file": os.path.join(PKG, "config", "nav2_mec.yaml"), "use_sim_time": "true"}.items())]))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drive", default_value="tr", description="gamepad memegang: tr (diff, manual) atau br (mecanum)"),
        DeclareLaunchArgument("nav", default_value="false", description="true = jalankan Nav2 untuk BR"),
        OpaqueFunction(function=setup)])
'''
for side, sign in (("blue", 1), ("red", -1)):
    open(f"{PKG}/launch/mec_{side}.launch.py", "w").write(
        TEMPLATE.replace("@SIDE@", side).replace("@SIGN@", str(sign)).replace("@ARM@", repr(list(ARM))))
print("[OK] brm_blue/red.sdf, br_sim_driver.py, br_pad.py, nav2_mec.yaml, mec_blue/mec_red.launch.py")
