#!/usr/bin/env python3
"""Robot TR (manual) + BR (otomatis) dengan lift & gripper, plus launch sisi biru/merah."""
import math, os, re, shutil, sys

PKG = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else "~/ros2_aan/src/robot_bridge")
for d in ("models/robots", "scripts", "launch", "worlds"):
    os.makedirs(os.path.join(PKG, d), exist_ok=True)

# ---------------------------------------------------------------- model robot
def robot_sdf(name, rgb):
    col = lambda k: "%.3f %.3f %.3f 1" % tuple(c * k for c in rgb)
    def box(n, pose, size, c, mu=0.6, col_on=True):
        s = f'<visual name="{n}_v"><pose>{pose} 0 0 0</pose><geometry><box><size>{size}</size></box></geometry><material><ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual>\n'
        if col_on:
            s += f'<collision name="{n}_c"><pose>{pose} 0 0 0</pose><geometry><box><size>{size}</size></box></geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>\n'
        return s
    def inert(m, x, y, z):
        return (f"<inertial><mass>{m}</mass><inertia><ixx>{m*(y*y+z*z)/12:.6f}</ixx><iyy>{m*(x*x+z*z)/12:.6f}</iyy>"
                f"<izz>{m*(x*x+y*y)/12:.6f}</izz></inertia></inertial>")
    body, dark, grey = col(1.0), col(0.55), "0.25 0.25 0.28 1"
    casters = "".join(
        f'<visual name="cs{i}_v"><pose>{x} 0 -0.1 0 0 0</pose><geometry><sphere><radius>0.05</radius></sphere></geometry><material><ambient>{grey}</ambient><diffuse>{grey}</diffuse></material></visual>\n'
        f'<collision name="cs{i}_c"><pose>{x} 0 -0.1 0 0 0</pose><geometry><sphere><radius>0.05</radius></sphere></geometry><surface><friction><ode><mu>0.01</mu><mu2>0.01</mu2></ode></friction></surface></collision>\n'
        for i, x in enumerate((0.19, -0.19)))
    wheel = lambda side, y: f'''<link name="{side}_wheel"><pose>0 {y} 0.1 -1.570796 0 0</pose>
{inert(0.5,0,0,0).replace(inert(0.5,0,0,0), "<inertial><mass>0.5</mass><inertia><ixx>0.001354</ixx><iyy>0.001354</iyy><izz>0.0025</izz></inertia></inertial>")}
<visual name="v"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry><material><ambient>0.08 0.08 0.08 1</ambient><diffuse>0.08 0.08 0.08 1</diffuse></material></visual>
<collision name="c"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry><surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision></link>
'''
    jaw = lambda side, y: f'''<link name="grip_{side}"><pose>0.345 {y} 0.15 0 0 0</pose>{inert(0.3,0.17,0.02,0.2)}
{box("jaw", "0 0 0", "0.17 0.02 0.20", dark, mu=1.5)}</link>
'''
    jaw_joint = lambda side, ay: f'''<joint name="grip_{side}_joint" type="prismatic"><parent>carriage</parent><child>grip_{side}</child>
<axis><xyz expressed_in="__model__">0 {ay} 0</xyz><limit><lower>0</lower><upper>0.14</upper><effort>200</effort><velocity>1</velocity></limit></axis></joint>
'''
    pid = lambda j, topic, p, i, d, mx: (
        f'<plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">'
        f'<joint_name>{j}</joint_name><topic>{topic}</topic><p_gain>{p}</p_gain><i_gain>{i}</i_gain><d_gain>{d}</d_gain>'
        f'<i_max>100</i_max><i_min>-100</i_min><cmd_max>{mx}</cmd_max><cmd_min>-{mx}</cmd_min></plugin>\n')
    return f'''<?xml version="1.0" ?>
<sdf version="1.9"><model name="{name}">
<link name="chassis"><pose>0 0 0.15 0 0 0</pose>{inert(6.0,0.45,0.40,0.10)}
{box("chassis", "0 0 0", "0.45 0.40 0.10", body)}
{box("mast_l", "0.2 0.17 0.275", "0.03 0.03 0.45", grey)}
{box("mast_r", "0.2 -0.17 0.275", "0.03 0.03 0.45", grey)}
{box("mast_top", "0.2 0 0.49", "0.03 0.37 0.02", grey)}
{casters}</link>
{wheel("left", 0.24)}{wheel("right", -0.24)}
<link name="carriage"><pose>0.25 0 0.15 0 0 0</pose>{inert(1.0,0.02,0.5,0.2)}
{box("plate", "0 0 0", "0.02 0.50 0.20", dark)}</link>
{jaw("l", 0.235)}{jaw("r", -0.235)}
<joint name="left_wheel_joint" type="revolute"><parent>chassis</parent><child>left_wheel</child><axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1.79769e+308</lower><upper>1.79769e+308</upper></limit></axis></joint>
<joint name="right_wheel_joint" type="revolute"><parent>chassis</parent><child>right_wheel</child><axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1.79769e+308</lower><upper>1.79769e+308</upper></limit></axis></joint>
<joint name="lift_joint" type="prismatic"><parent>chassis</parent><child>carriage</child>
<axis><xyz>0 0 1</xyz><limit><lower>0</lower><upper>0.75</upper><effort>600</effort><velocity>1</velocity></limit></axis></joint>
{jaw_joint("l", -1)}{jaw_joint("r", 1)}
<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
<left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>
<wheel_separation>0.48</wheel_separation><wheel_radius>0.10</wheel_radius>
<topic>/model/{name}/cmd_vel</topic><odom_topic>/model/{name}/odometry</odom_topic>
</plugin>
{pid("lift_joint", f"/model/{name}/lift_cmd", 3000, 30, 150, 500)}{pid("grip_l_joint", f"/model/{name}/grip_l_cmd", 1500, 0, 40, 60)}{pid("grip_r_joint", f"/model/{name}/grip_r_cmd", 1500, 0, 40, 60)}
</model></sdf>
'''

SIDES = {"blue": ((0.12, 0.30, 0.85), 1), "red": ((0.85, 0.14, 0.14), -1)}
for side, (rgb, _) in SIDES.items():
    for r, k in (("tr", 1.0), ("br", 0.6)):
        open(f"{PKG}/models/robots/{r}_{side}.sdf", "w").write(robot_sdf(f"{r}_{side}", tuple(c*k for c in rgb)))

# ---------------------------------------------------------------- kontrol lengan
open(f"{PKG}/scripts/arm_teleop.py", "w").write('''#!/usr/bin/env python3
"""Gamepad -> lift & gripper. Y=naik, A=turun, X=jepit, B=lepas (ubah indeks di bawah bila beda)."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64

BTN_UP, BTN_DOWN, BTN_CLOSE, BTN_OPEN = 3, 0, 2, 1
LIFT_MAX, LIFT_SPEED, GRIP_CLOSED = 0.75, 0.30, 0.14

class Arm(Node):
    def __init__(self):
        super().__init__("arm_teleop")
        r = self.declare_parameter("robot", "tr_blue").value
        self.lift_pub = self.create_publisher(Float64, f"/model/{r}/lift_cmd", 10)
        self.gl = self.create_publisher(Float64, f"/model/{r}/grip_l_cmd", 10)
        self.gr = self.create_publisher(Float64, f"/model/{r}/grip_r_cmd", 10)
        self.create_subscription(Joy, "/joy", self.on_joy, 10)
        self.create_timer(0.02, self.tick)
        self.lift, self.grip, self.d = 0.0, 0.0, 0.0

    def on_joy(self, m):
        b = lambda i: i < len(m.buttons) and m.buttons[i] == 1
        self.d = (1 if b(BTN_UP) else 0) - (1 if b(BTN_DOWN) else 0)
        if b(BTN_CLOSE): self.grip = GRIP_CLOSED
        if b(BTN_OPEN): self.grip = 0.0

    def tick(self):
        self.lift = min(max(self.lift + self.d * LIFT_SPEED * 0.02, 0.0), LIFT_MAX)
        for p, v in ((self.lift_pub, self.lift), (self.gl, self.grip), (self.gr, self.grip)):
            p.publish(Float64(data=float(v)))

rclpy.init()
rclpy.spin(Arm())
''')

# ---------------------------------------------------------------- launch
TEMPLATE = '''import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIDE = "@SIDE@"
SIGN = @SIGN@
PKG = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
WORLD = os.path.join(PKG, "worlds", "arena_world.sdf")
ARM = os.path.join(PKG, "scripts", "arm_teleop.py")
START = {"tr": (SIGN * 5.15, -5.15), "br": (SIGN * 4.35, -5.15)}   # Start/Retry Zone @SIDE@


def setup(context):
    drive = LaunchConfiguration("drive").perform(context)          # tr / br
    names = {r: f"{r}_{SIDE}" for r in ("tr", "br")}
    who = names[drive]
    bridge = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    spawn = []
    for r, n in names.items():
        bridge += [f"/model/{n}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                   f"/model/{n}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"]
        bridge += [f"/model/{n}/{t}@std_msgs/msg/Float64]gz.msgs.Double" for t in ("lift_cmd", "grip_l_cmd", "grip_r_cmd")]
        x, y = START[r]
        spawn.append(Node(package="ros_gz_sim", executable="create", output="screen", arguments=[
            "-world", "arena_world", "-file", os.path.join(PKG, "models", "robots", f"{n}.sdf"),
            "-name", n, "-x", str(x), "-y", str(y), "-z", "0.02", "-Y", "1.5708"]))
    return [
        ExecuteProcess(cmd=["gz", "sim", "-r", WORLD], output="screen"),
        TimerAction(period=5.0, actions=spawn),
        Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=bridge, output="screen"),
        Node(package="joy", executable="joy_node", parameters=[{"deadzone": 0.1}]),
        Node(package="teleop_twist_joy", executable="teleop_node", parameters=[{
            "axis_linear.x": 1, "scale_linear.x": 1.0, "axis_angular.yaw": 2, "scale_angular.yaw": 1.5,
            "require_enable_button": False}], remappings=[("cmd_vel", f"/model/{who}/cmd_vel")]),
        ExecuteProcess(cmd=["python3", ARM, "--ros-args", "-p", f"robot:={who}"], output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drive", default_value="tr", description="robot yang dipegang gamepad: tr atau br"),
        OpaqueFunction(function=setup),
    ])
'''
for side, (_, sign) in SIDES.items():
    open(f"{PKG}/launch/sim_{side}.launch.py", "w").write(TEMPLATE.replace("@SIDE@", side).replace("@SIGN@", str(sign)))

# ---------------------------------------------------------------- world: buang robot lama
w = f"{PKG}/worlds/arena_world.sdf"
if os.path.exists(w):
    s = open(w).read()
    s2 = re.sub(r'\s*<model name="vehicle_blue">.*?</model>', "", s, flags=re.S)
    if s2 != s:
        shutil.copy(w, w + ".bak2"); open(w, "w").write(s2)
sp = f"{PKG}/setup.py"
if os.path.exists(sp) and "glob" not in open(sp).read():
    print("PERHATIAN: setup.py tidak memakai glob; tambahkan sim_blue/sim_red.launch.py ke data_files.")
print("[OK] robot, arm_teleop, sim_blue/sim_red.launch.py dibuat di", PKG)
