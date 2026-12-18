#!/usr/bin/env python3
"""BR: RPLIDAR A1 (sim) + SLAM Toolbox + Nav2 + RViz. Jalankan setelah buat_robot.py."""
import os, re, sys, shutil
import yaml

PKG = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else "~/ros2_aan/src/robot_bridge")
ROS = os.environ.get("ROS_PREFIX", "/opt/ros/jazzy")
LZ = 0.665                      # tinggi bidang scan dari lantai (m), di atas mast
LX = 0.20                       # posisi lidar di depan base_link (m)
os.makedirs(f"{PKG}/config", exist_ok=True)

# ---- 1. sensor RPLIDAR A1M8 di BR (0.15-12 m, 360 sampel, 10 Hz) + frame odom/base_link
SENSOR = f'''<visual name="rplidar_v"><pose>{LX} 0 {LZ-0.15} 0 0 0</pose><geometry><cylinder><radius>0.035</radius><length>0.04</length></cylinder></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
<sensor name="rplidar" type="gpu_lidar"><pose>{LX} 0 {LZ-0.15} 0 0 0</pose><topic>/scan</topic><gz_frame_id>laser</gz_frame_id>
<update_rate>10</update_rate><always_on>1</always_on><visualize>false</visualize>
<lidar><scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan>
<range><min>0.15</min><max>12.0</max><resolution>0.01</resolution></range>
<noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></lidar></sensor>
'''
for side in ("blue", "red"):
    f = f"{PKG}/models/robots/br_{side}.sdf"
    s = open(f).read()
    if "gpu_lidar" not in s:
        s = s.replace("</link>", SENSOR + "</link>", 1)
        o = f"<odom_topic>/model/br_{side}/odometry</odom_topic>"
        s = s.replace(o, o + f"<frame_id>odom</frame_id><child_frame_id>base_link</child_frame_id><tf_topic>/model/br_{side}/tf</tf_topic>")
        open(f, "w").write(s)

# ---- 2. world: aktifkan sistem sensor (render)
w = f"{PKG}/worlds/arena_world.sdf"
s = open(w).read()
if "gz-sim-sensors-system" not in s:
    shutil.copy(w, w + ".bak3")
    p = '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>\n    '
    open(w, "w").write(s.replace("<!-- Lapangan Utama -->", p + "<!-- Lapangan Utama -->", 1))

# ---- 3. parameter SLAM & Nav2 dari file bawaan distro
def load(path):
    if not os.path.exists(path):
        sys.exit(f"Tidak ada {path}\nInstall: sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-robot-state-publisher")
    return yaml.safe_load(open(path))

slam = load(f"{ROS}/share/slam_toolbox/config/mapper_params_online_async.yaml")
p = slam["slam_toolbox"]["ros__parameters"]
p.update(base_frame="base_link", odom_frame="odom", map_frame="map", scan_topic="/scan",
         max_laser_range=12.0, mode="mapping")
yaml.safe_dump(slam, open(f"{PKG}/config/slam_br.yaml", "w"))

nav = load(f"{ROS}/share/nav2_bringup/params/nav2_params.yaml")
foot = "[[0.43, 0.27], [0.43, -0.27], [-0.24, -0.27], [-0.24, 0.27]]"
for cm in ("local_costmap", "global_costmap"):
    q = nav[cm][cm]["ros__parameters"]
    q.pop("robot_radius", None)
    q["footprint"] = foot
yaml.safe_dump(nav, open(f"{PKG}/config/nav2_br.yaml", "w"))

# ---- 4. launch nav_blue / nav_red
TEMPLATE = '''import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource as Src
from launch_ros.actions import Node

SIDE = "@SIDE@"
HERE = os.path.dirname(os.path.realpath(__file__))
PKG = os.path.dirname(HERE)
BR = f"br_{SIDE}"
URDF = """<robot name="br">
<material name="g"><color rgba="0.45 0.45 0.5 1"/></material>
<link name="base_link">
<visual><origin xyz="0 0 0.15"/><geometry><box size="0.45 0.40 0.10"/></geometry><material name="g"/></visual>
<visual><origin xyz="0.25 0 0.15"/><geometry><box size="0.02 0.50 0.20"/></geometry><material name="g"/></visual>
<visual><origin xyz="0.345 0.235 0.15"/><geometry><box size="0.17 0.02 0.20"/></geometry><material name="g"/></visual>
<visual><origin xyz="0.345 -0.235 0.15"/><geometry><box size="0.17 0.02 0.20"/></geometry><material name="g"/></visual>
<visual><origin xyz="0 0.24 0.1" rpy="1.5708 0 0"/><geometry><cylinder radius="0.1" length="0.05"/></geometry><material name="g"/></visual>
<visual><origin xyz="0 -0.24 0.1" rpy="1.5708 0 0"/><geometry><cylinder radius="0.1" length="0.05"/></geometry><material name="g"/></visual>
</link>
<link name="laser"/>
<joint name="laser_joint" type="fixed"><parent link="base_link"/><child link="laser"/><origin xyz="@LX@ 0 @LZ@"/></joint>
</robot>"""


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
    slam = IncludeLaunchDescription(
        Src(os.path.join(share("slam_toolbox"), "launch", "online_async_launch.py")),
        launch_arguments={"slam_params_file": os.path.join(PKG, "config", "slam_br.yaml"), "use_sim_time": "true"}.items())
    nav2 = IncludeLaunchDescription(
        Src(os.path.join(share("nav2_bringup"), "launch", "navigation_launch.py")),
        launch_arguments={"params_file": os.path.join(PKG, "config", "nav2_br.yaml"), "use_sim_time": "true"}.items())
    rviz = Node(package="rviz2", executable="rviz2", output="screen", parameters=[{"use_sim_time": True}],
                arguments=["-d", os.path.join(share("nav2_bringup"), "rviz", "nav2_default_view.rviz")])
    return LaunchDescription([sim, bridge, rsp, TimerAction(period=8.0, actions=[slam, nav2]), rviz])
'''
for side in ("blue", "red"):
    open(f"{PKG}/launch/nav_{side}.launch.py", "w").write(
        TEMPLATE.replace("@SIDE@", side).replace("@LX@", str(LX)).replace("@LZ@", str(LZ)))
print("[OK] lidar BR, world sensors, config/slam_br.yaml, config/nav2_br.yaml, nav_blue/nav_red.launch.py")
