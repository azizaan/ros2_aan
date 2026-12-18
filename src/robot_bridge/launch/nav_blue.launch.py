import os
from launch.actions import ExecuteProcess as _EP
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource as Src
from launch_ros.actions import Node

SIDE = "blue"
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
<joint name="laser_joint" type="fixed"><parent link="base_link"/><child link="laser"/><origin xyz="0.15 0 0.03"/></joint>
<link name="camera_link"/>
<joint name="camera_joint" type="fixed"><parent link="base_link"/><child link="camera_link"/><origin xyz="0.2 0 0.62" rpy="0 0.52 0"/></joint>
</robot>"""


def generate_launch_description():
    sim = IncludeLaunchDescription(Src(os.path.join(HERE, f"sim_{SIDE}.launch.py")),
                                   launch_arguments={"drive": "tr"}.items())
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen", arguments=[
        "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        f"/model/{BR}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        f"/model/{BR}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        f"/model/{BR}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"],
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
    viewer = _EP(cmd=["python3", os.path.join(PKG, "scripts", "cam_view.py")], output="screen")
    return LaunchDescription([viewer, sim, bridge, rsp, TimerAction(period=8.0, actions=[slam, nav2]), rviz])
