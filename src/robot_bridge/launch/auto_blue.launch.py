import os
from launch.actions import ExecuteProcess as _EP
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource as Src
from launch_ros.actions import Node

SIDE = "blue"
SIGN = 1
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
        f"/model/{BR}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"],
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
    viewer = _EP(cmd=["python3", os.path.join(PKG, "scripts", "cam_view.py")], output="screen")
    return LaunchDescription([viewer, sim, bridge, rsp, map_odom, rviz, TimerAction(period=8.0, actions=[nav2, mission])])
