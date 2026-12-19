import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

SIDE = "blue"
SIGN = 1
PKG = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
WORLD = os.path.join(PKG, "worlds", "arena_world.sdf")
START = (SIGN * 5.15, -5.15)   # Start/Retry Zone blue


def generate_launch_description():
    n = f"tr_{SIDE}"
    bridge = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
              f"/model/{n}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
              f"/model/{n}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"]
    bridge += [f"/model/{n}/{t}@std_msgs/msg/Float64]gz.msgs.Double" for t in ("lift_cmd", "grip_l_cmd", "grip_r_cmd")]
    x, y = START
    spawn = Node(package="ros_gz_sim", executable="create", output="screen", arguments=[
        "-world", "arena_world", "-file", os.path.join(PKG, "models", "robots", f"{n}.sdf"),
        "-name", n, "-x", str(x), "-y", str(y), "-z", "0.02", "-Y", "1.5708"])
    return LaunchDescription([
        ExecuteProcess(cmd=["gz", "sim", "-r", WORLD], output="screen"),
        TimerAction(period=5.0, actions=[spawn]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=bridge, output="screen"),
        Node(package="joy", executable="joy_node", parameters=[{"deadzone": 0.1}]),
        Node(package="teleop_twist_joy", executable="teleop_node", parameters=[{
            "axis_linear.x": 1, "scale_linear.x": 1.0, "axis_angular.yaw": 2, "scale_angular.yaw": 1.5,
            "require_enable_button": False}], remappings=[("cmd_vel", "/cmd_vel_raw")]),
        Node(package="robot_bridge", executable="arm_teleop", parameters=[{"robot": n}], output="screen"),
    ])
