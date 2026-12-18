import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource as Src
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIDE = "red"
SIGN = -1
PKG = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
WORLD = os.path.join(PKG, "worlds", "arena_world.sdf")
SCRIPTS = os.path.join(PKG, "scripts")
TR, BRM = f"tr_{SIDE}", f"brm_{SIDE}"
ARM = ['front_deploy', 'front_legs', 'rear_leg_right', 'rear_leg_left', 'gripper_lift', 'gripper_side_shift', 'gripper_head_deploy', 'main_clamp', 'top_clamp_lift', 'top_clamp', 'top_clamp_flip']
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
    if LaunchConfiguration("auto").perform(context) == "true":
        acts.append(TimerAction(period=10.0, actions=[ExecuteProcess(cmd=[
            "python3", os.path.join(SCRIPTS, "br_mission_mec.py"), "--ros-args", "-p", f"side:={SIDE}", "-p", "use_sim_time:=true"], output="screen")]))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drive", default_value="tr", description="gamepad memegang: tr (diff, manual) atau br (mecanum)"),
        DeclareLaunchArgument("nav", default_value="false", description="true = jalankan Nav2 untuk BR"),
        DeclareLaunchArgument("auto", default_value="true", description="true = BR menjalankan misi otomatis"),
        OpaqueFunction(function=setup)])
