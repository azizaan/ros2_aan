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
CONFIG = os.path.join(PKG, "config")
TR, BRM = f"tr_{SIDE}", f"brm_{SIDE}"
ARM = ['front_deploy', 'front_legs', 'rear_leg_right', 'rear_leg_left', 'gripper_lift', 'gripper_side_shift', 'gripper_head_deploy', 'main_clamp', 'top_clamp_lift', 'top_clamp', 'top_clamp_flip']
SIM = {"use_sim_time": True}


def setup(context):
    drive = LaunchConfiguration("drive").perform(context)
    nav = LaunchConfiguration("nav").perform(context) == "true"
    slam = LaunchConfiguration("slam").perform(context) == "true"
    auto = LaunchConfiguration("auto").perform(context) == "true"
    require_start = LaunchConfiguration("require_start").perform(context) == "true"
    gui = LaunchConfiguration("gui").perform(context) == "true"
    gz_gui = LaunchConfiguration("gz_gui").perform(context) == "true"
    spawn_tr = LaunchConfiguration("spawn_tr").perform(context) == "true"
    urdf = open(os.path.join(share("br_description"), "urdf", "br_robot.urdf")).read()
    f64 = lambda t: f"/br/{t}@std_msgs/msg/Float64]gz.msgs.Double"
    bridge = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock", "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
              "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image", "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
              f"/world/arena_world/model/{BRM}/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model"]
    if spawn_tr:
        tr_f64 = ("slide_x_vel", "slide_y_vel", "slide_z_vel", "slide_yaw_vel",
                  "wheel_fl_vel", "wheel_fr_vel", "wheel_rl_vel", "wheel_rr_vel",
                  "lift_cmd", "grip_l_cmd", "grip_r_cmd", "laci_cmd")
        bridge += [f"/tr/{t}@std_msgs/msg/Float64]gz.msgs.Double" for t in tr_f64]
        bridge += [f"/world/arena_world/model/{TR}/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model"]
        bridge += ["/tr/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                   "/tr/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"]
    bridge += [f64(f"slide_{k}_vel") for k in ("x", "y", "z", "yaw")] + [f64(f"wheel_{k}_vel") for k in ("fl", "fr", "rl", "rr")]
    bridge += [f64(k) for k in ARM]
    bridge += ["/world/arena_world/set_pose@ros_gz_interfaces/srv/SetEntityPose"]
    spawn = lambda n, x, y, z, yaw: Node(package="ros_gz_sim", executable="create", output="screen", arguments=[
        "-world", "arena_world", "-file", os.path.join(PKG, "models", "robots", f"{n}.sdf"), "-name", n,
        "-x", str(x), "-y", str(y), "-z", str(z), "-Y", str(yaw)])
    spawns = [spawn(BRM, SIGN * 4.35, -5.15, 0.0, 0.0)]
    if spawn_tr:
        spawns.insert(0, spawn(TR, SIGN * 5.15, -5.15, 0.0, 1.5708))
    acts = [
        ExecuteProcess(cmd=["gz", "sim", "-r"] + ([] if gz_gui else ["-s"]) + [WORLD], output="screen"),
        TimerAction(period=5.0, actions=spawns),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen", arguments=bridge,
             remappings=[(f"/world/arena_world/model/{BRM}/joint_state", "/joint_states"),
                         (f"/world/arena_world/model/{TR}/joint_state", "/tr/joint_states")] if spawn_tr else
                        [(f"/world/arena_world/model/{BRM}/joint_state", "/joint_states")]),
        Node(package="joy", executable="joy_node", parameters=[{"deadzone": 0.1}]),
        Node(package="teleop_twist_joy", executable="teleop_node", parameters=[os.path.join(CONFIG, "fantech_wgps.yaml")],
             remappings=[("cmd_vel", "/cmd_vel_raw")]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": urdf}, SIM]),
        Node(package="tf2_ros", executable="static_transform_publisher", arguments=[
            "--x", "0.2", "--z", "0.03", "--frame-id", "base_link", "--child-frame-id", "laser"]),
        Node(package="robot_bridge", executable="br_sim_driver", parameters=[{"side": SIDE}, SIM], output="screen"),
    ]
    if slam:
        acts.append(TimerAction(period=5.0, actions=[IncludeLaunchDescription(
            Src(os.path.join(share("slam_toolbox"), "launch", "online_async_launch.py")),
            launch_arguments={"slam_params_file": os.path.join(CONFIG, "slam_br_sim.yaml"), "use_sim_time": "true"}.items())]))
    else:
        acts.append(Node(package="tf2_ros", executable="static_transform_publisher", arguments=[
            "--frame-id", "map", "--child-frame-id", "odom"]))
    if gui:
        acts += [
            Node(package="robot_bridge", executable="cam_view", name="cam_view_br", output="screen"),
            Node(package="rviz2", executable="rviz2", output="screen", parameters=[SIM],
                 arguments=["-d", os.path.join(share("nav2_bringup"), "rviz", "nav2_default_view.rviz")]),
        ]
        if spawn_tr:
            acts.append(Node(package="robot_bridge", executable="cam_view", name="cam_view_tr",
                             parameters=[{"topic": "/tr/camera/image_raw", "title": "TR camera / POV", "hud": True}],
                             output="screen"))
    if drive == "br":
        acts.append(Node(package="robot_bridge", executable="br_pad", output="screen"))
    elif spawn_tr:
        acts.append(Node(package="robot_bridge", executable="tr_controller",
                         parameters=[{"side": SIDE}, SIM, {"require_sanctuary": True}], output="screen"))
    if nav:
        acts.append(TimerAction(period=8.0, actions=[IncludeLaunchDescription(
            Src(os.path.join(share("nav2_bringup"), "launch", "navigation_launch.py")),
            launch_arguments={"params_file": os.path.join(CONFIG, "nav2_mec.yaml"), "use_sim_time": "true"}.items())]))
    if auto:
        wait_tr = spawn_tr and LaunchConfiguration("wait_for_tr").perform(context) == "true"
        acts.append(TimerAction(period=10.0, actions=[
            Node(package="robot_bridge", executable="br_mission_mec", parameters=[
                {"side": SIDE}, SIM, {"require_start": require_start}, {"wait_for_tr": wait_tr}], output="screen")]))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drive", default_value="tr", description="gamepad memegang: tr (manual TR) atau br (manual BRM)"),
        DeclareLaunchArgument("nav", default_value="false", description="true = jalankan Nav2 untuk BR"),
        DeclareLaunchArgument("slam", default_value="false", description="true = jalankan SLAM Toolbox (menggantikan map->odom statis)"),
        DeclareLaunchArgument("auto", default_value="false", description="true = BR menjalankan misi otomatis"),
        DeclareLaunchArgument("gui", default_value="true", description="true = buka RViz dan jendela kamera"),
        DeclareLaunchArgument("gz_gui", default_value="true", description="false = Gazebo server saja (lebih cepat; lihat lewat RViz/kamera)"),
        DeclareLaunchArgument("spawn_tr", default_value="true", description="false = jangan spawn robot TR (simulasi BR saja)"),
        DeclareLaunchArgument("require_start", default_value="false", description="true = misi menunggu start switch di /br/start"),
        DeclareLaunchArgument("wait_for_tr", default_value="true", description="true = BR menunggu penyerahan blok/Mustika dari TR manual (otomatis false bila spawn_tr:=false)"),
        OpaqueFunction(function=setup)])
