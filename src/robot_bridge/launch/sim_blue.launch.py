import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIDE = "blue"
SIGN = 1
PKG = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
WORLD = os.path.join(PKG, "worlds", "arena_world.sdf")
START = (SIGN * 5.15, -5.15)   # Start/Retry Zone blue
SIM = {"use_sim_time": True}


def setup(context):
    n = f"tr_{SIDE}"
    require_sanctuary = LaunchConfiguration("require_sanctuary").perform(context) == "true"
    tr_f64 = ("slide_x_vel", "slide_y_vel", "slide_z_vel", "slide_yaw_vel",
              "wheel_fl_vel", "wheel_fr_vel", "wheel_rl_vel", "wheel_rr_vel",
              "lift_cmd", "grip_l_cmd", "grip_r_cmd", "laci_cmd")
    bridge = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
              "/world/arena_world/set_pose@ros_gz_interfaces/srv/SetEntityPose",
              "/tr/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
              "/tr/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"]
    bridge += [f"/tr/{t}@std_msgs/msg/Float64]gz.msgs.Double" for t in tr_f64]
    bridge += [f"/world/arena_world/model/{n}/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model"]
    x, y = START
    spawn = Node(package="ros_gz_sim", executable="create", output="screen", arguments=[
        "-world", "arena_world", "-file", os.path.join(PKG, "models", "robots", f"{n}.sdf"),
        "-name", n, "-x", str(x), "-y", str(y), "-z", "0.0", "-Y", "1.5708"])
    return [
        ExecuteProcess(cmd=["gz", "sim", "-r", WORLD], output="screen"),
        TimerAction(period=5.0, actions=[spawn]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=bridge, output="screen",
             remappings=[(f"/world/arena_world/model/{n}/joint_state", "/tr/joint_states")]),
        Node(package="joy", executable="joy_node", parameters=[{"deadzone": 0.1}]),
        Node(package="robot_bridge", executable="tr_controller",
             parameters=[{"side": SIDE}, SIM, {"require_sanctuary": require_sanctuary}], output="screen"),
        Node(package="robot_bridge", executable="cam_view", name="cam_view_tr",
             parameters=[{"topic": "/tr/camera/image_raw", "title": "TR camera / POV", "hud": True}], output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("require_sanctuary", default_value="true",
                              description="true = Mustika hanya boleh diambil setelah /br/sanctuary_ready true"),
        OpaqueFunction(function=setup)])
