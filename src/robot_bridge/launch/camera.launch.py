from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument("device", default_value="/dev/video0",
                              description="Perangkat V4L2 kamera USB (Logitech 1080p)"),
        DeclareLaunchArgument("width", default_value="1920"),
        DeclareLaunchArgument("height", default_value="1080"),
        DeclareLaunchArgument("fps", default_value="30.0"),
        DeclareLaunchArgument("fourcc", default_value="MJPG"),
        DeclareLaunchArgument("frame_id", default_value="gripper_camera"),
        DeclareLaunchArgument("hfov", default_value="1.2"),
    ]
    node = Node(
        package="robot_bridge",
        executable="usb_camera",
        name="usb_camera",
        output="screen",
        parameters=[{
            "device": LaunchConfiguration("device"),
            "width": ParameterValue(LaunchConfiguration("width"), value_type=int),
            "height": ParameterValue(LaunchConfiguration("height"), value_type=int),
            "fps": ParameterValue(LaunchConfiguration("fps"), value_type=float),
            "fourcc": LaunchConfiguration("fourcc"),
            "frame_id": LaunchConfiguration("frame_id"),
            "hfov": ParameterValue(LaunchConfiguration("hfov"), value_type=float),
        }],
    )
    return LaunchDescription(args + [node])
