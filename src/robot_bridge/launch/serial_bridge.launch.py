from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0",
                              description="Port serial ESP32"),
        DeclareLaunchArgument("baud", default_value="115200"),
        DeclareLaunchArgument("cmd_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("joy_topic", default_value="/joy"),
        DeclareLaunchArgument("cmd_timeout", default_value="0.5"),
    ]
    node = Node(
        package="robot_bridge",
        executable="serial_bridge",
        name="serial_bridge",
        output="screen",
        parameters=[{
            "port": LaunchConfiguration("port"),
            "baud": ParameterValue(LaunchConfiguration("baud"), value_type=int),
            "cmd_topic": LaunchConfiguration("cmd_topic"),
            "joy_topic": LaunchConfiguration("joy_topic"),
            "cmd_timeout": ParameterValue(
                LaunchConfiguration("cmd_timeout"), value_type=float),
        }],
    )
    return LaunchDescription(args + [node])
