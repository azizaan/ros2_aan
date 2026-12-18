"""Tampilkan BR (dan lapangan) di RViz 2.

ros2 launch br_description display.launch.py            # robot + lapangan, slider sendi
ros2 launch br_description display.launch.py field:=false
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('br_description')
    robot = open(os.path.join(share, 'urdf', 'br_robot.urdf')).read()
    field = open(os.path.join(share, 'urdf', 'abu2027_field.urdf')).read()
    tf_remap = [('tf', '/tf'), ('tf_static', '/tf_static')]
    return LaunchDescription([
        DeclareLaunchArgument('field', default_value='true', description='Tampilkan lapangan'),
        DeclareLaunchArgument('gui', default_value='true', description='Slider sendi (joint_state_publisher_gui)'),
        # Posisi start BR tim merah (Start/Retry Zone dalam), menghadap +y (ke arah Storage/ramp)
        DeclareLaunchArgument('x', default_value='-4.35'), DeclareLaunchArgument('y', default_value='-5.15'),
        DeclareLaunchArgument('yaw', default_value='1.5708'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace='field',
             parameters=[{'robot_description': field}], remappings=tf_remap,
             condition=IfCondition(LaunchConfiguration('field'))),
        Node(package='tf2_ros', executable='static_transform_publisher', name='field_to_robot',
             arguments=['--x', LaunchConfiguration('x'), '--y', LaunchConfiguration('y'), '--z', '0',
                        '--yaw', LaunchConfiguration('yaw'), '--frame-id', 'field', '--child-frame-id', 'base_footprint']),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'rviz', 'display.rviz')]),
    ])
