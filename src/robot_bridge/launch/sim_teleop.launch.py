import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_robot_bridge = get_package_share_directory('robot_bridge')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    joy_config = os.path.join(pkg_robot_bridge, 'config', 'fantech_wgps.yaml')
    world_file = os.path.join(pkg_robot_bridge, 'worlds', 'arena_world.sdf')
    models_path = os.path.join(pkg_robot_bridge, 'models')

    # 0. Daftarkan folder models/ ke Gazebo Harmonic
    set_gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=models_path,
    )

    # 1. Jalankan Gazebo Harmonic dengan arena_world.sdf
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    # 2. Jembatan topic /cmd_vel ROS 2 -> Gazebo
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/model/vehicle_blue/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'],
        remappings=[('/model/vehicle_blue/cmd_vel', '/cmd_vel')],
        output='screen',
    )

    # 3. Node pembaca hardware gamepad Fantech WGPS
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
    )

    # 4. Node konversi /joy -> /cmd_vel
    teleop_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        parameters=[joy_config],
        output='screen',
    )

    return LaunchDescription([
        set_gz_resource_path,
        gz_sim,
        gz_bridge,
        joy_node,
        teleop_node,
    ])