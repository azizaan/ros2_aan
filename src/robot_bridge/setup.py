import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_bridge'


def get_data_files():
    data_files = [
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.py')),
    ]
    for root, _, files in os.walk('models'):
        if files:
            install_dir = os.path.join('share', package_name, root)
            file_paths = [os.path.join(root, f) for f in files]
            data_files.append((install_dir, file_paths))
    return data_files


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=get_data_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aan',
    maintainer_email='aan@todo.todo',
    description='Bridge komunikasi dan teleop robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge = robot_bridge.serial_bridge_node:main',
            'br_sim_driver = robot_bridge.scripts_cli:sim_driver',
            'br_mission_mec = robot_bridge.scripts_cli:mission_mec',
            'br_pad = robot_bridge.scripts_cli:pad',
            'arm_teleop = robot_bridge.scripts_cli:arm_teleop',
            'tr_controller = robot_bridge.scripts_cli:tr_controller',
            'cam_view = robot_bridge.scripts_cli:cam_view',
            'usb_camera = robot_bridge.scripts_cli:usb_camera',
        ],
    },
)
