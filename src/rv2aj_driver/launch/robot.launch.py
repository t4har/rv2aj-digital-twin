"""The digital twin connected to the real RV-2AJ (or to the fake controller).

    ros2 launch rv2aj_driver robot.launch.py                                  # mirror the real robot
    ros2 launch rv2aj_driver robot.launch.py mode:=command                    # also accept motions
    ros2 launch rv2aj_driver robot.launch.py port:=/tmp/rv2aj_fake_cr1        # use the fake controller

For MoveIt on the real robot use:  ros2 launch rv2aj_moveit_config moveit.launch.py hardware:=real
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.join(get_package_share_directory('rv2aj_bringup'), 'launch'))
from snap_env import snap_env_fix  # noqa: E402


def _setup(context):
    cfg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    description = get_package_share_directory('rv2aj_description')
    overrides = {'mode': cfg('mode')}
    if cfg('port'):
        overrides['port'] = cfg('port')

    actions = [
        Node(package='rv2aj_driver', executable='driver', name='rv2aj_driver', output='screen',
             parameters=[os.path.join(get_package_share_directory('rv2aj_driver'), 'config', 'driver.yaml'),
                         overrides]),
    ]
    if cfg('state_publisher') == 'true':
        actions.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher', output='screen',
            parameters=[{'robot_description': ParameterValue(
                Command(['xacro ', os.path.join(description, 'urdf', 'rv2aj.urdf.xacro')]), value_type=str)}]))
    if cfg('rviz') == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', os.path.join(description, 'rviz', 'display.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription(snap_env_fix() + [
        DeclareLaunchArgument('mode', default_value='mirror', description="'mirror' (read-only) or 'command'"),
        DeclareLaunchArgument('port', default_value='', description='serial port (default: config/driver.yaml)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('state_publisher', default_value='true',
                              description='start robot_state_publisher (MoveIt launch turns this off)'),
        OpaqueFunction(function=_setup),
    ])
