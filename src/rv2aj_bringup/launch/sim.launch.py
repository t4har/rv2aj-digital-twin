"""RV-2AJ under ros2_control, in Gazebo or on fake hardware.

    ros2 launch rv2aj_bringup sim.launch.py                    # Gazebo + RViz
    ros2 launch rv2aj_bringup sim.launch.py headless:=true     # Gazebo without its window
    ros2 launch rv2aj_bringup sim.launch.py hardware:=mock     # no physics, instant (for MoveIt / quick tests)

Then move the arm with:  ros2 run rv2aj_bringup demo_trajectory.py
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from snap_env import snap_env_fix  # noqa: E402


def _setup(context):
    hardware = LaunchConfiguration('hardware').perform(context)
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    rviz = LaunchConfiguration('rviz').perform(context) == 'true'
    if hardware not in ('gz', 'mock'):
        raise RuntimeError(f"hardware must be 'gz' or 'mock', got '{hardware}'")
    use_gz = hardware == 'gz'

    bringup = get_package_share_directory('rv2aj_bringup')
    description_share = get_package_share_directory('rv2aj_description')
    controllers = os.path.join(bringup, 'config', 'controllers.yaml')

    robot_description = ParameterValue(Command([
        'xacro ', os.path.join(bringup, 'urdf', 'rv2aj_system.urdf.xacro'),
        ' hardware:=', hardware, ' controllers_file:=', controllers]), value_type=str)
    sim_time = {'use_sim_time': use_gz}

    actions = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                    parameters=[{'robot_description': robot_description}, sim_time], output='screen')]

    controller_names = ['joint_state_broadcaster', 'arm_controller', 'gripper_controller']
    if use_gz:
        controller_names.append('gripper_mimic_controller')  # second finger (see gripper_mimic_relay.py)
    spawners = [  # one spawner: parallel spawners can stall the controller manager
        Node(package='controller_manager', executable='spawner', parameters=[sim_time],
             arguments=controller_names + ['--controller-manager', '/controller_manager'], output='screen'),
    ]

    if use_gz:
        # Let Gazebo resolve package://rv2aj_description/... mesh paths.
        actions.append(AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                                 os.path.dirname(description_share)))
        gz_args = ('-s ' if headless else '') + '-r -v 1 empty.sdf'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()))
        spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                     arguments=['-topic', 'robot_description', '-name', 'rv2aj', '-allow_renaming', 'true'])
        actions += [
            spawn,
            Node(package='rv2aj_bringup', executable='gripper_mimic_relay.py', parameters=[sim_time]),
            Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawners)),
        ]
    else:
        actions.append(Node(package='controller_manager', executable='ros2_control_node',
                            parameters=[controllers], output='screen',
                            remappings=[('~/robot_description', '/robot_description')]))
        actions += spawners

    if rviz:
        actions.append(Node(package='rviz2', executable='rviz2', output='log', parameters=[sim_time],
                            arguments=['-d', os.path.join(description_share, 'rviz', 'display.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription(snap_env_fix() + [
        DeclareLaunchArgument('hardware', default_value='gz', description="'gz' (Gazebo) or 'mock'"),
        DeclareLaunchArgument('headless', default_value='false', description='Run Gazebo without its window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        OpaqueFunction(function=_setup),
    ])
