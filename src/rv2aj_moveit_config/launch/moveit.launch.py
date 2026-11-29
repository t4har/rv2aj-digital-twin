"""MoveIt 2 for the RV-2AJ on top of rv2aj_bringup.

    ros2 launch rv2aj_moveit_config moveit.launch.py                 # fake hardware (default)
    ros2 launch rv2aj_moveit_config moveit.launch.py hardware:=gz    # Gazebo
    ros2 launch rv2aj_moveit_config moveit.launch.py hardware:=real port:=/dev/ttyUSB0   # real robot
    ros2 launch rv2aj_moveit_config moveit.launch.py hardware:=real port:=/tmp/rv2aj_fake_cr1  # fake CR1
    ros2 launch rv2aj_moveit_config moveit.launch.py rviz:=false
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

BRINGUP = get_package_share_directory('rv2aj_bringup')
sys.path.insert(0, os.path.join(BRINGUP, 'launch'))
from snap_env import snap_env_fix  # noqa: E402


def moveit_config(hardware):
    return (
        MoveItConfigsBuilder('rv2aj', package_name='rv2aj_moveit_config')
        .robot_description(
            file_path=os.path.join(BRINGUP, 'urdf', 'rv2aj_system.urdf.xacro'),
            mappings={'hardware': hardware,
                      'controllers_file': os.path.join(BRINGUP, 'config', 'controllers.yaml')})
        .robot_description_semantic(file_path='config/rv2aj.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .to_moveit_configs()
    )


def _setup(context):
    hardware = LaunchConfiguration('hardware').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context) == 'true'
    headless = LaunchConfiguration('headless').perform(context)
    if hardware not in ('mock', 'gz', 'real'):
        raise RuntimeError(f"hardware must be 'mock', 'gz' or 'real', got '{hardware}'")
    cfg = moveit_config(hardware)
    sim_time = {'use_sim_time': hardware == 'gz'}
    move_group_params = [cfg.to_dict(), sim_time, {'publish_robot_description_semantic': True}]

    if hardware == 'real':
        port = LaunchConfiguration('port').perform(context)
        robot = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('rv2aj_driver'), 'launch', 'robot.launch.py')),
            launch_arguments={'mode': 'command', 'port': port, 'rviz': 'false'}.items())
        # The real robot stops at each waypoint and is speed-capped, so it takes longer than planned.
        move_group_params.append({'trajectory_execution.execution_duration_monitoring': False})
    else:
        robot = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(BRINGUP, 'launch', 'sim.launch.py')),
            launch_arguments={'hardware': hardware, 'rviz': 'false', 'headless': headless}.items())

    actions = [
        robot,
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=move_group_params),
    ]
    if rviz:
        actions.append(Node(
            package='rviz2', executable='rviz2', output='log',
            arguments=['-d', os.path.join(get_package_share_directory('rv2aj_moveit_config'),
                                          'rviz', 'moveit.rviz')],
            parameters=[cfg.robot_description, cfg.robot_description_semantic,
                        cfg.robot_description_kinematics, cfg.planning_pipelines,
                        cfg.joint_limits, sim_time]))
    return actions


def generate_launch_description():
    return LaunchDescription(snap_env_fix() + [
        DeclareLaunchArgument('hardware', default_value='mock', description="'mock', 'gz' or 'real'"),
        DeclareLaunchArgument('port', default_value='', description='serial port for hardware:=real '
                              '(default: rv2aj_driver/config/driver.yaml)'),
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo without its window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz with the MoveIt panel'),
        OpaqueFunction(function=_setup),
    ])
