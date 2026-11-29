"""Show the RV-2AJ in RViz with joint sliders.

    ros2 launch rv2aj_description display.launch.py            # sliders (GUI if installed)
    ros2 launch rv2aj_description display.launch.py gui:=false # no slider node (e.g. joint states come from the real robot)
"""
import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, SetEnvironmentVariable, UnsetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _snap_env_fix():
    """Clear the snap VS Code terminal variables that make RViz/Qt crash (libpthread symbol error)."""
    if os.environ.get('SNAP_NAME') != 'code':
        return []
    names = ['GTK_PATH', 'GTK_EXE_PREFIX', 'GIO_MODULE_DIR', 'GDK_PIXBUF_MODULE_FILE',
             'GDK_PIXBUF_MODULEDIR', 'GTK_IM_MODULE_FILE', 'LOCPATH', 'GSETTINGS_SCHEMA_DIR']
    actions = [UnsetEnvironmentVariable(v) for v in names if v in os.environ]
    for var in ('XDG_DATA_DIRS', 'XDG_CONFIG_DIRS'):
        if f'{var}_VSCODE_SNAP_ORIG' in os.environ:
            actions.append(SetEnvironmentVariable(var, os.environ[f'{var}_VSCODE_SNAP_ORIG']))
    return actions


def _slider_package():
    try:
        get_package_share_directory('joint_state_publisher_gui')
        return 'joint_state_publisher_gui', None
    except PackageNotFoundError:
        return 'joint_state_publisher', LogInfo(msg=(
            'joint_state_publisher_gui is not installed, so no slider window will appear. '
            'Install it with: sudo apt install ros-jazzy-joint-state-publisher-gui'))


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    prefix = LaunchConfiguration('prefix')

    description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution(
            [FindPackageShare('rv2aj_description'), 'urdf', 'rv2aj.urdf.xacro']),
            ' prefix:=', prefix]),
        value_type=str)

    slider_pkg, warning = _slider_package()

    actions = _snap_env_fix() + [
        DeclareLaunchArgument('gui', default_value='true',
                              description='Start a joint slider node'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('prefix', default_value='', description='Prefix for link/joint names'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}], output='screen'),
        Node(package=slider_pkg, executable=slider_pkg, condition=IfCondition(gui)),
        Node(package='rviz2', executable='rviz2', output='screen', condition=IfCondition(rviz),
             arguments=['-d', PathJoinSubstitution(
                 [FindPackageShare('rv2aj_description'), 'rviz', 'display.rviz'])]),
    ]
    if warning is not None:
        actions.insert(0, warning)
    return LaunchDescription(actions)
