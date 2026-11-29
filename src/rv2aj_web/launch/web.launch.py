"""The RV-2AJ digital twin in a web browser.

    ros2 launch rv2aj_web web.launch.py                                   # fake hardware
    ros2 launch rv2aj_web web.launch.py hardware:=gz                      # Gazebo (headless)
    ros2 launch rv2aj_web web.launch.py hardware:=real port:=/dev/ttyUSB0 # the real robot
    ros2 launch rv2aj_web web.launch.py hardware:=none                    # only the web server
                                                                          # (twin started separately)
Then open http://<this-pc>:8080 on any device of the network. The password is printed
in this terminal (stored in ~/.config/rv2aj_web/password, or set it with password:=...).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    cfg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    actions = []
    if cfg('hardware') != 'none':
        args = {'hardware': cfg('hardware'), 'rviz': cfg('rviz'), 'headless': 'true'}
        if cfg('port'):
            args['port'] = cfg('port')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('rv2aj_moveit_config'), 'launch', 'moveit.launch.py')),
            launch_arguments=args.items()))
    params = {'port': int(cfg('web_port'))}
    if cfg('password'):
        params['password'] = cfg('password')
    actions.append(Node(package='rv2aj_web', executable='web_server', name='rv2aj_web', output='screen',
                        parameters=[params]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='mock', description="mock, gz, real or none"),
        DeclareLaunchArgument('port', default_value='', description='serial port for hardware:=real'),
        DeclareLaunchArgument('web_port', default_value='8080', description='web server port'),
        DeclareLaunchArgument('password', default_value='', description='web password (default: saved one)'),
        DeclareLaunchArgument('rviz', default_value='false', description='also open RViz on this PC'),
        OpaqueFunction(function=_setup),
    ])
