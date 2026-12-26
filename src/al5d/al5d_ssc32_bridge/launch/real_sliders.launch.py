"""
Move the real AL5D with sliders: the slider window of the simulated arm plus the SSC-32U bridge.

  ros2 launch al5d_ssc32_bridge real_sliders.launch.py [config:=robot_3_config.txt]
      [port:=/dev/ttyUSB0] [speed:=0] [sliders:=true]

The slider window publishes on /arm_sliders/joint_states; slider_command turns a change of any
slider into a command on /lynxmotion_al5d/joints_positions/commands, and the bridge sends it to
the arm. If the Gazebo simulation is running too, the simulated arm follows the same commands.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            'config', default_value='robot_3_config.txt',
            description="module 4 robot configuration: a file name in module 4's data directory, "
                        'or a path'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                              description='serial port of the SSC-32U'),
        DeclareLaunchArgument('speed', default_value='0',
                              description='servo speed in us per second (0: SPEED of the config)'),
        DeclareLaunchArgument('sliders', default_value='true',
                              description='open the slider window (false: the bridge only)'),
    ]

    sliders = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('lynxmotion_al5d_description'), 'launch',
            'sliders.launch.py')),
        condition=IfCondition(LaunchConfiguration('sliders')))

    # without the bridge the sliders would move only the simulated arm: stop everything
    bridge = Node(
        package='al5d_ssc32_bridge', executable='ssc32_bridge', name='ssc32_bridge',
        output='screen', on_exit=Shutdown(reason='the SSC-32U bridge stopped'),
        parameters=[{
            'config': LaunchConfiguration('config'),
            'port': LaunchConfiguration('port'),
            'speed': ParameterValue(LaunchConfiguration('speed'), value_type=int),
        }])

    return LaunchDescription(arguments + [sliders, bridge])
