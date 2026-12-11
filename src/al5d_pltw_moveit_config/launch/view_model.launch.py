"""Show the AL5D-PLTW model in RViz 2 and move it with joint sliders (no MoveIt, no Gazebo).

    ros2 launch al5d_pltw_moveit_config view_model.launch.py               # sliders + RViz
    ros2 launch al5d_pltw_moveit_config view_model.launch.py gui:=false    # no sliders, zero pose

Starts lynxmotion_al5d_description/launch/display_pltw.launch.py (robot_state_publisher and
joint_state_publisher_gui) without its RViz, and RViz 2 with config/view_model.rviz.
That package's rviz/urdf.rviz is still in the ROS 1 format (classes rviz/Displays,
rviz/RobotModel, ...), which RViz 2 cannot load: "The class required for this panel,
'rviz/Displays', could not be loaded". The description package itself is not changed.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc = get_package_share_directory('lynxmotion_al5d_description')
    pkg = get_package_share_directory('al5d_pltw_moveit_config')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='joint_state_publisher_gui sliders; false = plain publisher'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(desc, 'launch', 'display_pltw.launch.py')),
            launch_arguments={'rviz': 'false', 'gui': LaunchConfiguration('gui')}.items()),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(pkg, 'config', 'view_model.rviz')]),
    ])
