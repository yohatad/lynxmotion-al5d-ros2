"""Move the simulated AL5D with sliders: a joint slider window that drives the Gazebo arm."""

# Start the simulation first (ros2 launch lynxmotion_al5d_description sim.launch.py), then this.
# The slider window publishes joint states on /arm_sliders/joint_states; slider_command turns a
# change of any slider into a command on /lynxmotion_al5d/joints_positions/commands.

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('lynxmotion_al5d_description')
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ',
                 os.path.join(pkg, 'urdf', 'lynxmotion_al5d_pltw.xacro')]),
        value_type=str)

    # joint_state_publisher_gui reads the model from a topic. This one is only for the sliders, so
    # that they also open before the simulation does; its transforms stay out of /tf.
    description = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='description', namespace='arm_sliders',
        parameters=[{'robot_description': robot_description}],
        remappings=[('/tf', '/arm_sliders/tf'), ('/tf_static', '/arm_sliders/tf_static')])

    # The sliders start in the home pose (the starting pose of the simulated arm, and module 4's
    # home): the first slider change sends all six values, and from the window's default zeros the
    # arm would swing out flat. The gripper starts 30 mm open, module 4's fully open.
    sliders = Node(
        package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
        name='arm_sliders', output='screen',
        parameters=[{'zeros': {'Joint1': 0.0, 'Joint2': math.pi / 2, 'Joint3': -math.pi / 2,
                               'Joint4': 0.0, 'Joint5': 0.0, 'Gripper': 0.030}}],
        remappings=[('joint_states', '/arm_sliders/joint_states'),
                    ('robot_description', '/arm_sliders/robot_description')])

    command = Node(
        package='lynxmotion_al5d_description', executable='slider_command',
        name='slider_command', output='screen')

    return LaunchDescription([description, sliders, command])
