"""MoveIt 2 demo for the Lynxmotion AL5D-PLTW with ros2_control mock hardware.

    ros2 launch al5d_pltw_moveit_config demo.launch.py              # with RViz
    ros2 launch al5d_pltw_moveit_config demo.launch.py use_rviz:=false   # headless
    ros2 launch al5d_pltw_moveit_config demo.launch.py ik:=pick_ik       # pick_ik instead of KDL
    ros2 launch al5d_pltw_moveit_config demo.launch.py table:=false      # no table in the planning scene

Starts robot_state_publisher, ros2_control_node (mock_components/GenericSystem),
joint_state_broadcaster + arm_controller + gripper_controller (JointTrajectoryController),
move_group, add_table.py (the table under the robot, as a collision object in the planning
scene) and, optionally, RViz with the MotionPlanning panel.

The robot description is lynxmotion_al5d_pltw.xacro (use_sim:=false, so the finger joints
mimic "Gripper"). Its <ros2_control> block is written for Gazebo, so it is adapted here, in
memory only (the xacro file is not changed):
  * hardware plugin gz_ros2_control/GazeboSimSystem -> mock_components/GenericSystem
  * the command interfaces of the two mimic finger joints are removed: ros2_control 4.x
    rejects mimic joints with command interfaces, and the mock hardware then derives the
    finger positions from "Gripper".
"""

import xml.etree.ElementTree as ET
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

MIMIC_FINGERS = ('left_finger_joint', 'right_finger_joint')


def mock_hardware_urdf(urdf: str) -> str:
    root = ET.fromstring(urdf)
    for rc in root.findall('ros2_control'):
        plugin = rc.find('hardware/plugin')
        if plugin is not None:
            plugin.text = 'mock_components/GenericSystem'
        for joint in rc.findall('joint'):
            if joint.get('name') in MIMIC_FINGERS:
                for ci in joint.findall('command_interface'):
                    joint.remove(ci)
    return ET.tostring(root, encoding='unicode')


KINEMATICS = {'kdl': 'config/kinematics.yaml', 'pick_ik': 'config/kinematics_pick_ik.yaml'}


def launch_setup(context):
    ik = LaunchConfiguration('ik').perform(context)
    if ik not in KINEMATICS:
        raise RuntimeError(f"ik:={ik} is not one of {', '.join(KINEMATICS)}")
    moveit_config = (
        MoveItConfigsBuilder('lynxmotion_al5d', package_name='al5d_pltw_moveit_config')
        .robot_description(mappings={'use_sim': 'false'})
        .robot_description_semantic(file_path='config/lynxmotion_al5d.srdf')
        .robot_description_kinematics(file_path=KINEMATICS[ik])
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .planning_scene_monitor(publish_robot_description=False,  # robot_state_publisher publishes it
                                publish_robot_description_semantic=True)
        .to_moveit_configs()
    )
    urdf = mock_hardware_urdf(moveit_config.robot_description['robot_description'])
    moveit_config.robot_description = {'robot_description': urdf}

    pkg = Path(moveit_config.package_path)
    use_rviz = LaunchConfiguration('use_rviz')
    log_level = LaunchConfiguration('log_level')

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='both',
        parameters=[moveit_config.robot_description])

    ros2_control_node = Node(
        package='controller_manager', executable='ros2_control_node', output='both',
        parameters=[str(pkg / 'config' / 'ros2_controllers.yaml')],
        remappings=[('~/robot_description', '/robot_description')],
        arguments=['--ros-args', '--log-level', log_level])

    spawn_controllers = Node(
        package='controller_manager', executable='spawner', output='both',
        arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60'])

    move_group = Node(
        package='moveit_ros_move_group', executable='move_group', output='both',
        parameters=[moveit_config.to_dict(), {
            'publish_robot_description_semantic': True,
            'allow_trajectory_execution': True,
            'publish_planning_scene': True,
            'publish_geometry_updates': True,
            'publish_state_updates': True,
            'publish_transforms_updates': True,
            'monitor_dynamics': False,
        }],
        arguments=['--ros-args', '--log-level', log_level])

    # The table the robot stands on: top 2.5 mm below z = 0, because the base reaches z = -2.37 mm.
    table = Node(
        package='al5d_pltw_moveit_config', executable='add_table.py', output='both',
        condition=IfCondition(LaunchConfiguration('table')),
        arguments=['--top-z', '-0.0025'])

    rviz = Node(
        package='rviz2', executable='rviz2', output='log', condition=IfCondition(use_rviz),
        arguments=['-d', str(pkg / 'config' / 'moveit.rviz')],
        parameters=[moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    moveit_config.planning_pipelines,
                    moveit_config.joint_limits])

    return [
        robot_state_publisher,
        ros2_control_node,
        spawn_controllers,
        # Start move_group once the controllers are up, so it sees them on its first query.
        RegisterEventHandler(OnProcessExit(target_action=spawn_controllers,
                                           on_exit=[move_group, table, rviz])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('table', default_value='true',
                              description='add the table to the planning scene'),
        DeclareLaunchArgument('ik', default_value='kdl', choices=list(KINEMATICS),
                              description='IK plugin for the arm: kdl or pick_ik'),
        OpaqueFunction(function=launch_setup),
    ])
