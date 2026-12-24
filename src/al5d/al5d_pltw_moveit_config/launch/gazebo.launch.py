"""MoveIt 2 driving the Lynxmotion AL5D-PLTW in Gazebo (gz sim Harmonic).

    ros2 launch al5d_pltw_moveit_config gazebo.launch.py                    # RViz, Gazebo server only
    ros2 launch al5d_pltw_moveit_config gazebo.launch.py gz_gui:=true       # also the Gazebo GUI
    ros2 launch al5d_pltw_moveit_config gazebo.launch.py use_rviz:=false    # no GUI at all

The same world and robot as lynxmotion_al5d_description/launch/sim_pltw.launch.py, with these
differences (nothing in lynxmotion_al5d_description is changed):

  * ros2_control controllers come from config/gz_controllers.yaml, passed to the unchanged xacro
    as controllers_file:=...: JointTrajectoryControllers arm_controller (Joint1..5) and
    gripper_controller (Gripper) for MoveIt, and finger_controller (ForwardCommandController) for the
    two fingers, driven from Gripper by al5d_moveit_tools/gz_finger_relay. command_relay and
    /lynxmotion_al5d/joints_positions/commands are not used.
  * move_group (use_sim_time) reads /lynxmotion_al5d/joint_states, and its trajectory action clients
    are remapped to /lynxmotion_al5d/<controller>/follow_joint_trajectory. It plans with
    config/joint_limits_gz.yaml, whose position limits stay a little inside the URDF's: in gz sim a
    joint commanded exactly onto its limit can stay stuck there.
  * Measured positions can be a little outside those bounds: Gazebo spawns Gripper at 31.75 mm (its
    URDF limit; MoveIt's bound is 31.70 mm), and joints end a hair past a bound (Joint4 2.2e-14 rad,
    Gripper 1e-17 m). MoveIt 2's CheckStartStateBounds then refuses to plan. The OMPL pipeline here
    runs al5d_moveit_tools/ClampStartStateBounds first, which moves start-state excursions of up to
    2 mrad / 2 mm onto the bound; larger ones still fail.
  * Gripper (31.75 mm) and the fingers (0) spawn exactly on a URDF limit, and in gz sim a joint on
    its limit can stay there whatever its controller commands. Once the controllers are up,
    gz_leave_spawn_limits.py moves Gripper to 31.70 mm and rolls Joint5 by 0.01 rad and back (which
    frees the fingers), checks that all three left their limits, and retries with a larger roll if
    not. move_group, the table and RViz start when it has finished. MoveIt's bounds keep every later
    goal inside the limits.
  * MoveIt allows 3 x the trajectory duration + 1 s of wall time per execution (moveit_controllers.yaml
    has 1.2 x + 0.5 s), because the sim can run slower than real time, for example next to RViz.
  * add_table.py puts the ground plane into the planning scene (top at z = 0, base_link may touch it).
  * gz sim is started directly, not through a shell, so Ctrl-C or a single SIGINT to ros2 launch
    stops it (ros_gz_sim's gz_sim.launch.py uses shell=True, and the shell does not pass SIGINT on).

Arguments: use_rviz (true), gz_gui (false), ik (kdl|pick_ik), table (true), log_level (info),
camera_update_rate (1.0).
"""

import os
import shutil
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder

WORLD_NAME = 'al5d'
NS = 'lynxmotion_al5d'
KINEMATICS = {'kdl': 'config/kinematics.yaml', 'pick_ik': 'config/kinematics_pick_ik.yaml'}
CONTROLLERS = ('arm_controller', 'gripper_controller')
EXECUTION_SCALING = 3.0   # allowed execution time = 3 x trajectory duration + 1 s (wall clock)
MAX_BOUNDS_ERROR = 0.002   # rad or m: start-state excursions ClampStartStateBounds moves onto the bound


def launch_setup(context):
    ik = LaunchConfiguration('ik').perform(context)
    if ik not in KINEMATICS:
        raise RuntimeError(f"ik:={ik} is not one of {', '.join(KINEMATICS)}")
    gz_gui = LaunchConfiguration('gz_gui').perform(context) == 'true'
    log_level = LaunchConfiguration('log_level')

    desc = get_package_share_directory('lynxmotion_al5d_description')
    pkg = Path(get_package_share_directory('al5d_pltw_moveit_config'))
    xacro_file = os.path.join(desc, 'urdf', 'lynxmotion_al5d_pltw.xacro')

    # ---------------------------------------------------------------- Gazebo
    env = {
        'GZ_SIM_RESOURCE_PATH': os.pathsep.join(filter(None, [
            os.environ.get('GZ_SIM_RESOURCE_PATH', ''), os.path.dirname(desc), os.path.join(desc, 'models')])),
        'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join(filter(None, [
            os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''), os.environ.get('LD_LIBRARY_PATH', '')])),
    }
    gz_args = ['-r'] + (['--gui-config', os.path.join(desc, 'config', 'gui.config')] if gz_gui
                        else ['-s', '--headless-rendering'])
    gz_args += ['-v', '2', os.path.join(desc, 'worlds', f'{WORLD_NAME}.sdf'), '--force-version', '8']
    gazebo = ExecuteProcess(cmd=[shutil.which('gz'), 'sim', *gz_args], name='gazebo', output='screen',
                            additional_env=env, on_exit=Shutdown(reason='gz sim exited'))

    sim_description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', xacro_file, ' use_sim:=true',
        ' controllers_file:=', str(pkg / 'config' / 'gz_controllers.yaml'),
        ' camera_update_rate:=', LaunchConfiguration('camera_update_rate')]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', namespace=NS,
        output='screen', parameters=[{'robot_description': sim_description, 'use_sim_time': True}])

    spawn_robot = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', WORLD_NAME, '-name', NS, '-topic', f'/{NS}/robot_description'])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            f'/world/{WORLD_NAME}/create@ros_gz_interfaces/srv/SpawnEntity',
            f'/world/{WORLD_NAME}/remove@ros_gz_interfaces/srv/DeleteEntity',
            f'/world/{WORLD_NAME}/set_pose@ros_gz_interfaces/srv/SetEntityPose',
            f'/{NS}/external_vision/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        ])

    # Brick management, as in sim_pltw.launch.py.
    manager = Node(
        package='lynxmotion_al5d_description', executable='manager_node', name='sim_manager',
        output='screen', parameters=[{'world_name': WORLD_NAME, 'use_sim_time': True}])
    pose_relay = Node(
        package='lynxmotion_al5d_description', executable='gz_pose_relay', name='gz_pose_relay',
        output='screen', parameters=[{'world_name': WORLD_NAME, 'use_sim_time': True}])

    finger_relay = Node(
        package='al5d_moveit_tools', executable='gz_finger_relay', output='screen',
        parameters=[{'use_sim_time': True}])

    spawn_controllers = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', *CONTROLLERS, 'finger_controller',
                   '-c', f'/{NS}/controller_manager', '--controller-manager-timeout', '60'])

    # ---------------------------------------------------------------- MoveIt
    moveit_config = (
        MoveItConfigsBuilder('lynxmotion_al5d', package_name='al5d_pltw_moveit_config')
        .robot_description(mappings={'use_sim': 'false'})   # the MoveIt model: fingers mimic Gripper
        .robot_description_semantic(file_path='config/lynxmotion_al5d.srdf')
        .robot_description_kinematics(file_path=KINEMATICS[ik])
        .joint_limits(file_path='config/joint_limits_gz.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .planning_scene_monitor(publish_robot_description=False,
                                publish_robot_description_semantic=True)
        .to_moveit_configs()
    )
    # Measured joint positions can be a little outside MoveIt's bounds (Gripper spawns at 31.75 mm against
    # 31.70 mm), which CheckStartStateBounds rejects. Clamp excursions up to 2 mrad / 2 mm first.
    ompl = moveit_config.planning_pipelines['ompl']
    adapters = list(ompl['request_adapters'])
    adapters.insert(adapters.index('default_planning_request_adapters/CheckStartStateBounds'),
                    'al5d_moveit_tools/ClampStartStateBounds')
    ompl['request_adapters'] = adapters
    ompl['clamp_start_state_bounds'] = {'max_error': MAX_BOUNDS_ERROR}

    move_group = Node(
        package='moveit_ros_move_group', executable='move_group', output='both',
        parameters=[moveit_config.to_dict(), {
            'use_sim_time': True,
            'publish_robot_description_semantic': True,
            'allow_trajectory_execution': True,
            'publish_planning_scene': True,
            'publish_geometry_updates': True,
            'publish_state_updates': True,
            'publish_transforms_updates': True,
            'monitor_dynamics': False,
            # MoveIt times execution by the wall clock, the controllers by sim time: with RViz on
            # llvmpipe the sim slows down and 1.2 x duration + 0.5 s was not enough (TIMED_OUT).
            'trajectory_execution.allowed_execution_duration_scaling': EXECUTION_SCALING,
            'trajectory_execution.allowed_goal_duration_margin': 1.0,
        }],
        remappings=[('joint_states', f'/{NS}/joint_states')] + [
            (f'{c}/follow_joint_trajectory', f'/{NS}/{c}/follow_joint_trajectory') for c in CONTROLLERS],
        arguments=['--ros-args', '--log-level', log_level])

    # Gripper and fingers spawn on a URDF limit, where gz sim can hold them: move them off it.
    leave_limits = Node(package='al5d_pltw_moveit_config', executable='gz_leave_spawn_limits.py', output='screen')

    # Gazebo's table top is at z = 0 and the base reaches 2.4 mm below it (welded to the world).
    table = Node(
        package='al5d_pltw_moveit_config', executable='add_table.py', output='both',
        condition=IfCondition(LaunchConfiguration('table')),
        arguments=['--top-z', '0.0', '--allow-touch', 'base_link'])

    rviz = Node(
        package='rviz2', executable='rviz2', output='log', condition=IfCondition(LaunchConfiguration('use_rviz')),
        arguments=['-d', str(pkg / 'config' / 'moveit.rviz')],
        parameters=[moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    moveit_config.planning_pipelines,
                    moveit_config.joint_limits,
                    {'use_sim_time': True}])

    return [
        gazebo, robot_state_publisher, bridge, spawn_robot, manager, pose_relay, finger_relay,
        RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=[spawn_controllers])),
        RegisterEventHandler(OnProcessExit(target_action=spawn_controllers, on_exit=[leave_limits])),
        # MoveIt only after that: a trajectory on the controller's topic replaces an action goal in
        # progress, and the controller then reports the action goal as reached.
        RegisterEventHandler(OnProcessExit(target_action=leave_limits, on_exit=[move_group, table, rviz])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('gz_gui', default_value='false',
                              description='Gazebo GUI; false = server only, headless rendering'),
        DeclareLaunchArgument('ik', default_value='kdl', choices=list(KINEMATICS)),
        DeclareLaunchArgument('table', default_value='true',
                              description='add the ground plane to the planning scene'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('camera_update_rate', default_value='1.0'),
        OpaqueFunction(function=launch_setup),
    ])
