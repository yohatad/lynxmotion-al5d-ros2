"""The AL5D in PyCRAM's world (package.lisp and misc.lisp of the Lisp tutorial).

PyCRAM always keeps a *world*: a PyBullet model of the robot and its surroundings. Plans read
the robot state from it, and with ``simulated_robot`` the process modules move the robot in it.
This module loads the AL5D model of ``lynxmotion_al5d_description`` into such a world and tells
PyCRAM what the robot is made of (the *robot description*: its arm and its gripper).

=================================  ===========================================================
Lisp                               Python
=================================  ===========================================================
``(roslisp-utilities:startup-ros)``  ``make_world()`` (the ROS node starts when PyCRAM is imported)
``*home-position*``                :data:`HOME`
``*end-effector-length*``          :data:`END_EFFECTOR_LENGTH`
=================================  ===========================================================
"""

import atexit
import os

from module11_pycram.kinematics import ARM_JOINTS

#: Name of the robot in the URDF; PyCRAM finds the robot description and the process modules by it
ROBOT_NAME = 'lynxmotion_al5d'
GRIPPER_JOINT = 'Gripper'
#: The fingers follow the Gripper joint (``<mimic>`` in the URDF, which PyBullet ignores)
FINGER_JOINTS = ('right_finger_joint', 'left_finger_joint')
#: Smallest and largest opening of the gripper (m): the limits of the Gripper joint
GRIPPER_MIN, GRIPPER_MAX = 0.007, 0.03175
#: Joint values of the home position: Joint1..Joint5 (rad) and the gripper opening (m)
HOME = (0.0, 1.57, -1.57, 0.0, 0.0, GRIPPER_MAX)
#: Length from the wrist to the point the gripper holds a brick at (m). The Lisp tutorial used
#: 0.086; 0.121 is the gripper of the simulated arm (EFFECTOR in module 4's simulator config).
END_EFFECTOR_LENGTH = 0.121
#: A Lego brick (m): length, width, height
BRICK_SIZE = (0.032, 0.0158, 0.0096)


def urdf_path():
    """Expand the xacro of ``lynxmotion_al5d_description`` into a URDF file and return its path.

    The file is written to ``~/.cache/module11_pycram`` and rewritten when the xacro is newer.
    ``package://`` mesh paths stay in the file; PyCRAM resolves them through ROS 2, so the
    course workspace must be sourced.
    """
    import xacro
    from ament_index_python.packages import get_package_share_directory

    xacro_file = os.path.join(get_package_share_directory('lynxmotion_al5d_description'),
                              'urdf', 'lynxmotion_al5d_pltw.xacro')
    cache = os.path.join(os.path.expanduser('~'), '.cache', 'module11_pycram')
    path = os.path.join(cache, f'{ROBOT_NAME}_pltw.urdf')
    if not os.path.exists(path) or os.path.getmtime(path) < os.path.getmtime(xacro_file):
        os.makedirs(cache, exist_ok=True)
        with open(path, 'w') as file:
            file.write(xacro.process_file(xacro_file).toprettyxml(indent='  '))
    return path


def register_description():
    """Tell PyCRAM about the AL5D: its arm, its gripper and their named joint states.

    Done once per process; PyCRAM picks the description whose name matches the loaded robot.
    """
    from pycram.datastructures.enums import Arms, GripperState, GripperType, StaticJointState
    from pycram.robot_description import (EndEffectorDescription, KinematicChainDescription,
                                          RobotDescription, RobotDescriptionManager)

    manager = RobotDescriptionManager()
    if ROBOT_NAME in manager.descriptions:
        return manager.descriptions[ROBOT_NAME]
    # name, base link, "torso" link and joint (the AL5D has no torso: the base and Joint1), URDF
    description = RobotDescription(ROBOT_NAME, 'world', 'base_link', 'Joint1', urdf_path())
    arm = KinematicChainDescription('arm', 'base_link', 'gripper', description.urdf_object,
                                    arm_type=Arms.RIGHT)
    arm.add_static_joint_states(StaticJointState.Park, dict(zip(ARM_JOINTS, HOME[:5])))
    gripper = EndEffectorDescription('gripper', 'gripper', 'gripper', description.urdf_object)
    gripper.add_static_joint_states(GripperState.OPEN, {GRIPPER_JOINT: 0.030})
    gripper.add_static_joint_states(GripperState.CLOSE, {GRIPPER_JOINT: 0.015})
    gripper.end_effector_type = GripperType.PARALLEL
    gripper.opening_distance = GRIPPER_MAX
    arm.end_effector = gripper
    description.add_kinematic_chain_description(arm)
    manager.register_description(description)
    return description


def gripper_joint_values(distance):
    """Joint values for a gripper opening of ``distance`` metres, fingers included."""
    distance = min(max(distance, GRIPPER_MIN), GRIPPER_MAX)
    finger = (GRIPPER_MAX - distance) / 2.0     # as the <mimic> of the URDF: -0.5 * g + 0.015875
    return {GRIPPER_JOINT: distance, FINGER_JOINTS[0]: finger, FINGER_JOINTS[1]: finger}


def joint_values(positions):
    """``{joint: value}`` for a list of 5 arm values or 6 values (arm and gripper)."""
    values = dict(zip(ARM_JOINTS, positions[:5]))
    if len(positions) > 5:
        values.update(gripper_joint_values(positions[5]))
    return values


def _stop_ros():
    """End PyCRAM's ROS thread and wait for it: Python aborts if it still runs at exit."""
    import threading
    import rclpy
    rclpy.try_shutdown()
    for thread in threading.enumerate():
        if thread.daemon and thread is not threading.current_thread():
            thread.join(timeout=2.0)


def make_world(gui=False):
    """Create the world with the AL5D in its home position and return ``(world, robot)``.

    :param gui: open PyBullet's window (needs a display; WSLg provides one)
    """
    from pycram.config.world_conf import WorldConfig
    from pycram.datastructures.enums import WorldMode
    from pycram.process_module import ProcessModuleManager
    from pycram.world_concepts.world_object import Object
    from pycram.worlds.bullet_world import BulletWorld
    from pycrap.ontologies import Robot

    from module11_pycram import process_modules

    atexit.register(_stop_ros)
    register_description()
    # PyCRAM's window starts 4 m away, which makes this arm a speck. It also marks the point it
    # looks at with a red ball of 5 cm: below the floor the ball is out of sight.
    WorldConfig.default_camera_config = {
        'yaw': 135, 'pitch': -15, 'dist': 0.45, 'target_position': [0.0, 0.1, -0.06]}
    world = BulletWorld(WorldMode.GUI if gui else WorldMode.DIRECT)
    try:
        robot = Object(ROBOT_NAME, Robot, urdf_path())
        robot.set_multiple_joint_positions(joint_values(HOME))
        # what the world goes back to at the end; before this the gripper is outside its limits
        world.update_original_state()
    except BaseException:
        world.exit()        # otherwise the world's thread keeps the program alive
        raise
    process_modules.register(ProcessModuleManager())
    return world, robot


def spawn_brick(x, y, z=0.0, theta=0.0, name='brick', color=(0.8, 0.1, 0.1, 1.0)):
    """Put a Lego brick on the table: centre at (x, y), bottom at ``z`` (m), rotated by ``theta``.

    ``theta`` is the angle of the brick's long side to the x axis (rad), as ``?object_theta`` in
    the Lisp tutorial.
    """
    from pycram.datastructures.dataclasses import Color
    from pycram.datastructures.pose import PoseStamped
    from pycram.object_descriptors.generic import ObjectDescription as GenericObjectDescription
    from pycram.tf_transformations import quaternion_from_euler
    from pycram.world_concepts.world_object import Object
    from pycrap.ontologies import PhysicalObject

    half = [size / 2.0 for size in BRICK_SIZE]
    description = GenericObjectDescription(name, [0, 0, 0], half)
    pose = PoseStamped.from_list([x, y, z + half[2]], list(quaternion_from_euler(0, 0, theta)))
    return Object(name, PhysicalObject, None, description=description, pose=pose,
                  color=Color(*color))
