"""Process modules of the AL5D (process-modules.lisp and selecting-process-modules.lisp).

A process module is the only part of a plan that talks to the robot. The plan says *what*
(``MovingMotion``, ``GraspingMotion``); the process module decides *how*. PyCRAM keeps two sets
and picks one by the block the plan runs in:

* ``with simulated_robot:`` -> :class:`AL5DNavigation`: moves the arm in the world model (and
  attaches a brick to the gripper when it closes around one, as there is no physics);
* ``with real_robot:`` -> :class:`AL5DNavigationReal`: sends the joint values to Gazebo or the
  real arm, waits until the joint states report them, and updates the world model from them.

In Lisp, Prolog rules chose the process module (``matching-process-module``) and
``with-process-modules-running`` started it. In PyCRAM a *manager* per robot chooses: the
manager whose ``robot_name`` matches the loaded robot (:class:`AL5DManager`), and in it the
method for the kind of motion (``navigation()``), which looks at the execution type.

=========================================================  ===================================
Lisp                                                       Python
=========================================================  ===================================
``(def-process-module lynxmotion-al5d-navigation (desig))``  :class:`AL5DNavigation` (and ``Real``)
``(<- (matching-process-module ?desig ...))``              ``AL5DManager.navigation()``
``(with-process-modules-running (...) ...)``               ``with simulated_robot:`` / ``with real_robot:``
=========================================================  ===================================
"""

from threading import Lock

from pycram.datastructures.enums import ExecutionType
from pycram.datastructures.world import World
from pycram.failures import PlanFailure
from pycram.process_module import ManagerBase, ProcessModule, ProcessModuleManager
from pycram.process_modules.default_process_modules import DefaultManager

from module11_pycram.kinematics import ARM_JOINTS
from module11_pycram.robot import (FINGER_JOINTS, GRIPPER_JOINT, ROBOT_NAME,
                                   gripper_joint_values)
from module11_pycram.robot_control import compute_joint_angles


class ArmDidNotArrive(PlanFailure):
    """The joint states did not reach the command in time (Gazebo or the arm is stuck)."""


def _log(text, motion):
    from pycram.ros import loginfo
    loginfo(f'Lynxmotion AL5D {text} invoked with motion designator `{motion}`.')


def objects_between_fingers(robot):
    """Objects of the world whose centre lies in the box spanned by the two fingers."""
    boxes = [robot.get_link_axis_aligned_bounding_box(link.replace('_joint', ''))
             for link in FINGER_JOINTS]
    low = [min(box.get_min()[i] for box in boxes) for i in range(3)]
    high = [max(box.get_max()[i] for box in boxes) for i in range(3)]
    found = []
    for obj in World.current_world.objects:
        if obj is robot or obj.name == 'floor':
            continue
        p = obj.get_position()
        if all(low[i] <= value <= high[i] for i, value in enumerate((p.x, p.y, p.z))):
            found.append(obj)
    return found


def set_gripper_in_world(robot, distance, closing=None):
    """Open or close the gripper of the world model; closing grasps what is between the fingers.

    There is no physics in the world model, so a grasped brick is *attached* to the gripper and
    moves with it until the gripper opens again.

    :param closing: whether the gripper closes; by default, whether ``distance`` is smaller than
        the opening in the world model
    """
    if closing is None:
        closing = distance < robot.get_joint_position(GRIPPER_JOINT)
    if not closing:
        robot.detach_all()      # opening lets go of what the gripper held
    robot.set_multiple_joint_positions(gripper_joint_values(distance))
    if closing:
        for obj in objects_between_fingers(robot):
            robot.attach(obj, 'gripper')


class AL5DNavigation(ProcessModule):
    """Executes moving and grasping motions in the world model (``simulated_robot``)."""

    def _execute(self, motion):
        _log('navigation (simulated)', motion)
        robot = World.robot
        if motion.command == 'move-to':
            joints = compute_joint_angles(motion.destination)
            robot.set_multiple_joint_positions(dict(zip(ARM_JOINTS, joints)))
            return joints
        if motion.command == 'grasp':
            set_gripper_in_world(robot, motion.distance)
            return motion.distance
        raise ValueError(f'lynxmotion-al5d-navigation cannot execute {motion}')


class AL5DNavigationReal(ProcessModule):
    """Executes moving and grasping motions on Gazebo or the real arm (``real_robot``).

    Like the Lisp version it starts from the last command (``*current-positions*``), not from the
    measured state: a grasping motion sends the arm joints of the last command with the new
    gripper value, a moving motion keeps the gripper value of the last command.
    """

    arm = None
    """The :class:`~module11_pycram.joint_states.ArmInterface`, created on first use."""

    timeout = 20.0

    def _execute(self, motion):
        from module11_pycram.joint_states import ArmInterface, ORDER
        _log('navigation (real)', motion)
        if AL5DNavigationReal.arm is None:
            AL5DNavigationReal.arm = ArmInterface()
        arm = AL5DNavigationReal.arm
        arm.wait_for_arm()
        command = list(arm.last_command or arm.positions(ORDER))
        previous_gripper = command[5]
        if motion.command == 'move-to':
            command[:5] = compute_joint_angles(motion.destination)
        elif motion.command == 'grasp':
            command[5] = motion.distance
        else:
            raise ValueError(f'lynxmotion-al5d-navigation cannot execute {motion}')
        if not arm.move_joints(command, timeout=self.timeout):
            raise ArmDidNotArrive(f'the arm did not reach {command} within {self.timeout} s')
        # the world model follows the arm, so plans can reason about where it is
        state = dict(zip(ORDER, arm.positions(ORDER)))
        World.robot.set_multiple_joint_positions({name: state[name] for name in ARM_JOINTS})
        if motion.command == 'grasp':
            # closing or opening is decided by the commands: the measured opening varies a little
            set_gripper_in_world(World.robot, state[GRIPPER_JOINT],
                                 closing=motion.distance < previous_gripper)
        return command


#: How much further apart (m) the two fingers together stay than commanded when they hold a brick:
#: they stop at its 15.8 mm instead of closing to 15 mm (0.75 mm measured in Gazebo)
HOLDING_GAP = 0.0003


def holding_brick(settle_time=1.5):
    """Whether the gripper holds something (a check after a grasp, by feel).

    In the world model: whether a brick is attached to the gripper. On Gazebo: whether the fingers
    stopped short of the commanded opening, once they have come to rest. When the arm does not
    report its fingers (a real AL5D on the SSC-32 has no feedback) it cannot tell and says yes.
    """
    import time
    from pycram.datastructures.enums import ExecutionType
    from pycram.process_module import ProcessModuleManager

    if ProcessModuleManager.execution_type != ExecutionType.REAL:
        return bool(World.robot.attachments)
    arm = AL5DNavigationReal.arm
    if arm is None or arm.last_command is None:
        return False
    expected = gripper_joint_values(arm.last_command[5])
    previous, deadline = None, time.monotonic() + settle_time
    while True:
        measured = arm.positions(FINGER_JOINTS)
        if any(value is None for value in measured):
            return True
        if previous is not None and max(abs(a - b) for a, b in zip(measured, previous)) < 2e-5:
            break
        if time.monotonic() > deadline:
            break
        previous = measured
        time.sleep(0.1)
    gap = sum(expected[name] - value for name, value in zip(FINGER_JOINTS, measured))
    return gap > HOLDING_GAP


class AL5DManager(DefaultManager):
    """The process modules of the AL5D; PyCRAM uses them because the name matches the robot.

    It derives from PyCRAM's default manager, so its other process modules (``move_joints``,
    ``move_gripper``, ...) still work in the world model.
    """

    def __init__(self):
        ManagerBase.__init__(self, ROBOT_NAME)
        self._navigation_lock = Lock()

    def navigation(self):
        if ProcessModuleManager.execution_type == ExecutionType.SIMULATED:
            return AL5DNavigation(self._navigation_lock)
        if ProcessModuleManager.execution_type == ExecutionType.REAL:
            return AL5DNavigationReal(self._navigation_lock)
        raise RuntimeError('perform motions inside "with simulated_robot:" or "with real_robot:"')


def register(process_module_manager):
    """Register :class:`AL5DManager` once (it registers itself when created)."""
    if not any(isinstance(manager, AL5DManager)
               for manager in process_module_manager.available_pms):
        AL5DManager()
