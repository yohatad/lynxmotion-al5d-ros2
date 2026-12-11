"""Designators for the AL5D: the CoraPlex version of the Lisp CRAM AL5D tutorial.

The ROS 1 tutorial was written in Common Lisp for the original CRAM. CoraPlex expresses the
same ideas in Python. This table shows where each Lisp concept went:

=======================================  =====================================================
CRAM (Lisp)                              CoraPlex (this module)
=======================================  =====================================================
``(a motion (type moving) ...)``         :class:`MoveWristAction` (one joint goal, see
                                         :mod:`module11.motions`)
``(a motion (type grasping) ...)``       :class:`SetGripperDistanceAction`
``(an action (type approaching) ...)``   :class:`ApproachAction`
``(an action (type picking) ...)``       :class:`PickAction`
``(an action (type placing) ...)``       :class:`PlaceAction`
``(an action (type picking-and-placing)  :class:`PickAndPlaceAction`
...)``
``(an action (type demoing))``           :class:`DemoAction`
process module + ROS publisher           the plan runs on the world model; ``ros2_bridge``
                                         forwards the result to the simulator
=======================================  =====================================================

In CoraPlex an action is a node of a statechart. A *goal action* reaches one goal (here: moving
some joints), a *sequential action* runs the steps it creates one after another. Every action
here also offers :meth:`steps`, the flat list of goal actions (wrist moves and gripper moves) it
consists of, so that the steps can be inspected, tested and replayed one by one on the simulator.
Positions are in millimetres and angles in degrees, as in module 4.
"""

from dataclasses import dataclass

from coraplex.robot_plans.actions.base import GoalAction, SequentialAction

from module11.kinematics import (
    ARM_JOINTS, GRIPPER_CLOSED, gripper_joint_value, GRIPPER_LENGTH, GRIPPER_OPEN,
    inverse_kinematics, UnreachablePose, within_working_envelope, WristPose)
from module11.motions import GRIPPER_TOLERANCE, joint_goal

#: Height above the object at which the gripper is lowered for a grasp (mm)
GRASP_HEIGHT = 1.0
#: Distance above the grasp pose of the approach and depart poses (mm)
APPROACH_DISTANCE = 40.0


@dataclass(eq=False, repr=False)
class SetGripperDistanceAction(GoalAction):
    """Open or close the gripper until the fingers are ``distance`` mm apart."""

    distance: float
    """Distance between the finger tips in millimetres (7 to 31.75)."""

    def steps(self):
        return [self]

    def create_goal(self):
        return joint_goal(self.world, ['Gripper'], [gripper_joint_value(self.distance)],
                          GRIPPER_TOLERANCE)


@dataclass(eq=False, repr=False)
class MoveWristAction(GoalAction):
    """Move the wrist of the arm to ``(x, y, z)`` mm with the given gripper orientation."""

    x: float
    y: float
    z: float
    pitch: float = -180.0
    """0: gripper up, -180 (or 180): gripper down."""
    roll: float = 0.0

    def steps(self):
        return [self]

    def joint_targets(self):
        """Joint angles for this move; raises ``UnreachablePose`` when the arm cannot do it."""
        if not within_working_envelope(self.x, self.y, self.z):
            raise UnreachablePose(
                f'({self.x:.0f}, {self.y:.0f}, {self.z:.0f}) mm is outside the working envelope')
        return inverse_kinematics(WristPose(self.x, self.y, self.z, self.pitch, self.roll))

    def create_goal(self):
        return joint_goal(self.world, list(ARM_JOINTS), list(self.joint_targets()))


def _wrist_above(x, y, z, lift):
    """Wrist position for a gripper pointing down whose finger tips are at ``z + lift``."""
    return x, y, z + GRIPPER_LENGTH + lift


@dataclass(eq=False, repr=False)
class _StepsAction(SequentialAction):
    """A sequential action whose steps are the goal actions returned by :meth:`steps`."""

    def steps(self):
        raise NotImplementedError

    def create_steps(self):
        return self.steps()


@dataclass(eq=False, repr=False)
class ApproachAction(_StepsAction):
    """Move above the object until the finger tips are ``APPROACH_DISTANCE`` mm over it."""

    x: float
    y: float
    z: float
    phi: float = 0.0
    """Orientation of the brick about the vertical axis, in degrees (as in module 4)."""

    def steps(self):
        wx, wy, wz = _wrist_above(self.x, self.y, self.z, GRASP_HEIGHT + APPROACH_DISTANCE)
        return [MoveWristAction(wx, wy, wz, -180.0, -self.phi)]


@dataclass(eq=False, repr=False)
class PickAction(_StepsAction):
    """Pick up the brick at ``(x, y, z)`` mm: open, approach, lower, close, rise."""

    x: float
    y: float
    z: float
    phi: float = 0.0
    """Orientation of the brick about the vertical axis, in degrees (as in module 4)."""

    def steps(self):
        wx, wy, wz = _wrist_above(self.x, self.y, self.z, GRASP_HEIGHT)
        return (SetGripperDistanceAction(GRIPPER_OPEN).steps()
                + ApproachAction(self.x, self.y, self.z, self.phi).steps()
                + [MoveWristAction(wx, wy, wz, -180.0, -self.phi)]
                + SetGripperDistanceAction(GRIPPER_CLOSED).steps()
                + ApproachAction(self.x, self.y, self.z, self.phi).steps())


@dataclass(eq=False, repr=False)
class PlaceAction(_StepsAction):
    """Put the brick held in the gripper down at ``(x, y, z)`` mm and rise again."""

    x: float
    y: float
    z: float
    phi: float = 0.0
    """Orientation of the brick about the vertical axis, in degrees (as in module 4)."""

    def steps(self):
        wx, wy, wz = _wrist_above(self.x, self.y, self.z, GRASP_HEIGHT)
        return (ApproachAction(self.x, self.y, self.z, self.phi).steps()
                + [MoveWristAction(wx, wy, wz, -180.0, -self.phi)]
                + SetGripperDistanceAction(GRIPPER_OPEN).steps()
                + ApproachAction(self.x, self.y, self.z, self.phi).steps())


@dataclass(eq=False, repr=False)
class PickAndPlaceAction(_StepsAction):
    """Move a brick from ``(source_x, source_y, source_z)`` to the destination (mm)."""

    source_x: float
    source_y: float
    source_z: float
    destination_x: float
    destination_y: float
    destination_z: float
    source_phi: float = 0.0
    destination_phi: float = 0.0

    def steps(self):
        return (PickAction(self.source_x, self.source_y, self.source_z,
                           self.source_phi).steps()
                + PlaceAction(self.destination_x, self.destination_y, self.destination_z,
                              self.destination_phi).steps())


@dataclass(eq=False, repr=False)
class DemoAction(_StepsAction):
    """Show the arm: visit three poses and return, like the module 4 robotProgramming exercise."""

    def steps(self):
        return [
            MoveWristAction(0.0, 200.0, 180.0, -180.0, 0.0),
            MoveWristAction(-80.0, 200.0, 150.0, -180.0, 0.0),
            MoveWristAction(80.0, 200.0, 150.0, -180.0, 0.0),
            MoveWristAction(0.0, 200.0, 180.0, -180.0, 0.0),
        ]
